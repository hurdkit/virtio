/* virtio-pool.h: shared DMA slot-pool engine for single-request-queue
   virtio drivers.

   A pool is a set of per-slot DMA mappings, plus the two tables that
   make completions safe: slot_used (which slots are handed out) and
   head2slot (which descriptor head carries which slot, indexed by the
   used entry's id).  The post-and-wait path implements the
   stale-completion discipline both drivers rely on: a chain whose wait
   timed out keeps its slot marked, so the device can never race a reused
   buffer, and its used entry is consumed and discarded by whichever
   request waits next (completion validation).

   The DMA region of each slot is allocated on its own because the
   kernel's contiguous allocator power-of-two rounds every request and
   caps a single contiguous grab at the buddy allocator's largest order
   (4 MiB); a whole pool is not guaranteed to fit and would also fail as
   one piece.  A slot of a few hundred KiB is a trivial grab.

   The pool's own lock (with the arm/wait machinery below) guards the
   slot tables and completion state, so a completion reaped by one
   thread is delivered to another thread's registered waiter.  Slot
   handout reserves the slot under that lock (see
   virtio_pool_alloc_slot), so drivers may submit from several threads
   at once; each driver chooses its own policy when no slot is free
   (net backpressures under tx_lock, blk drains and retries).  */

#ifndef VIRTIO_POOL_H
#define VIRTIO_POOL_H

#include <stdint.h>

#include "virtio-pci.h"
#include "virtio-queue.h"

/* Sentinel for "no slot"; valid slots are below the clamped count.  */
#define VIRTIO_POOL_NO_SLOT 0xffff

struct virtio_slot_pool
{
  char **slot_va;           /* per-slot DMA mappings */
  uint64_t *slot_pa;        /* per-slot DMA bus addresses */
  size_t slot_size;
  uint16_t nslots;          /* usable slots, clamped to the queue num */
  int *slot_used;
  uint16_t *head2slot;      /* indexed by descriptor head (q->num) */
  int *slot_done;
  struct virtio_used_elem *slot_result;
  int *slot_error;
  int *slot_waiters;
  uint32_t pool_error_seq;
  pthread_mutex_t lock;
  pthread_cond_t cv;
  const char *name;         /* driver name for diagnostics */
  const int *verbose;       /* driver's verbose flag */
};

error_t virtio_pool_init (struct virtio_slot_pool *p,
                          struct virtio_pci_dev *pci,
                          const char *name, const int *verbose,
                          uint16_t max_slots, size_t slot_size,
                          uint16_t queue_num);
void virtio_pool_release (struct virtio_slot_pool *p);

/* Reserve a free slot: 0 with *SLOT set and the slot marked used, or
   EAGAIN when every slot is reserved, in flight, or holding an
   undelivered result.  The reservation is what makes concurrent
   submission safe: without it two threads could check the same slot
   free and both fill and post it.  A slot reserved here but never
   submitted (the caller gave up) is returned with
   virtio_pool_free_slot; a slot whose chain was posted keeps its mark
   after a wait error (the chain may still be device-owned) and is
   released by the reap instead.  */
error_t virtio_pool_alloc_slot (struct virtio_slot_pool *p, uint16_t *slot);
/* As virtio_pool_alloc_slot, but the caller holds p->lock: lets a
   waiter recheck the free-slot predicate under the lock it then
   sleeps on (p->cv), so a freeing reap cannot broadcast between the
   check and the sleep.  */
error_t virtio_pool_alloc_slot_locked (struct virtio_slot_pool *p,
                                       uint16_t *slot);
void virtio_pool_free_slot (struct virtio_slot_pool *p, uint16_t slot);

static inline char *
virtio_pool_slot (struct virtio_slot_pool *p, uint16_t slot)
{
  return p->slot_va[slot];
}

static inline uint64_t
virtio_pool_slot_phys (struct virtio_slot_pool *p, uint16_t slot)
{
  return p->slot_pa[slot];
}

/* Post BUFS as one chain on the slot reserved by
   virtio_pool_alloc_slot, and (for the sync path) await this chain's
   completion.  On any wait error the slot stays marked (the chain may
   still be device-owned); EIO means a completion that is not a posted
   chain.  On success the marks are cleared and *USED is this chain's
   completion.  */
error_t virtio_pool_post_wait (struct virtio_slot_pool *p,
                               struct virtio_queue *q, uint16_t slot,
                               const struct virtio_buf *bufs,
                               uint16_t nbufs, int timeout_sec,
                               struct virtio_used_elem *used);

/* Submit a reserved slot without waiting for completion.  Records the
   completion state under the pool lock, then kicks the queue.  The
   chain is kicked only after its slot is registered, so a reap can
   never observe an unregistered completion.  On failure the slot
   stays reserved for the caller to free with virtio_pool_free_slot.
   The allocated slot is uniquely owned by the caller, so several
   threads may submit at once; no driver submission lock is required.
   Returns 0 on success.  */
error_t virtio_pool_submit (struct virtio_slot_pool *p,
                            struct virtio_queue *q, uint16_t slot,
                            const struct virtio_buf *bufs, uint16_t nbufs,
                            uint16_t *head_out);

/* Reap all currently available completed entries into per-slot completion
   state.  Assumes the caller holds p->lock for the _locked variant.  */
int virtio_pool_reap (struct virtio_slot_pool *p, struct virtio_queue *q);
int virtio_pool_reap_locked (struct virtio_slot_pool *p,
                             struct virtio_queue *q);

/* Register a waiter for SLOT before its chain is submitted: a reap that
   consumes the completion while the submitter is between submit and
   wait then stores the result and signals the waiter instead of
   discarding it.  Every arm pairs with exactly one
   virtio_pool_wait_armed (on submission success) or
   virtio_pool_disarm_wait (on failure).  */
void virtio_pool_arm_wait (struct virtio_slot_pool *p, uint16_t slot);
void virtio_pool_disarm_wait (struct virtio_slot_pool *p, uint16_t slot);

/* Wait for an already-armed SLOT's completion (opportunistic reap).
   Same contract as virtio_pool_wait_slot.  Each pass drains the queue
   first, and the sleep that follows is armed: the consumed position
   goes out as the used-event threshold and the used index is rechecked
   under the queue lock, so on a queue with EVENT_IDX the completion
   that ends the wait raises the interrupt that wakes it.  A completion
   consumed by another thread's reap is still delivered through the
   stored result, but the wakeup may then be missed (the IRQ handler
   narrows wakeups by the queue's used index, which the reaper already
   advanced), in which case the wait ends at its timeout or the next
   completion interrupt on the queue.  */
error_t virtio_pool_wait_armed (struct virtio_slot_pool *p,
                                struct virtio_queue *q, uint16_t slot,
                                int timeout_sec,
                                struct virtio_used_elem *used);

/* Arm and wait for SLOT's completion (opportunistic reap).  Returns 0
   on success and fills *USED; ETIMEDOUT on timeout (slot stays in
   flight).  */
error_t virtio_pool_wait_slot (struct virtio_slot_pool *p,
                               struct virtio_queue *q, uint16_t slot,
                               int timeout_sec, struct virtio_used_elem *used);

#endif /* VIRTIO_POOL_H */
