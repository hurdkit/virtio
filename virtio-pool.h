/* virtio-pool.h: shared DMA slot-pool engine for single-request-queue
   virtio drivers.

   A pool is a set of DMA chunks, each holding slots_per_chunk
   consecutive fixed-size slots, plus the two tables that make
   completions safe: slot_used (which slots are handed out) and
   head2slot (which descriptor head carries which slot, indexed by the
   used entry's id).  The post-and-wait path implements the
   stale-completion discipline both drivers rely on: a chain whose wait
   timed out keeps its slot marked, so the device can never race a reused
   buffer, and its used entry is consumed and discarded by whichever
   request waits next (completion validation).

   Slots are grouped into chunks of at most VIRTIO_POOL_CHUNK_BYTES
   because the kernel's contiguous allocator caps a single grab at
   the buddy allocator's largest order (4 MiB): a whole pool in one
   grab is not guaranteed to fit and would also fail as one piece.
   Chunking keeps every grab at or below one small buddy block and
   amortizes the page rounding of small slots (the net TX pool packs
   ~170 1.5 KiB slots per chunk instead of one page per slot).  A
   slot at or above the chunk size simply gets a chunk of its own.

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

/* Upper bound on one contiguous DMA grab: slots are packed into
   chunks no larger than this, so every allocation stays a small
   buddy order (see the file comment).  */
#define VIRTIO_POOL_CHUNK_BYTES (256u << 10)

struct virtio_slot_pool
{
  /* DMA chunks: chunk c holds slots [c*slots_per_chunk,
     min(nslots, (c+1)*slots_per_chunk)), so a slot's address is its
     chunk base plus its offset within the chunk.  chunk_size is the
     requested bytes per chunk (slots_per_chunk * slot_size), kept so
     release deallocates exactly what init mapped.  */
  char **chunk_va;          /* per-chunk DMA mappings */
  uint64_t *chunk_pa;       /* per-chunk DMA bus addresses */
  size_t slot_size;
  uint16_t nslots;          /* usable slots, clamped to the queue num */
  uint16_t slots_per_chunk;
  uint16_t nchunks;
  size_t chunk_size;
  int *slot_used;
  uint16_t *head2slot;      /* indexed by descriptor head (q->num) */
  int *slot_done;
  struct virtio_used_elem *slot_result;
  int *slot_error;
  int *slot_waiters;
  uint32_t pool_error_seq;
  pthread_mutex_t lock;
  pthread_cond_t cv;
  /* Collector thread state (virtio_pool_collect_start): the thread
     drains the used ring into slot state and broadcasts cv under
     lock, so armed waiters never depend on the IRQ handler reaching
     them.  collect_stop is atomic: written by release, read by the
     collector; collect_thread/collect_started are written by start
     before the thread exists and by release after joining it. */
  pthread_t collect_thread;
  int collect_started;
  int collect_stop;
  void *collect_arg;        /* heap arg block owning the thread */
  struct virtio_queue *collect_queue; /* woken at release to stop */
  const char *name;         /* driver name for diagnostics */
  const int *verbose;       /* driver's verbose flag */
};

error_t virtio_pool_init (struct virtio_slot_pool *p,
                          struct virtio_pci_dev *pci,
                          const char *name, const int *verbose,
                          uint16_t max_slots, size_t slot_size,
                          uint16_t queue_num);
void virtio_pool_release (struct virtio_slot_pool *p);

/* Start the collector thread for this pool/queue pair: it owns the
   drain-arm-sleep loop (the same shape as virtio-9p's collector),
   reaping completions into slot state and broadcasting cv under
   lock, so armed waiters are woken by stores, never by hoping the
   IRQ handler's narrowed wakeup reaches them.  Call after init,
   before the queue is kicked.  virtio_pool_release stops and joins
   the thread before freeing any table.  Waiters keep their
   opportunistic reap: a completion landed before the collector's
   next pass is still delivered by whichever waiter reaps first. */
error_t virtio_pool_collect_start (struct virtio_slot_pool *p,
                                   struct virtio_queue *q);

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
/* Give back a reserved slot: one which was never submitted, or one whose
   wait returned 0, after the caller has taken everything out of its
   buffers.  Wakes the submitters waiting for a slot.  */
void virtio_pool_free_slot (struct virtio_slot_pool *p, uint16_t slot);

static inline char *
virtio_pool_slot (struct virtio_slot_pool *p, uint16_t slot)
{
  return p->chunk_va[slot / p->slots_per_chunk]
         + (size_t) (slot % p->slots_per_chunk) * p->slot_size;
}

static inline uint64_t
virtio_pool_slot_phys (struct virtio_slot_pool *p, uint16_t slot)
{
  return p->chunk_pa[slot / p->slots_per_chunk]
         + (uint64_t) (slot % p->slots_per_chunk) * p->slot_size;
}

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
   that ends the wait raises the interrupt that wakes it.  A
   completion reaped by another thread (the collector, or any
   inline reaper) wakes this waiter by storing the result and
   broadcasting the pool condvar under the pool lock, and a recheck
   under that lock before sleeping covers a result stored in the
   drain-to-sleep window.  On 0 the slot is still the caller's, with the
   device's answer in its buffers: free it with virtio_pool_free_slot
   once that has been read.  After an error it must not be freed, as the
   device may still own it; the reap of its late completion frees it.  */
error_t virtio_pool_wait_armed (struct virtio_slot_pool *p,
                                struct virtio_queue *q, uint16_t slot,
                                int timeout_sec,
                                struct virtio_used_elem *used);

/* Asked by the waiter each time TIMEOUT_SEC passes without the slot's
   completion, after one more look at the ring, with no lock held.  Nonzero
   waits another TIMEOUT_SEC.  The waiter stays armed all along, so a
   completion which lands meanwhile is kept for it.  */
typedef int (*virtio_pool_late_fn) (void *arg);

/* virtio_pool_wait_armed, which asks LATE (ARG) before it gives up.  */
error_t virtio_pool_wait_armed_late (struct virtio_slot_pool *p,
                                     struct virtio_queue *q, uint16_t slot,
                                     int timeout_sec,
                                     struct virtio_used_elem *used,
                                     virtio_pool_late_fn late, void *arg);

/* Arm and wait for SLOT's completion (opportunistic reap).  Returns 0
   on success and fills *USED, with the slot the caller's to free as for
   virtio_pool_wait_armed; ETIMEDOUT on timeout (slot stays in
   flight).  */
error_t virtio_pool_wait_slot (struct virtio_slot_pool *p,
                               struct virtio_queue *q, uint16_t slot,
                               int timeout_sec, struct virtio_used_elem *used);

#endif /* VIRTIO_POOL_H */
