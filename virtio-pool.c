/* virtio-pool.c: the shared DMA slot-pool engine declared in
   virtio-pool.h.  See the header for the locking and stale-completion
   contract.  */

#include <errno.h>
#include <mach.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "virtio-pool.h"

error_t
virtio_pool_init (struct virtio_slot_pool *p,
                  struct virtio_pci_dev *pci,
                  const char *name, const int *verbose,
                  uint16_t max_slots, size_t slot_size,
                  uint16_t queue_num)
{
  size_t region;
  uint16_t i;
  error_t err;

  p->name = name;
  p->verbose = verbose;
  p->slot_size = slot_size;

  /* Null every pointer before any allocation: release() is the one
     unwinder and must be safe from the first failure on.  */
  p->chunk_va = NULL;
  p->chunk_pa = NULL;
  p->head2slot = NULL;
  p->slot_used = NULL;
  p->slot_done = NULL;
  p->slot_result = NULL;
  p->slot_error = NULL;
  p->slot_waiters = NULL;
  p->pool_error_seq = 0;
  p->collect_arg = NULL;
  p->collect_queue = NULL;
  p->collect_started = 0;
  p->collect_stop = 0;

  pthread_mutex_init (&p->lock, NULL);
  pthread_cond_init (&p->cv, NULL);
  /* A zero slot size leaves no geometry to build (and would divide
     by zero in the chunk packing below): reject it up front.  */
  if (slot_size == 0)
    {
      fprintf (stderr, "%s: cannot allocate slot pool (zero slot size)\n",
               name);
      virtio_pool_release (p);
      return EINVAL;
    }
  /* Clamp the pool to the device-reported queue depth: a pool larger
     than a queue would strand slots that can never be posted.  A
     zero clamp (no queue entries, or no slots requested) leaves no
     pool to build: reject it before the chunk arithmetic below can
     divide by a zero slots_per_chunk.  */
  p->nslots = queue_num < max_slots ? queue_num : max_slots;
  if (p->nslots == 0)
    {
      fprintf (stderr, "%s: cannot allocate slot pool (0 slots: queue "
               "depth %u, requested %u)\n", name, queue_num, max_slots);
      virtio_pool_release (p);
      return EINVAL;
    }

  region = (size_t) p->nslots * slot_size;
  /* Pack slots into DMA chunks of at most VIRTIO_POOL_CHUNK_BYTES:
     one grab for the whole pool hits the 4 MiB buddy-order cap,
     and one grab per small slot pays a page each.  A slot at or
     above the chunk size gets a chunk of its own (slots_per_chunk
     clamps to 1).  */
  p->slots_per_chunk = VIRTIO_POOL_CHUNK_BYTES / slot_size;
  if (p->slots_per_chunk == 0)
    p->slots_per_chunk = 1;
  if (p->slots_per_chunk > p->nslots)
    p->slots_per_chunk = p->nslots;
  p->nchunks = (uint16_t) ((p->nslots + p->slots_per_chunk - 1)
                           / p->slots_per_chunk);
  p->chunk_size = (size_t) p->slots_per_chunk * slot_size;
  p->chunk_va = calloc (p->nchunks, sizeof *p->chunk_va);
  p->chunk_pa = calloc (p->nchunks, sizeof *p->chunk_pa);
  if (!p->chunk_va || !p->chunk_pa)
    {
      virtio_pool_release (p);
      return ENOMEM;
    }
  for (i = 0; i < p->nchunks; i++)
    {
      err = virtio_dma_alloc (pci, p->chunk_size,
                              (void **) &p->chunk_va[i], &p->chunk_pa[i]);
      if (err)
        {
          fprintf (stderr, "%s: cannot allocate slot pool (%zu bytes in "
                   "%u slots, failed at chunk %u)\n", name, region,
                   p->nslots, i);
          p->nchunks = i;
          virtio_pool_release (p);
          return err;
        }
      memset (p->chunk_va[i], 0, p->chunk_size);
    }

  p->head2slot = malloc ((size_t) queue_num * sizeof (uint16_t));
  p->slot_used = malloc ((size_t) p->nslots * sizeof (int));
  p->slot_done = malloc ((size_t) p->nslots * sizeof (int));
  p->slot_result = malloc ((size_t) p->nslots * sizeof (struct virtio_used_elem));
  p->slot_error = malloc ((size_t) p->nslots * sizeof (int));
  p->slot_waiters = malloc ((size_t) p->nslots * sizeof (int));
  if (!p->head2slot || !p->slot_used || !p->slot_done
      || !p->slot_result || !p->slot_error || !p->slot_waiters)
    {
      virtio_pool_release (p);
      return ENOMEM;
    }
  for (i = 0; i < queue_num; i++)
    p->head2slot[i] = VIRTIO_POOL_NO_SLOT;
  for (i = 0; i < p->nslots; i++)
    {
      p->slot_used[i] = 0;
      p->slot_done[i] = 0;
      p->slot_error[i] = 0;
      p->slot_waiters[i] = 0;
    }
  p->pool_error_seq = 0;
  return 0;
}

void
virtio_pool_release (struct virtio_slot_pool *p)
{
  uint16_t i;

  /* Stop the collector before any table is freed: it reaps under
     p->lock, so joining here guarantees no reap runs into freed
     state.  Drivers drain armed waiters and uninstall the IRQ
     (device reset) before release, so the collector's progress
     wait is already unwakeable by completions; the queue broadcast
     below rouses it at once so the join does not wait out its
     slice. */
  if (p->collect_started)
    {
      __atomic_store_n (&p->collect_stop, 1, __ATOMIC_SEQ_CST);
      if (p->collect_queue)
        {
          pthread_mutex_lock (&p->collect_queue->lock);
          pthread_cond_broadcast (&p->collect_queue->cv);
          pthread_mutex_unlock (&p->collect_queue->lock);
        }
      pthread_join (p->collect_thread, NULL);
      free (p->collect_arg);
      p->collect_arg = NULL;
      p->collect_queue = NULL;
      p->collect_started = 0;
    }

  /* Release must not run under live waiters: a thread asleep in
     virtio_pool_wait_armed (or about to reap) touches the slot
     tables being freed here.  Drivers drain first (blk quiesce,
     net tx_inflight); on the init failure paths no waiter can exist
     yet.  Fail loudly rather than free under a sleeper.  */
  if (p->slot_waiters)
    {
      pthread_mutex_lock (&p->lock);
      for (i = 0; i < p->nslots; i++)
        if (p->slot_waiters[i] > 0)
          {
            fprintf (stderr, "%s: pool released with %d waiter(s) on "
                     "slot %u\n", p->name ? p->name : "?", p->slot_waiters[i],
                     i);
            abort ();
          }
      pthread_mutex_unlock (&p->lock);
    }

  if (p->chunk_va)
    for (i = 0; i < p->nchunks; i++)
      if (p->chunk_va[i])
        vm_deallocate (mach_task_self (), (vm_address_t) p->chunk_va[i],
                       p->chunk_size);
  free (p->chunk_va);
  p->chunk_va = NULL;
  free (p->chunk_pa);
  p->chunk_pa = NULL;
  free (p->head2slot);
  p->head2slot = NULL;
  free (p->slot_used);
  p->slot_used = NULL;
  free (p->slot_done);
  p->slot_done = NULL;
  free (p->slot_result);
  p->slot_result = NULL;
  free (p->slot_error);
  p->slot_error = NULL;
  free (p->slot_waiters);
  p->slot_waiters = NULL;
  pthread_cond_destroy (&p->cv);
  pthread_mutex_destroy (&p->lock);
}

error_t
virtio_pool_alloc_slot_locked (struct virtio_slot_pool *p, uint16_t *slot)
{
  uint16_t i;

  for (i = 0; i < p->nslots; i++)
    if (!p->slot_used[i] && !p->slot_done[i])
      {
        /* Reserve under the lock, not at submit time: submission fills
           and posts the slot unlocked, so a check-only handout would
           let two concurrent submitters take the same slot.  */
        p->slot_used[i] = 1;
        *slot = i;
        return 0;
      }
  return EAGAIN;
}

error_t
virtio_pool_alloc_slot (struct virtio_slot_pool *p, uint16_t *slot)
{
  error_t err;

  pthread_mutex_lock (&p->lock);
  err = virtio_pool_alloc_slot_locked (p, slot);
  pthread_mutex_unlock (&p->lock);
  return err;
}

void
virtio_pool_free_slot (struct virtio_slot_pool *p, uint16_t slot)
{
  pthread_mutex_lock (&p->lock);
  p->slot_used[slot] = 0;
  /* Submitters waiting for a free slot sleep on p->cv.  */
  pthread_cond_broadcast (&p->cv);
  pthread_mutex_unlock (&p->lock);
}

error_t
virtio_pool_submit (struct virtio_slot_pool *p, struct virtio_queue *q,
                    uint16_t slot, const struct virtio_buf *bufs,
                    uint16_t nbufs, uint16_t *head_out)
{
  uint16_t head;
  error_t err;

  /* Hold p->lock across the deferred post and the head registration:
     the post publishes the chain in the avail ring, and another
     thread's kick can expose it to the device (and a reap on any
     thread can pop its completion) before a post-then-register
     sequence records the head.  That reap logs a foreign completion
     id, latches pool_error_seq (failing every waiter with EIO), and
     leaks the in-flight slot when its waiter times out.  Reaps take
     p->lock before q->lock, so this order matches theirs. */
  pthread_mutex_lock (&p->lock);
  err = virtio_queue_post_head_deferred (q, bufs, nbufs, &head);
  if (err)
    {
      pthread_mutex_unlock (&p->lock);
      return err;
    }

  p->head2slot[head] = slot;
  /* slot_used is already set: alloc reserved the slot, so another
     submitter cannot have taken it in the fill/post window.  */
  p->slot_done[slot] = 0;
  p->slot_error[slot] = 0;
  pthread_mutex_unlock (&p->lock);

  virtio_queue_notify (q);

  if (head_out)
    *head_out = head;
  return 0;
}

static int
virtio_pool_reap_locked_impl (struct virtio_slot_pool *p,
                              struct virtio_queue *q)
{
  int count = 0;

  for (;;)
    {
      struct virtio_used_elem used;
      error_t err = virtio_queue_try_pop_used (q, &used);

      if (err == EAGAIN)
        break;
      if (err == EIO)
        {
          fprintf (stderr, "%s: bad used id (K1)\n", p->name);
          p->pool_error_seq++;
          pthread_mutex_lock (&q->lock);
          pthread_cond_broadcast (&q->cv);
          pthread_mutex_unlock (&q->lock);
          continue;
        }
      if (err)
        return -1;

      count++;
      if (used.id >= q->num || p->head2slot[used.id] == VIRTIO_POOL_NO_SLOT)
        {
          fprintf (stderr, "%s: completion id %u (len %u) is not a "
                   "posted chain\n", p->name, used.id, used.len);
          p->pool_error_seq++;
          pthread_mutex_lock (&q->lock);
          pthread_cond_broadcast (&q->cv);
          pthread_mutex_unlock (&q->lock);
          continue;
        }
      {
        uint16_t slot = p->head2slot[used.id];

        p->head2slot[used.id] = VIRTIO_POOL_NO_SLOT;
        if (p->slot_waiters[slot] > 0)
          {
            /* The waiter has yet to look at the buffers, so the slot
               stays reserved until it calls virtio_pool_free_slot.  */
            p->slot_result[slot] = used;
            p->slot_error[slot] = 0;
            p->slot_done[slot] = 1;
          }
        else
          {
            /* Nobody will read this slot: it is free again.  */
            p->slot_used[slot] = 0;
            p->slot_done[slot] = 0;
          }
        /* Wake the armed waiters, and submitters waiting for a slot which
           this reap freed, sleeping on the pool condvar.  */
        pthread_cond_broadcast (&p->cv);
        if (p->slot_waiters[slot] > 0)
          {
            /* Also wake queue sleepers: the IRQ handler narrows by
               used_idx vs last_used, which this reap just advanced,
               so its wakeup may never fire for the waiter that owns
               this stored result.  Lock order here is p->lock then
               q->lock, the order every reap already uses for error
               broadcasts; waiters never take p->lock while holding
               q->lock (see virtio_pool_wait_armed).  */
            pthread_mutex_lock (&q->lock);
            pthread_cond_broadcast (&q->cv);
            pthread_mutex_unlock (&q->lock);
          }
      }
    }
  return count;
}

int
virtio_pool_reap_locked (struct virtio_slot_pool *p, struct virtio_queue *q)
{
  return virtio_pool_reap_locked_impl (p, q);
}

int
virtio_pool_reap (struct virtio_slot_pool *p, struct virtio_queue *q)
{
  int r;

  pthread_mutex_lock (&p->lock);
  r = virtio_pool_reap_locked_impl (p, q);
  pthread_mutex_unlock (&p->lock);
  return r;
}

/* Register a waiter for SLOT before its chain is submitted: a reap
   consuming the completion while the submitter is between submit and
   wait then stores the result and signals the waiter instead of
   discarding it.  Every arm pairs with exactly one wait_armed
   (submission succeeded) or disarm_wait (submission failed).  */
void
virtio_pool_arm_wait (struct virtio_slot_pool *p, uint16_t slot)
{
  pthread_mutex_lock (&p->lock);
  p->slot_waiters[slot]++;
  pthread_mutex_unlock (&p->lock);
}

void
virtio_pool_disarm_wait (struct virtio_slot_pool *p, uint16_t slot)
{
  pthread_mutex_lock (&p->lock);
  p->slot_waiters[slot]--;
  pthread_mutex_unlock (&p->lock);
}

/* Under p->lock: consume SLOT's stored completion if a reap delivered
   it, otherwise classify why the wait must continue.  Returns 0 with
   *USED filled (or the chain's stored error), EIO when the pool latched
   a foreign completion while this waiter was registered, and EAGAIN
   when the completion has not landed yet.  A terminal result consumes
   the armed waiter (the arm/disarm pairing).  */
static error_t
virtio_pool_wait_collect (struct virtio_slot_pool *p, uint16_t slot,
                          struct virtio_used_elem *used,
                          uint32_t observed_seq)
{
  if (p->slot_done[slot])
    {
      *used = p->slot_result[slot];
      p->slot_done[slot] = 0;
      p->slot_waiters[slot]--;
      return p->slot_error[slot];
    }
  if (p->pool_error_seq != observed_seq)
    {
      p->slot_waiters[slot]--;
      return EIO;
    }
  return EAGAIN;
}

error_t
virtio_pool_wait_armed (struct virtio_slot_pool *p, struct virtio_queue *q,
                        uint16_t slot, int timeout_sec,
                        struct virtio_used_elem *used)
{
  return virtio_pool_wait_armed_late (p, q, slot, timeout_sec, used,
                                      NULL, NULL);
}

error_t
virtio_pool_wait_armed_late (struct virtio_slot_pool *p,
                             struct virtio_queue *q, uint16_t slot,
                             int timeout_sec, struct virtio_used_elem *used,
                             virtio_pool_late_fn late, void *arg)
{
  struct timespec deadline;
  int werr, waited;
  uint32_t observed_seq;
  uint16_t token;

  clock_gettime (CLOCK_REALTIME, &deadline);
  deadline.tv_sec += timeout_sec;

  pthread_mutex_lock (&p->lock);
  observed_seq = p->pool_error_seq;
  pthread_mutex_unlock (&p->lock);

  for (;;)
    {
      int reaped;

      pthread_mutex_lock (&p->lock);
      reaped = virtio_pool_reap_locked_impl (p, q);
      werr = virtio_pool_wait_collect (p, slot, used, observed_seq);
      pthread_mutex_unlock (&p->lock);
      if (werr != EAGAIN)
        return werr;
      if (reaped > 0)
        {
          /* Progress without our result: loop to collect again and to
             republish the EVENT_IDX arm after consumption, instead of
             sleeping on a ring the reap may have just emptied under
             this waiter.  */
          continue;
        }

      /* Sleep only armed.  The drain above left the ring empty, so
         publishing the consumed position makes the next completion
         interrupt.  Without that arm the threshold in place was
         already passed and nothing under EVENT_IDX wakes this waiter.
         The queue-side poll under q->lock closes the arm-to-sleep
         window for completions the device has posted but nobody has
         reaped yet.

         The sleep itself is on p->cv under p->lock, not on q->cv:
         a completion reaped by another thread is stored and
         broadcast on p->cv, while its q->cv broadcast and the IRQ
         handler's narrowed wakeup (used_idx against last_used,
         already advanced by the reap) can both miss a waiter that
         has not slept yet -- that lost wakeup slept out the full
         timeout on a chain that had already completed.  With the
         recheck under p->lock here, a store from here on either is
         seen by the recheck or its p->cv broadcast lands after the
         wait begins.  Lock order stays p->lock then q->lock
         everywhere; nothing takes p->lock inside q->lock. */
      if (virtio_queue_arm_and_poll (q, &token))
        continue;
      pthread_mutex_lock (&p->lock);
      if (p->slot_done[slot] || p->pool_error_seq != observed_seq)
        {
          pthread_mutex_unlock (&p->lock);
          continue;
        }
      waited = virtio_cond_wait_deadline (&p->cv, &p->lock, &deadline);
      pthread_mutex_unlock (&p->lock);
      if (waited != 0)
        {
          /* The sleep ended on the deadline (or a wait error); one
             last reap decides between a completion that raced the
             wakeup and a genuine timeout.  */
          pthread_mutex_lock (&p->lock);
          virtio_pool_reap_locked_impl (p, q);
          werr = virtio_pool_wait_collect (p, slot, used, observed_seq);
          if (werr == EAGAIN && waited == ETIMEDOUT && late)
            {
              pthread_mutex_unlock (&p->lock);
              if (late (arg))
                {
                  clock_gettime (CLOCK_REALTIME, &deadline);
                  deadline.tv_sec += timeout_sec;
                  continue;
                }
              pthread_mutex_lock (&p->lock);
              werr = virtio_pool_wait_collect (p, slot, used, observed_seq);
            }
          if (werr == EAGAIN)
            {
              /* A timeout is terminal too: give up the armed waiter,
                 so that the late completion releases the slot instead
                 of keeping it as a result nobody collects.  */
              p->slot_waiters[slot]--;
              werr = ETIMEDOUT;
            }
          pthread_mutex_unlock (&p->lock);
          return werr;
        }
    }
}

error_t
virtio_pool_wait_slot (struct virtio_slot_pool *p, struct virtio_queue *q,
                       uint16_t slot, int timeout_sec,
                       struct virtio_used_elem *used)
{
  virtio_pool_arm_wait (p, slot);
  return virtio_pool_wait_armed (p, q, slot, timeout_sec, used);
}

/* Collector sleep slice: bounds how long a stop request can go
   unnoticed when no completion wakes the wait.  Completions wake it
   immediately through the queue condvar in the common case. */
#define VIRTIO_POOL_COLLECT_SLICE_SEC 1

struct virtio_pool_collect_arg
{
  struct virtio_slot_pool *pool;
  struct virtio_queue *queue;
};

/* The 9p collector shape, shared: drain under the pool lock, arm at
   the consumed position, then sleep on queue progress.  Every window
   ends armed, so a waiter that reaps inline cannot strand this
   thread asleep on a spent threshold, and every stored result is
   broadcast on cv under lock for the armed waiters.  Exit only via
   collect_stop (release), checked each pass and after each slice. */
static void *
virtio_pool_collect_main (void *arg)
{
  struct virtio_pool_collect_arg *a = arg;
  struct virtio_slot_pool *p = a->pool;
  struct virtio_queue *q = a->queue;

  while (!__atomic_load_n (&p->collect_stop, __ATOMIC_SEQ_CST))
    {
      uint16_t token;

      pthread_mutex_lock (&p->lock);
      virtio_pool_reap_locked_impl (p, q);
      pthread_mutex_unlock (&p->lock);

      if (virtio_queue_arm_and_poll (q, &token))
        continue;
      virtio_queue_wait_progress (q, token, VIRTIO_POOL_COLLECT_SLICE_SEC);
    }
  return NULL;
}

error_t
virtio_pool_collect_start (struct virtio_slot_pool *p,
                           struct virtio_queue *q)
{
  struct virtio_pool_collect_arg *a;
  error_t err;

  if (p->collect_started)
    return EALREADY;
  a = malloc (sizeof *a);
  if (!a)
    return ENOMEM;
  a->pool = p;
  a->queue = q;
  __atomic_store_n (&p->collect_stop, 0, __ATOMIC_SEQ_CST);
  err = virtio_thread_create (&p->collect_thread,
                              virtio_pool_collect_main, a);
  if (err)
    {
      free (a);
      return err;
    }
  p->collect_arg = a;
  p->collect_queue = q;
  p->collect_started = 1;
  return 0;
}
