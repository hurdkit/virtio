/* virtio-blk request construction and completion.

   One request is one descriptor chain over one DMA slot of fixed layout:
   [outhdr 16 bytes (device-readable)] [data (direction per request type)]
   [status 1 byte (device-writable)].  The header and status live at fixed
   offsets, so a completion is validated without remembering the chain's
   lengths: the used entry's id must name a slot this driver posted, and
   the status is read from its fixed address.  The used ring's length is
   only bound-checked, because QEMU's virtio-blk reports the pushed length
   rather than a byte count the driver needs.

   The engine is concurrent: device RPCs each own a pool slot and wait
   armed on it (bounded by VBLK_MAX_REQ).
   Completion lookup is still by descriptor head through head2slot.

   A device which is slow is waited for, at the generation window, for a
   free slot, for a request's answer and at a flush's drain alike: every
   VBLK_LATE_SEC the waiter looks at the ring, notifies the queue again
   in case a notification was lost, and goes on.  It says so the first
   time, and once more when the request is answered.  A host which stalls
   so costs time, not an I/O error; in turn, a disk which never answers
   holds its requests, and whoever waits for them, for ever.  Only
   stopping the device (for a translator, a forced go-away) ends such a
   wait.  A request given up then keeps its slot marked: the chain is
   still device-owned, so the buffers cannot be reused.  */

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "virtio-blk.h"

/* What a request remembers about its wait.  */
struct vblk_wait
{
  struct vblk_dev *d;
  uint32_t type;
  uint64_t sector;
  struct timespec start;
  int late;                     /* the warning has been printed */
};

static const char *
vblk_req_name (uint32_t type)
{
  return type == VBLK_T_IN ? "read" : type == VBLK_T_OUT ? "write" : "flush";
}

static long
vblk_req_seconds (const struct timespec *start)
{
  struct timespec now;

  clock_gettime (CLOCK_REALTIME, &now);
  return now.tv_sec - start->tv_sec;
}

/* One warning for a request which is late, whatever it waits for.  The
   queue is notified each time: after a lost notification the requests
   posted would else lie there until another one is posted.  */
static void
vblk_req_late (struct vblk_wait *w, const char *what)
{
  virtio_queue_notify (&w->d->reqq);
  if (w->late)
    return;
  w->late = 1;
  fprintf (stderr, "virtio-blk: %s sector %llu: %s after %lds, still "
           "waiting; used_idx=%u last_used=%u\n", vblk_req_name (w->type),
           (unsigned long long) w->sector, what,
           vblk_req_seconds (&w->start), (unsigned) *w->d->reqq.used_idx,
           (unsigned) w->d->reqq.last_used);
}

/* The pool's question when a request's wait has passed VBLK_LATE_SEC.  */
static int
vblk_req_still_waiting (void *arg)
{
  struct vblk_wait *w = arg;

  if (__atomic_load_n (&w->d->stopping, __ATOMIC_SEQ_CST))
    return 0;
  vblk_req_late (w, "no answer");
  return 1;
}

error_t
vblk_req_init (struct vblk_dev *d)
{
  error_t err;

  pthread_mutex_init (&d->flush_lock, NULL);
  pthread_cond_init (&d->flush_cv, NULL);
  d->next_gen = 1;
  d->done_gen = 0;
  d->flush_done_bits = 0;
  __atomic_store_n (&d->writes_frozen, 0, __ATOMIC_SEQ_CST);
  /* Clamp by descriptor cost, not just queue depth: the pool may
     reserve at most queue_num / VBLK_CHAIN_DESCS slots, or excess
     reservations could never be posted and would stall in the alloc
     retry while holding a slot.  queues smaller than one chain
     (num < 3) clamp to zero and the pool init rejects them.  */
  {
    uint16_t max_slots = d->reqq.num / VBLK_CHAIN_DESCS;

    if (max_slots > VBLK_MAX_REQ)
      max_slots = VBLK_MAX_REQ;
    err = virtio_pool_init (&d->reqs, &d->pci, "virtio-blk",
                            &vblk_verbose, max_slots, VBLK_SLOT_SIZE,
                            d->reqq.num);
    if (!err)
      /* The collector owns reaping: armed waiters are woken by
         stored results under reqs.lock, never by an IRQ broadcast
         reaching them directly. */
      err = virtio_pool_collect_start (&d->reqs, &d->reqq);
  }
  if (err)
    {
      pthread_cond_destroy (&d->flush_cv);
      pthread_mutex_destroy (&d->flush_lock);
    }
  return err;
}

void
vblk_req_release (struct vblk_dev *d)
{
  virtio_pool_release (&d->reqs);
  pthread_cond_destroy (&d->flush_cv);
  pthread_mutex_destroy (&d->flush_lock);
}

/* Reserve a request slot, draining completions inline while every
   slot is checked out (burst load, or a device which is slow to
   answer).  The wait ends with a slot or with teardown: quiesce sets
   stopping, and a waiter that has not reserved yet must not start
   touching the pool once the drain has begun.  */
static error_t
vblk_req_alloc_slot (struct vblk_dev *d, uint16_t *slot_idx,
                     struct vblk_wait *w)
{
  struct timespec deadline;
  error_t err;

  clock_gettime (CLOCK_REALTIME, &deadline);
  deadline.tv_sec += VBLK_LATE_SEC;

  for (;;)
    {
      if (__atomic_load_n (&d->stopping, __ATOMIC_SEQ_CST))
        return EIO;
      err = virtio_pool_alloc_slot (&d->reqs, slot_idx);
      if (! err)
        return 0;
      if (err != EAGAIN)
        {
          fprintf (stderr, "virtio-blk: no free request slot\n");
          return err;
        }
      /* Drain completions and sleep under the pool lock: the predicate
         (a free slot) must be rechecked under the same lock the reap
         broadcasts p->cv under, or a slot freed between the reap above
         and the sleep below broadcasts to no sleeper and this thread
         would sleep out the full bound despite a free slot.  Holding
         reqs.lock across reap+recheck+timedwait closes that window:
         any freeing reap either lands before the recheck (seen) or
         broadcasts after the wait begins (wakes us).  Spurious
         wakeups just retry.  */
      pthread_mutex_lock (&d->reqs.lock);
      virtio_pool_reap_locked (&d->reqs, &d->reqq);
      err = virtio_pool_alloc_slot_locked (&d->reqs, slot_idx);
      if (! err)
        {
          pthread_mutex_unlock (&d->reqs.lock);
          return 0;
        }
      {
        struct timespec now;
        clock_gettime (CLOCK_REALTIME, &now);
        if (now.tv_sec > deadline.tv_sec
            || (now.tv_sec == deadline.tv_sec
                && now.tv_nsec >= deadline.tv_nsec))
          {
            pthread_mutex_unlock (&d->reqs.lock);
            vblk_req_late (w, "all request slots busy");
            clock_gettime (CLOCK_REALTIME, &deadline);
            deadline.tv_sec += VBLK_LATE_SEC;
            continue;
          }
      }
      /* Return value ignored by design: every wakeup loops back
         to the stopping check and the deadline check above.  */
      virtio_cond_wait_deadline (&d->reqs.cv, &d->reqs.lock, &deadline);
      pthread_mutex_unlock (&d->reqs.lock);
    }
}

/* True while some request holds a slot: it is at the device, or the answer
   is on the way to its waiter.  */
static int
vblk_req_at_device (struct vblk_dev *d)
{
  int i, busy = 0;

  pthread_mutex_lock (&d->reqs.lock);
  for (i = 0; i < d->reqs.nslots && !busy; i++)
    busy = d->reqs.slot_used[i];
  pthread_mutex_unlock (&d->reqs.lock);
  return busy;
}

/* Build, post, and await one chain.  Device RPCs run concurrently: the
   pool locks its own state and each waiter is armed per slot, so no
   engine-wide lock is taken.  DATA_LEN 0 means
   the request type carries no data buffer (flush).  DATA is the
   caller's buffer: for a write it is copied into the slot before
   posting, for a read it is filled from the slot after the status is
   validated.  */
static error_t
vblk_req_one_locked (struct vblk_dev *d, uint32_t type, uint64_t sector,
                     uint32_t data_len, int data_writable, void *data,
                     struct virtio_used_elem *used, struct vblk_wait *wait)
{
  struct virtio_buf bufs[3];
  uint64_t base;
  char *slot;
  uint16_t slot_idx;
  int n = 0;
  error_t err;
  uint8_t status;

  err = vblk_req_alloc_slot (d, &slot_idx, wait);
  if (err)
    return err;

  base = virtio_pool_slot_phys (&d->reqs, slot_idx);
  slot = virtio_pool_slot (&d->reqs, slot_idx);

  virtio_put_le32 (slot + 0, type);
  virtio_put_le32 (slot + 4, 0); /* ioprio */
  virtio_put_le64 (slot + 8, sector);

  bufs[n].addr = base;
  bufs[n].len = VBLK_HDR_SIZE;
  bufs[n].flags = 0; /* the device reads the header */
  n++;
  if (data_len)
    {
      if (data && !data_writable)
        memcpy (slot + VBLK_HDR_SIZE, data, data_len);
      bufs[n].addr = base + VBLK_HDR_SIZE;
      bufs[n].len = data_len;
      bufs[n].flags = data_writable ? VIRTQ_DESC_F_WRITE : 0;
      n++;
    }
  bufs[n].addr = base + VBLK_HDR_SIZE + VBLK_DATA_MAX;
  bufs[n].len = 1;
  bufs[n].flags = VIRTQ_DESC_F_WRITE; /* the device writes the status */
  n++;

  /* Arm the waiter before submitting: another engine thread's reap can
     consume this chain's completion in the submit-to-wait window, and
     with no waiter registered the pool discards it, so this request
     would wait for ever for a completion that already landed.  The
     waiter stays armed until the answer, or until the device is being
     stopped.  Then the slot stays marked: the chain is still
     device-owned and its buffers must not be handed to another request
     while the device may still be writing them.  */
  virtio_pool_arm_wait (&d->reqs, slot_idx);
  err = virtio_pool_submit (&d->reqs, &d->reqq, slot_idx, bufs, n, NULL);
  if (err)
    {
      /* Submit failed before the pool posted the chain: the slot is
         still only reserved, so release the armed waiter and the
         reservation itself.  */
      virtio_pool_disarm_wait (&d->reqs, slot_idx);
      virtio_pool_free_slot (&d->reqs, slot_idx);
      return err;
    }
  err = virtio_pool_wait_armed_late (&d->reqs, &d->reqq, slot_idx,
                                     VBLK_LATE_SEC, used,
                                     vblk_req_still_waiting, wait);
  if (err)
    {
      if (err == EIO)
        __atomic_fetch_add (&d->stats.bad_completions, 1,
                            __ATOMIC_RELAXED);
      else
        {
          __atomic_fetch_add (&d->stats.errors, 1, __ATOMIC_RELAXED);
          if (err == ETIMEDOUT)
            fprintf (stderr, "virtio-blk: %s sector %llu: given up after "
                     "%lds, the device is being stopped; slot kept "
                     "device-owned; used_idx=%u last_used=%u\n",
                     vblk_req_name (type), (unsigned long long) sector,
                     vblk_req_seconds (&wait->start),
                     (unsigned) *d->reqq.used_idx, (unsigned) d->reqq.last_used);
        }
      return err;
    }
  if (wait->late)
    fprintf (stderr, "virtio-blk: %s sector %llu: answered after %lds\n",
             vblk_req_name (type), (unsigned long long) sector,
             vblk_req_seconds (&wait->start));

  /* The slot is still ours.  It is freed only after the status and the
     data have been taken out of it: until then no other request may
     have its buffers.  */

  /* The used length must be a possible chain length (device-written
     status plus at most the data buffer).  */
  if (used->len == 0 || used->len > VBLK_SLOT_SIZE)
    {
      fprintf (stderr, "virtio-blk: completion id %u (len %u) is not a "
              "posted chain\n", used->id, used->len);
      __atomic_fetch_add (&d->stats.bad_completions, 1, __ATOMIC_RELAXED);
      err = EIO;
      goto release;
    }

  status = (uint8_t) slot[VBLK_HDR_SIZE + VBLK_DATA_MAX];

  if (status != VBLK_S_OK)
    {
      fprintf (stderr, "virtio-blk: %s sector %llu: device status %u\n",
               type == VBLK_T_IN ? "read" : type == VBLK_T_OUT ? "write"
               : "flush",
               (unsigned long long) sector, status);
      __atomic_fetch_add (&d->stats.errors, 1, __ATOMIC_RELAXED);
      err = status == VBLK_S_UNSUPP ? EOPNOTSUPP : EIO;
      goto release;
    }

  if (data && data_writable)
    memcpy (data, slot + VBLK_HDR_SIZE, data_len);
 release:
  virtio_pool_free_slot (&d->reqs, slot_idx);
  return err;
}

/* Flush barrier bookkeeping.  Every chain takes the next generation
   on entry; on exit it marks that generation done.  done_gen advances
   only over a contiguous run of finished generations, so a flush that
   snapshots next_gen-1 waits for exactly the requests submitted
   before it -- never for later ones, and never returns while an
   earlier write is still in flight (the virtio-blk flush contract:
   the flush request reaches the device only after the writes it must
   make durable have completed; the device then flushes its cache).
   The generation is taken before the chain is posted, under the same
   lock the flush snapshots under, so submission order and generation
   order agree.  A failed chain still marks its generation done: the
   barrier is about ordering, not success, and a gap would wedge every
   later flush.
   The generation is also taken before the slot wait, so outstanding
   generations are NOT bounded by the pool slots (VBLK_MAX_REQ): a
   thread that loses the slot race repeatedly waits out its bounded
   slot wait holding an early generation while later generations
   complete past it without limit.  VBLK_GEN_WINDOW bounds that lag
   at entry (see vblk_req_one): the frontier can fall at most a
   window behind next_gen, so a completion's bit index stays inside
   the one-word bitset.  The earlier claim that pool slots bounded
   the lag was wrong -- it only bounds chains that hold a slot, not
   taken-but-unsubmitted generations -- and in the guest it let the
   frontier freeze permanently once completions overtook the window:
   dropped bits never fold in, every later flush timed out its
   drain, and slot-pool exhaustion followed.  */
/* Record GEN (taken on entry) as finished.  Completions land out of
   order, so generations ahead of the contiguous frontier go into the
   one-word bitset and fold in when the gap closes; without the bitset
   a fast completion behind a slow one would be forgotten and done_gen
   would never reach it.  Bit i is generation done_gen+1+i, so every
   frontier step shifts the word down by one generation; without the
   shift on the direct-completion step, completions recorded ahead of
   the frontier would keep stale indices and never fold in.  The
   entry gate (VBLK_GEN_WINDOW in vblk_req_one) keeps every un-folded
   completion within the word, so the outside-window branch below is
   dead in correct operation; it stays as a loud guard for caller
   accounting bugs, and its frozen frontier then fails every later
   flush drain by timeout instead of silently losing the completion.
   Caller holds no lock.  */
static void
vblk_req_gen_done (struct vblk_dev *d, uint64_t gen)
{
  pthread_mutex_lock (&d->flush_lock);
  if (gen == d->done_gen + 1)
    {
      for (;;)
        {
          d->done_gen++;
          d->flush_done_bits >>= 1;
          if ((d->flush_done_bits & 1u) == 0)
            break;
        }
      /* The bit just folded in is now counted in done_gen; clear it
         so the word again holds only generations ahead of the
         frontier.  (The shift above already moved every other bit
         down by one; bit 0 after the loop is the next live bit.)  */
      d->flush_done_bits &= ~(uint64_t) 1;
      pthread_cond_broadcast (&d->flush_cv);
    }
  else if (gen > d->done_gen + 1)
    {
      uint64_t idx = gen - d->done_gen - 1;

      if (idx < 64)
        d->flush_done_bits |= (uint64_t) 1 << idx;
      else
        {
          /* Outside the one-word window: keep the frontier honest by
             refusing to advance past a generation we cannot record.
             The drain wait times out and reports it.  */
          fprintf (stderr, "virtio-blk: flush: generation %llu outside "
                   "the completion window (done %llu)\n",
                   (unsigned long long) gen,
                   (unsigned long long) d->done_gen);
        }
    }
  pthread_mutex_unlock (&d->flush_lock);
}

static error_t
vblk_req_wait_drain (struct vblk_dev *d, uint64_t target)
{
  struct timespec deadline, start;
  int werr, late = 0;

  clock_gettime (CLOCK_REALTIME, &start);
  deadline = start;
  deadline.tv_sec += VBLK_LATE_SEC;

  pthread_mutex_lock (&d->flush_lock);
  while (d->done_gen < target)
    {
      werr = virtio_cond_wait_deadline (&d->flush_cv, &d->flush_lock,
                                        &deadline);
      if (__atomic_load_n (&d->stopping, __ATOMIC_SEQ_CST))
        {
          pthread_mutex_unlock (&d->flush_lock);
          return EIO;
        }
      if (werr == ETIMEDOUT && d->done_gen < target)
        {
          if (!late)
            fprintf (stderr, "virtio-blk: flush: requests up to generation "
                     "%llu not done after %lds, still waiting\n",
                     (unsigned long long) target, vblk_req_seconds (&start));
          late = 1;
          clock_gettime (CLOCK_REALTIME, &deadline);
          deadline.tv_sec += VBLK_LATE_SEC;
        }
      else if (werr != 0 && werr != ETIMEDOUT)
        {
          pthread_mutex_unlock (&d->flush_lock);
          return werr;
        }
    }
  pthread_mutex_unlock (&d->flush_lock);
  if (late)
    fprintf (stderr, "virtio-blk: flush: requests up to generation %llu "
             "done after %lds\n", (unsigned long long) target,
             vblk_req_seconds (&start));
  return 0;
}

static error_t
vblk_req_one (struct vblk_dev *d, uint32_t type, uint64_t sector,
              uint32_t data_len, int data_writable, void *data,
              struct virtio_used_elem *used)
{
  error_t err;
  uint64_t gen;
  struct vblk_wait wait = { .d = d, .type = type, .sector = sector };

  clock_gettime (CLOCK_REALTIME, &wait.start);

  /* Teardown gate: enter by CAS-incrementing inflight, but only
     while stopping is clear -- a separate check-then-increment would
     let a request slip between quiesce's store and its drain poll and
     touch the pool after quiesce freed it.  Quiesce seals the gate by
     CAS-ing inflight to a negative sentinel (see vblk_dev_quiesce);
     the CAS here fails against the sentinel, and the stopping load
     is the fast path for the common already-closed case.  The pool
     locks its own state and each waiter is armed per slot, so no
     engine-wide lock is taken.  The generation is taken under
     flush_lock before inflight is published, so a flush snapshot
     either includes this request or not at all.  */
  {
    int cur = __atomic_load_n (&d->inflight, __ATOMIC_SEQ_CST);

    for (;;)
      {
        if (cur < 0 || __atomic_load_n (&d->stopping, __ATOMIC_SEQ_CST))
          return EIO;
        if (__atomic_compare_exchange_n (&d->inflight, &cur, cur + 1, 0,
                                         __ATOMIC_SEQ_CST,
                                         __ATOMIC_SEQ_CST))
          break;
      }
  }
  /* Take the generation under flush_lock, gated on the frontier lag:
     while next_gen is a full window ahead of done_gen, sleep on
     flush_cv (broadcast by every frontier advance in
     vblk_req_gen_done) instead of taking a generation whose
     completion could land outside the one-word bitset.  A request
     which the device does not answer holds the frontier, so this is a
     wait for the device too, for as long as some request holds a slot.
     With none holding one the frontier cannot advance any more, and the
     request is refused with ETIMEDOUT.  Teardown (stopping) ends the
     wait with EIO.  No slot is held here, so a thread parked on teardown
     fails cleanly without touching the pool.  The shutdown write gate shares this
     lock so a frozen write cannot slip past the flush snapshot; reads
     and flushes still take generations while only writes are refused.  */
  {
    struct timespec deadline;
    int werr = 0;

    clock_gettime (CLOCK_REALTIME, &deadline);
    deadline.tv_sec += VBLK_LATE_SEC;
    pthread_mutex_lock (&d->flush_lock);
    while (d->next_gen - d->done_gen >= VBLK_GEN_WINDOW)
      {
        if (__atomic_load_n (&d->stopping, __ATOMIC_SEQ_CST))
          {
            pthread_mutex_unlock (&d->flush_lock);
            __atomic_fetch_sub (&d->inflight, 1, __ATOMIC_SEQ_CST);
            return EIO;
          }
        if (type == VBLK_T_OUT
            && __atomic_load_n (&d->writes_frozen, __ATOMIC_SEQ_CST))
          {
            pthread_mutex_unlock (&d->flush_lock);
            __atomic_fetch_sub (&d->inflight, 1, __ATOMIC_SEQ_CST);
            return EROFS;
          }
        werr = virtio_cond_wait_deadline (&d->flush_cv, &d->flush_lock,
                                          &deadline);
        if (werr == ETIMEDOUT)
          {
            pthread_mutex_unlock (&d->flush_lock);
            if (vblk_req_at_device (d))
              {
                vblk_req_late (&wait, "held behind unfinished requests");
                clock_gettime (CLOCK_REALTIME, &deadline);
                deadline.tv_sec += VBLK_LATE_SEC;
                werr = 0;
              }
            pthread_mutex_lock (&d->flush_lock);
          }
        if (werr != 0 && d->next_gen - d->done_gen >= VBLK_GEN_WINDOW)
          break;
        werr = 0;
      }
    if (werr != 0)
      {
        uint64_t behind = d->next_gen - d->done_gen - 1;

        pthread_mutex_unlock (&d->flush_lock);
        __atomic_fetch_sub (&d->inflight, 1, __ATOMIC_SEQ_CST);
        fprintf (stderr, "virtio-blk: %s sector %llu: refused, %llu "
                 "requests since an unfinished one which holds no slot\n",
                 vblk_req_name (type), (unsigned long long) sector,
                 (unsigned long long) behind);
        return ETIMEDOUT;
      }
    if (type == VBLK_T_OUT
        && __atomic_load_n (&d->writes_frozen, __ATOMIC_SEQ_CST))
      {
        pthread_mutex_unlock (&d->flush_lock);
        __atomic_fetch_sub (&d->inflight, 1, __ATOMIC_SEQ_CST);
        return EROFS;
      }
    gen = d->next_gen++;
    pthread_mutex_unlock (&d->flush_lock);
  }
  err = vblk_req_one_locked (d, type, sector, data_len, data_writable,
                             data, used, &wait);
  vblk_req_gen_done (d, gen);
  __atomic_fetch_sub (&d->inflight, 1, __ATOMIC_SEQ_CST);
  return err;
}

/* Chunked read/write: one descriptor chain per chunk, bounded by the
   effective max transfer, keeping every chunk a whole number of the
   transfer unit (512 bytes, or blk_size when negotiated).  *XFERRED is
   the byte count actually moved, so a mid-chain failure reports the
   partial transfer the way device_read/device_write do.  */
error_t
vblk_req_rw (struct vblk_dev *d, int is_write, uint64_t sector, void *data,
             size_t len, size_t *xferred)
{
  struct virtio_used_elem used;
  size_t done = 0, chunk, unit;
  uint64_t pos = sector;
  error_t err;

  *xferred = 0;
  unit = d->blk_size ? d->blk_size : VBLK_SECTOR_SIZE;

  while (len > 0)
    {
      chunk = len < d->max_transfer ? len : d->max_transfer;
      chunk -= chunk % unit;
      if (chunk == 0)
        {
          fprintf (stderr, "virtio-blk: max transfer %u below transfer unit "
                  "%zu\n", d->max_transfer, unit);
          return EIO;
        }

      err = vblk_req_one (d, is_write ? VBLK_T_OUT : VBLK_T_IN, pos, chunk,
                          !is_write, (char *) data + done, &used);
      if (err)
        {
          *xferred = done;
          return err;
        }
      done += chunk;
      if (vblk_verbose)
        fprintf (stderr, "virtio-blk: %s sector %llu +%zu ok (used len %u)\n",
                 is_write ? "write" : "read", (unsigned long long) pos,
                 chunk, used.len);
      pos += chunk / VBLK_SECTOR_SIZE;
      len -= chunk;
    }
  *xferred = done;

  if (is_write)
    {
      __atomic_fetch_add (&d->stats.writes, 1, __ATOMIC_RELAXED);
      __atomic_fetch_add (&d->stats.write_bytes, done, __ATOMIC_RELAXED);
    }
  else
    {
      __atomic_fetch_add (&d->stats.reads, 1, __ATOMIC_RELAXED);
      __atomic_fetch_add (&d->stats.read_bytes, done, __ATOMIC_RELAXED);
    }
  return 0;
}

error_t
vblk_req_flush (struct vblk_dev *d)
{
  struct virtio_used_elem used;
  uint64_t target;
  error_t err;

  /* Barrier first: snapshot the generation frontier under flush_lock
     (the same lock generations are taken under, so the snapshot is
     exactly the set of chains submitted before this call) and wait
     for every one of them to finish.  Only then post the flush chain:
     reaching the device after the writes it must make durable have
     completed is what makes the flush a barrier rather than just
     another concurrent chain.  Requests submitted after the snapshot
     are not covered and do not delay this flush.  */
  pthread_mutex_lock (&d->flush_lock);
  target = d->next_gen - 1;
  pthread_mutex_unlock (&d->flush_lock);
  if (target > 0)
    {
      err = vblk_req_wait_drain (d, target);
      if (err)
        return err;
    }

  err = vblk_req_one (d, VBLK_T_FLUSH, 0, 0, 0, NULL, &used);
  if (err)
    return err;
  __atomic_fetch_add (&d->stats.flushes, 1, __ATOMIC_RELAXED);
  return 0;
}
