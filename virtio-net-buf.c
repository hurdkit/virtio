/* virtio-net packet buffer pools and the RX service loop.

   RX: one contiguous DMA region of `hdr + frame cap` buffers, all posted
   to receiveq as single F_WRITE descriptors at init and replenished after
   every completion.  One buffer per frame is enough
   without MRG_RXBUF: QEMU refuses to deliver a frame that does not fit
   the posted buffer, which the length validation below counts as a drop.

   TX: the shared slot pool of `hdr + frame cap` slots, packed into
   256 KiB DMA chunks by virtio_pool_init.  Submission
   is serialized under tx_lock, but the lock is released before waiting
   for completion so writers can pipeline frames; the slot count bounds
   the in-flight frames.  A slot whose completion timed out stays marked
   so the device can never race a reused buffer, exactly the vblk_req_one
   discipline.

   Completion mapping: the used entry's id is the chain's head descriptor
   index; desc2slot/head2slot tables translate it back to a pool slot, so
   a foreign or stale id is counted as a bad completion instead of being
   dereferenced.  */

#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "virtio-net.h"

/* Live stats readout cadence (RX loop iterations between dumps).
   The counters in struct vnet_stats otherwise print only at
   teardown, which makes RX drop attribution impossible on a
   long-lived --serve daemon; dumping to /tmp/vnet-stats mirrors
   pfinet's /tmp/pfinet-stats. Gated by --stats (vnet_stats_dump,
   off by default); counting is unconditional (see
   virtio-net-hurd.c delivery path). */
#define VNET_STATS_DUMP_EVERY 8192
#define VNET_STATS_PATH "/tmp/vnet-stats"

static void
vnet_dump_stats (struct vnet_dev *d)
{
  char buf[1024];
  int len, fd;

  /* Single-writer fields are safe to read from the RX thread;
     bad_completions is atomic-updated but read here once per dump,
     a torn read only skews the printout. */
  len = snprintf (buf, sizeof buf,
                  "rx=%llu rx_bytes=%llu rx_bad=%llu delivered=%llu "
                  "delivery_attempt_fail=%llu tx=%llu tx_bytes=%llu tx_err=%llu "
                  "bad_completions=%llu poll_passes=%llu idle_waits=%llu "
                  "wait_timeouts=%llu rearm_races=%llu\n",
                  (unsigned long long) d->stats.rx_packets,
                  (unsigned long long) d->stats.rx_bytes,
                  (unsigned long long) d->stats.rx_bad,
                  (unsigned long long) d->stats.rx_delivered,
                  (unsigned long long) d->stats.rx_delivery_fail,
                  (unsigned long long) d->stats.tx_packets,
                  (unsigned long long) d->stats.tx_bytes,
                  (unsigned long long) d->stats.tx_errors,
                  (unsigned long long) d->stats.bad_completions,
                  (unsigned long long) d->stats.rx_poll_passes,
                  (unsigned long long) d->stats.rx_idle_waits,
                  (unsigned long long) d->stats.rx_wait_timeouts,
                  (unsigned long long) d->stats.rx_rearm_races);
  if (len < 0)
    return;
  fd = open (VNET_STATS_PATH, O_WRONLY | O_CREAT | O_TRUNC, 0644);
  if (fd < 0)
    return;
  if (len >= (int) sizeof buf)
    len = sizeof buf - 1;
  (void) write (fd, buf, len);
  close (fd);
}

/* The header the device reads/writes at buffer start: zeroed for
   no-offload TX (flags=0, GSO_NONE), validated as present for RX.  */
void
vnet_hdr_zero (char *buf)
{
  memset (buf, 0, VNET_HDR_SIZE);
}

error_t
vnet_buf_init (struct vnet_dev *d)
{
  size_t rx_region;
  uint16_t n, i;
  error_t err;

  /* Buffer geometry fixed at init from the negotiated config: RX buffers
     carry the frame cap (plan RX_FRAME_CAP) bounded by the conservative
     2048-byte total, TX slots carry the same cap.  */
  if (d->rx_buf_size == 0)
    d->rx_buf_size = VNET_HDR_SIZE + VNET_FRAME_CAP;
  if (d->rx_buf_size > VNET_RX_BUF_MAX)
    d->rx_buf_size = VNET_RX_BUF_MAX;

  /* Clamp the RX pool to the device-reported queue depth: a pool larger
     than a queue would strand slots that can never be posted.  The TX
     pool clamps itself inside virtio_pool_init.  */
  d->rx_nslots = d->rxq.num < VNET_RX_SLOTS ? d->rxq.num : VNET_RX_SLOTS;

  rx_region = (size_t) d->rx_nslots * d->rx_buf_size;
  err = virtio_dma_alloc (&d->pci, rx_region, (void **) &d->rx_bufs,
                          &d->rx_bufs_phys);
  if (err)
    {
      fprintf (stderr, "virtio-net: cannot allocate RX pool (%zu)\n",
               rx_region);
      return ENOMEM;
    }
  memset (d->rx_bufs, 0, rx_region);

  err = virtio_pool_init (&d->txpool, &d->pci, "virtio-net", &vnet_verbose,
                          VNET_TX_SLOTS, VNET_HDR_SIZE + VNET_FRAME_CAP,
                          d->txq.num);
  if (err)
    {
      vm_deallocate (mach_task_self (), (vm_address_t) d->rx_bufs,
                     (vm_size_t) rx_region);
      d->rx_bufs = NULL;
      return err;
    }

  d->rx_desc2slot = malloc ((size_t) d->rxq.num * sizeof (uint16_t));
  if (!d->rx_desc2slot)
    {
      vnet_buf_release (d);
      return ENOMEM;
    }
  for (i = 0; i < d->rxq.num; i++)
    d->rx_desc2slot[i] = VNET_NO_SLOT;
  d->rx_nretired = 0;
  pthread_mutex_init (&d->tx_lock, NULL);

  /* Prefill the receive queue: every slot becomes one writable
     descriptor.  The head-descriptor map is recorded before each post,
     the way the serialized blk engine does.  */
  for (n = 0; n < d->rx_nslots; n++)
    {
      struct virtio_buf buf;
      uint16_t head = d->rxq.free_head;

      buf.addr = d->rx_bufs_phys + (uint64_t) n * d->rx_buf_size;
      buf.len = d->rx_buf_size;
      buf.flags = VIRTQ_DESC_F_WRITE;
      err = virtio_queue_post_head_deferred (&d->rxq, &buf, 1, NULL);
      if (err)
        {
          fprintf (stderr, "virtio-net: RX prefill stalled at %u/%u: %s\n",
                   n, d->rx_nslots, strerror (err));
          goto fail;
        }
      d->rx_desc2slot[head] = n;
    }
  /* One kick publishes the whole prefill batch.  */
  virtio_queue_notify (&d->rxq);
  fprintf (stderr, "virtio-net: %u RX buffers of %zu bytes posted, "
           "%u TX slots\n", d->rx_nslots, d->rx_buf_size, d->txpool.nslots);
  return 0;
fail:
  vnet_buf_release (d);
  return err;
}

void
vnet_buf_release (struct vnet_dev *d)
{
  free (d->rx_desc2slot);
  d->rx_desc2slot = NULL;
  virtio_pool_release (&d->txpool);
  if (d->rx_bufs)
    {
      vm_deallocate (mach_task_self (), (vm_address_t) d->rx_bufs,
                     (vm_size_t) d->rx_nslots * d->rx_buf_size);
      d->rx_bufs = NULL;
    }
}

/* Consume one RX completion, validate it against the pool, and hand the
   Ethernet frame (after the virtio-net header) to the Hurd layer.  Posted
   buffers are reposted on every valid path; a completion whose id is not
   a posted buffer returns without reposting (counted as a bad completion),
   and a persistent replenish failure defers the slot.  So the queue never
   drains for posted buffers.  NOTIFY selects the legacy per-buffer kick
   (callers that post one buffer per wait) or a deferred kick the caller
   issues once per polling pass.  */
static void
vnet_rx_one (struct vnet_dev *d, struct virtio_used_elem *used, int notify)
{
  struct virtio_buf buf;
  uint16_t slot;

  if (used->id >= d->rxq.num
      || d->rx_desc2slot[used->id] == VNET_NO_SLOT)
    {
      fprintf (stderr, "virtio-net: RX completion id %u (len %u) is not a "
               "posted buffer\n", used->id, used->len);
      __atomic_fetch_add (&d->stats.bad_completions, 1, __ATOMIC_RELAXED);
      return;
    }

  slot = d->rx_desc2slot[used->id];
  d->rx_desc2slot[used->id] = VNET_NO_SLOT;

  /* QEMU writes used.len = bytes written (header + frame); anything else
     is malformed and dropped, but the buffer still goes back to the
     queue.  */
  if (used->len < VNET_HDR_SIZE || used->len > d->rx_buf_size)
    {
      if (vnet_verbose)
        fprintf (stderr, "virtio-net: RX completion len %u out of range, "
                 "dropped\n", used->len);
      d->stats.rx_bad++;
      goto repost;
    }

  {
    size_t frame_len = used->len - VNET_HDR_SIZE;

    if (frame_len < VNET_ETHER_HDR_SIZE)
      {
        if (vnet_verbose)
          fprintf (stderr, "virtio-net: RX frame of %zu bytes too short, "
                   "dropped\n", frame_len);
        d->stats.rx_bad++;
        goto repost;
      }

    d->stats.rx_packets++;
    d->stats.rx_bytes += frame_len;
    vnet_hurd_rx_all (d,
                      d->rx_bufs + (size_t) slot * d->rx_buf_size
                      + VNET_HDR_SIZE,
                      frame_len);
  }

 repost:
  {
    int retries;
    uint16_t post_head = d->rxq.free_head;

    buf.addr = d->rx_bufs_phys + (uint64_t) slot * d->rx_buf_size;
    buf.len = d->rx_buf_size;
    buf.flags = VIRTQ_DESC_F_WRITE;
    for (retries = 0; retries < VNET_RX_REPLENISH_RETRIES; retries++)
      {
        post_head = d->rxq.free_head;
        if ((notify
             ? virtio_queue_post_head (&d->rxq, &buf, 1, &post_head)
             : virtio_queue_post_head_deferred (&d->rxq, &buf, 1,
                                                &post_head)) == 0)
          break;
      }
    if (retries >= VNET_RX_REPLENISH_RETRIES)
      {
        /* Persistent replenish failure: record the slot for recovery and
           continue with reduced RX capacity until it can be reposted.  */
        fprintf (stderr, "virtio-net: RX replenish of slot %u failed "
                 "after %d retries; deferring slot\n", slot, retries);
        d->stats.rx_bad++;
        if (d->rx_nretired < VNET_RX_SLOTS)
          {
            uint16_t k;
            int dup = 0;
            for (k = 0; k < d->rx_nretired; k++)
              if (d->rx_retired[k] == slot)
                { dup = 1; break; }
            if (!dup)
              d->rx_retired[d->rx_nretired++] = slot;
          }
        return;
      }
    d->rx_desc2slot[post_head] = slot;
  }
}

/* Try to repost any RX slots that failed replenishment earlier.  */
static void
vnet_rx_recover_retired (struct vnet_dev *d)
{
  uint16_t i, j = 0;

  for (i = 0; i < d->rx_nretired; i++)
    {
      uint16_t slot = d->rx_retired[i];
      struct virtio_buf buf;
      uint16_t post_head;
      int retries, ok = 0;

      buf.addr = d->rx_bufs_phys + (uint64_t) slot * d->rx_buf_size;
      buf.len = d->rx_buf_size;
      buf.flags = VIRTQ_DESC_F_WRITE;
      for (retries = 0; retries < VNET_RX_REPLENISH_RETRIES; retries++)
        {
          post_head = d->rxq.free_head;
          if (virtio_queue_post_head (&d->rxq, &buf, 1, &post_head) == 0)
            {
              ok = 1;
              break;
            }
        }
      if (ok)
        d->rx_desc2slot[post_head] = slot;
      else
        d->rx_retired[j++] = slot;
    }
  d->rx_nretired = j;
}

/* One legacy-path iteration (EVENT_IDX not enabled): block for one
   completion, deliver it, batch-drain the rest, recover.  The wait
   timeout is the lost-interrupt fallback and the teardown poll
   interval, so every error below continues the loop rather than
   spinning or exiting.  */
static void
vnet_buf_rx_legacy_once (struct vnet_dev *d)
{
  struct virtio_used_elem used;
  error_t err;

  vnet_rx_recover_retired (d);
  err = virtio_queue_wait_used (&d->rxq, 1, &used);
  if (err == ETIMEDOUT)
    return;
  if (err)
    {
      fprintf (stderr, "virtio-net: RX wait failed: %s\n",
               strerror (err));
      __atomic_fetch_add (&d->stats.bad_completions, 1, __ATOMIC_RELAXED);
      return;
    }
  vnet_rx_one (d, &used, 1);
  /* Batch-drain any additional completions already available.  */
  for (;;)
    {
      err = virtio_queue_try_pop_used (&d->rxq, &used);
      if (err == EAGAIN)
        break;
      if (err)
        {
          if (err == EIO)
            __atomic_fetch_add (&d->stats.bad_completions, 1,
                                __ATOMIC_RELAXED);
          else
            {
              fprintf (stderr, "virtio-net: RX pop failed: %s\n",
                       strerror (err));
              d->stats.rx_bad++;
            }
          break;
        }
      vnet_rx_one (d, &used, 1);
    }
  vnet_rx_recover_retired (d);
}

/* One moderated-path iteration (EVENT_IDX enabled, the
   publish -> barrier -> recheck -> sleep discipline).  Drains up to VNET_RX_POLL_BUDGET
   completions without blocking; only when the queue runs dry does it
   recover, arm the next-completion interrupt, recheck for the arm race,
   and sleep on the queue condvar.  The rearm recheck is what makes the
   sleep safe: a completion that raced the threshold publish cannot
   deliver an interrupt, but it is visible in the used index.  */
static void
vnet_buf_rx_poll_once (struct vnet_dev *d)
{
  struct virtio_used_elem used;
  uint16_t token;
  unsigned drained;
  error_t err;

  for (drained = 0; drained < VNET_RX_POLL_BUDGET; drained++)
    {
      err = virtio_queue_try_pop_used (&d->rxq, &used);
      if (err == EAGAIN)
        break;
      if (err)
        {
          /* Same accounting as the legacy batch drain: a bad used id
             was already skipped by the pop (K1-safe), anything else is
             logged and counted without spinning.  */
          if (err == EIO)
            __atomic_fetch_add (&d->stats.bad_completions, 1,
                                __ATOMIC_RELAXED);
          else
            {
              fprintf (stderr, "virtio-net: RX pop failed: %s\n",
                       strerror (err));
              d->stats.rx_bad++;
            }
          break;
        }
      vnet_rx_one (d, &used, 0);
    }

  if (drained == VNET_RX_POLL_BUDGET)
    {
      /* Still busy: keep polling with the device quiet.  No sleep can
         happen until the queue runs dry and the rearm below runs.  */
      d->stats.rx_poll_passes++;
      virtio_queue_disable_used_cb (&d->rxq);
      /* One kick publishes the whole pass's deferred replenish batch.  */
      virtio_queue_notify (&d->rxq);
      return;
    }

  vnet_rx_recover_retired (d);
  /* The deferred replenishes of this pass need exactly one kick; the
     recovery path (rare) kicked per post itself.  */
  if (drained)
    virtio_queue_notify (&d->rxq);
  token = virtio_queue_enable_used_cb_prepare (&d->rxq);
  if (virtio_queue_poll_used (&d->rxq, token))
    {
      d->stats.rx_rearm_races++;
      return;
    }
  d->stats.rx_idle_waits++;
  err = virtio_queue_wait_progress (&d->rxq, token, 1);
  if (err == 0 || err == ETIMEDOUT)
    {
      if (err == ETIMEDOUT)
        d->stats.rx_wait_timeouts++;
      return;
    }
  /* Unexpected wait error: same robustness contract as the legacy
     wait_used error path.  */
  fprintf (stderr, "virtio-net: RX wait failed: %s\n", strerror (err));
  __atomic_fetch_add (&d->stats.bad_completions, 1, __ATOMIC_RELAXED);
}

/* RX service loop: wait for completions, deliver, replenish.  Runs on its
   own thread; the periodic timeout is the lost-interrupt fallback that
   also provides the teardown poll interval.  */
void
vnet_buf_rx_loop (struct vnet_dev *d)
{
  unsigned long iter = 0;

  /* Atomic load: stopping is written by the teardown thread (quiesce
     or the daemon stop path) while this loop runs.  */
  while (!__atomic_load_n (&d->stopping, __ATOMIC_SEQ_CST))
    {
      if (d->rxq.event_idx_enabled)
        vnet_buf_rx_poll_once (d);
      else
        vnet_buf_rx_legacy_once (d);
      /* Periodic live readout when --stats was given; see
         VNET_STATS_DUMP_EVERY. */
      if (vnet_stats_dump && ++iter >= VNET_STATS_DUMP_EVERY)
        {
          iter = 0;
          vnet_dump_stats (d);
        }
    }
}
