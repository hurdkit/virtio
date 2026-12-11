/* virtio-serial protocol engine: bring-up in both transport forms,
   control handshake, per-port stream queues, one consumer thread.
   See virtio-serial.h for the consumption model.  Mirrors the
   input device's bring-up/claim/teardown discipline and the
   queue core's EVENT_IDX arm-per-wait rules. */

#include <errno.h>
#include <stdio.h>
#include <unistd.h>
#include <string.h>
#include <stdlib.h>
#include <time.h>

#include "virtio-serial.h"
#include "virtio-pci-modern.h"

int vser_verbose;
int vser_force_takeover;

/* Fill a port's in-buffer pool (defined with the public API below;
   the control handler needs it above its definition). */
error_t vser_dev_port_fill_ins (struct vser *s, uint32_t port_id);

/* ---- small helpers ------------------------------------------------- */

/* Little-endian field access on wire buffers: the host is x86_64,
   but the helpers keep every wire read explicit (repo pattern). */
static uint32_t
vser_rd32 (const uint8_t *p)
{
  /* memcpy form avoids alignment assumptions on DMA buffers. */
  return (uint32_t) p[0] | ((uint32_t) p[1] << 8) | ((uint32_t) p[2] << 16)
         | ((uint32_t) p[3] << 24);
}

static uint16_t
vser_rd16 (const uint8_t *p)
{
  return (uint16_t) p[0] | ((uint16_t) p[1] << 8);
}

static void
vser_wr32 (uint8_t *p, uint32_t v)
{
  p[0] = (uint8_t) v;
  p[1] = (uint8_t) (v >> 8);
  p[2] = (uint8_t) (v >> 16);
  p[3] = (uint8_t) (v >> 24);
}

static void
vser_wr16 (uint8_t *p, uint16_t v)
{
  p[0] = (uint8_t) v;
  p[1] = (uint8_t) (v >> 8);
}

static struct vser_port *
vser_port_of (struct vser *s, uint32_t id)
{
  if (id >= (uint32_t) s->bound_ports)
    return NULL;
  return &s->ports[id];
}

/* Queue index pair for SLOT (id >= 1 control-offset form; id 0 is
   the pre-control backward-compat pair). */
/* Mirror the plain fields into their atomic counterparts.  Caller
   holds dev_lock; readers load the atomics without it, which is
   what lets the FIFO reader avoid rx_lock -> dev_lock nesting. */
static void
vser_port_sync_atomic (struct vser_port *p)
{
  __atomic_store_n (&p->removed_atomic, p->removed,
                    __ATOMIC_SEQ_CST);
  __atomic_store_n (&p->host_connected_atomic, p->host_connected,
                    __ATOMIC_SEQ_CST);
}

static uint16_t
vser_in_qidx (uint32_t id)
{
  return id == 0 ? VSER_VQ_PORT0_IN : VSER_VQ_PORT_IN (id);
}

static uint16_t
vser_out_qidx (uint32_t id)
{
  return id == 0 ? VSER_VQ_PORT0_OUT : VSER_VQ_PORT_OUT (id);
}

/* ---- config -------------------------------------------------------- */

error_t
vser_dev_read_config (struct vser *s)
{
  uint32_t d0, d1;
  int modern = (s->pci.transport == VIRTIO_TRANSPORT_KIND_MODERN);

  /* Size-bounded reads (input lesson): the published config window
     is the 12-byte virtio_console_config.  Modern reads must stay
     inside the mapped modern_device_cfg_len; legacy reads stay
     inside the 12 bytes QEMU publishes.  Zero-fill the rest:
     bytes past the window are not config. */
  s->cols = s->rows = 0;
  s->max_nr_ports = 1;
  if (modern && s->pci.modern_device_cfg_len < 12)
    {
      fprintf (stderr, "virtio-serial: implausible config window %llu\n",
               (unsigned long long) s->pci.modern_device_cfg_len);
      return EIO;
    }
  d0 = virtio_pci_read_config (&s->pci, VSER_CFG_DWORD0);
  s->cols = (uint16_t) (d0 & 0xffff);
  s->rows = (uint16_t) (d0 >> 16);
  d1 = virtio_pci_read_config (&s->pci, VSER_CFG_MAX_PORTS);
  s->max_nr_ports = d1;
  if (s->max_nr_ports == 0)
    {
      /* A device that claims zero ports cannot carry the port 0
         queues this driver binds; refuse rather than index past. */
      fprintf (stderr, "virtio-serial: max_nr_ports is 0\n");
      return EIO;
    }
  if (vser_verbose)
    fprintf (stderr,
             "virtio-serial: config cols=%u rows=%u max_nr_ports=%u\n",
             s->cols, s->rows, s->max_nr_ports);
  return 0;
}

/* ---- control out posts ---------------------------------------------- */

static int
vser_ctrl_out_slot_of_head (struct vser *s, uint32_t head)
{
  int i;

  for (i = 0; i < VSER_CTRL_OUT_POOL; i++)
    if (s->ctrl_out_posted[i] && s->ctrl_out_heads[i] == head)
      return i;
  return -1;
}

/* Post one control message and (when COMPLETE_WAIT) await its
   completion: handshake replies are synchronous because QEMU
   processes control-out strictly in order and the guest's next
   state depends on the reply having been consumed. */
static error_t
vser_ctrl_send (struct vser *s, uint32_t id, uint16_t event,
               uint16_t value, const void *extra, size_t extra_len,
               int wait_complete)
{
  struct virtio_buf buf;
  uint8_t *slotbuf;
  uint64_t slotphys;
  size_t msglen;
  int slot = -1, i;
  error_t err;

  if (extra_len > VSER_CTRL_BUF_SIZE - VSER_CTRL_HDR_SIZE)
    return EMSGSIZE;
  /* Ledger: the consumer thread and guest open/close callers both
     post control messages; one lock keeps slot writes and posts
     atomic against each other. */
  pthread_mutex_lock (&s->ctrl_out_lock);
  if (s->ctrl_out_poisoned)
    {
      pthread_mutex_unlock (&s->ctrl_out_lock);
      return EIO;
    }
  for (i = 0; i < VSER_CTRL_OUT_POOL; i++)
    if (!s->ctrl_out_posted[i])
      {
        slot = i;
        break;
      }
  if (slot < 0)
    {
      pthread_mutex_unlock (&s->ctrl_out_lock);
      return EAGAIN;
    }
  slotbuf = s->ctrl_out_pool + slot * VSER_CTRL_BUF_SIZE;
  slotphys = s->ctrl_out_phys + slot * VSER_CTRL_BUF_SIZE;
  msglen = VSER_CTRL_HDR_SIZE + extra_len;
  memset (slotbuf, 0, VSER_CTRL_BUF_SIZE);
  vser_wr32 (slotbuf, id);
  vser_wr16 (slotbuf + 4, event);
  vser_wr16 (slotbuf + 6, value);
  if (extra_len)
    memcpy (slotbuf + VSER_CTRL_HDR_SIZE, extra, extra_len);

  buf.addr = slotphys;
  buf.len = (uint32_t) msglen;
  buf.flags = 0;
  /* Mark before posting: the completion may land before post
     returns, and the consumer maps it back by head. */
  s->ctrl_out_posted[slot] = 1;
  virtio_queue_enable_used_cb_prepare (&s->covq);
  err = virtio_queue_post_head (&s->covq, &buf, 1,
                                &s->ctrl_out_heads[slot]);
  if (err)
    {
      s->ctrl_out_posted[slot] = 0;
      pthread_mutex_unlock (&s->ctrl_out_lock);
      return err;
    }
  __atomic_fetch_add (&s->ctrl_tx, 1, __ATOMIC_RELAXED);
  if (vser_verbose)
    fprintf (stderr, "virtio-serial: ctrl tx id=%u event=%u value=%u "
             "(%zu bytes)\n", id, event, value, msglen);
  pthread_mutex_unlock (&s->ctrl_out_lock);
  if (!wait_complete)
    return 0;
  /* Completion is observed via the consumer's reap (the single
     covq consumer): poll the slot's posted flag under the lock
     instead of popping the queue here, which would race the reap
     for the same completion.  Bounded so a stopped device fails
     eventually instead of spinning.  On timeout the slot stays
     posted (truthful: the device may still complete it) and the
     pool is poisoned so no later poster reuses the slot and
     consumes the stale completion as its own; the caller fails
     the process and the next claimant's reset drains the device
     (input sts-poison discipline). */
  {
    int rounds;

    for (rounds = 0; rounds < VSER_CTRL_WAIT_ROUNDS; rounds++)
      {
        struct timespec ts = { 0, 1000 * 1000 };
        int posted;

        pthread_mutex_lock (&s->ctrl_out_lock);
        posted = s->ctrl_out_posted[slot];
        pthread_mutex_unlock (&s->ctrl_out_lock);
        if (!posted)
          return 0;
        /* Stop-aware: a teardown joining the consumer must not
           wait out the full 5 s completion bound (the consumer
           itself is the reaper, but DEVICE_READY's waiter runs
           on the start thread while stop comes from elsewhere).
           Poison exactly like a timeout: the slot may still be
           device-owned and its late completion must not be
           reaped as a later post's reply. */
        if (__atomic_load_n (&s->stop, __ATOMIC_SEQ_CST)
            || __atomic_load_n (&s->stopping, __ATOMIC_SEQ_CST))
          {
            pthread_mutex_lock (&s->ctrl_out_lock);
            s->ctrl_out_poisoned = 1;
            pthread_mutex_unlock (&s->ctrl_out_lock);
            return EIO;
          }
        nanosleep (&ts, NULL);
      }
    pthread_mutex_lock (&s->ctrl_out_lock);
    s->ctrl_out_poisoned = 1;
    pthread_mutex_unlock (&s->ctrl_out_lock);
    return ETIMEDOUT;
  }
}

/* Mark the consumer error once (exchange-guarded) and log it:
   serve mode has no later consumer_error check, so the first
   corrupt completion must be visible immediately. */
static void
vser_consumer_fail (struct vser *s)
{
  if (!__atomic_exchange_n (&s->consumer_error, 1, __ATOMIC_SEQ_CST))
    fprintf (stderr, "virtio-serial: consumer error (corrupt "
             "completion); stream state untrustworthy\n");
}

/* Reap completed control-out posts (consumer thread only): pop
   every pending completion and free its slot. */
static void
vser_ctrl_out_reap (struct vser *s)
{
  struct virtio_used_elem used;

  for (;;)
    {
      error_t err = virtio_queue_try_pop_used (&s->covq, &used);

      if (err == EAGAIN)
        return;
      if (err)
        {
          __atomic_fetch_add (&s->bad_completions, 1,
                              __ATOMIC_RELAXED);
          vser_consumer_fail (s);
          return;
        }
      pthread_mutex_lock (&s->ctrl_out_lock);
      {
        int slot = vser_ctrl_out_slot_of_head (s, used.id);

        if (slot >= 0)
          s->ctrl_out_posted[slot] = 0;
        else
          __atomic_fetch_add (&s->bad_completions, 1,
                              __ATOMIC_RELAXED);
      }
      pthread_mutex_unlock (&s->ctrl_out_lock);
    }
}

/* Post slot IDX of the control-in pool (host-readable). */
static error_t
vser_post_ctrl_in_slot (struct vser *s, int idx)
{
  struct virtio_buf buf;

  buf.addr = s->ctrl_in_phys + idx * VSER_CTRL_BUF_SIZE;
  buf.len = VSER_CTRL_BUF_SIZE;
  buf.flags = VIRTQ_DESC_F_WRITE;
  return virtio_queue_post_head (&s->civq, &buf, 1,
                                 &s->ctrl_in_heads[idx]);
}

static int
vser_ctrl_in_slot_of_head (struct vser *s, uint32_t head)
{
  int i;

  for (i = 0; i < VSER_CTRL_IN_POOL; i++)
    if (s->ctrl_in_posted[i] && s->ctrl_in_heads[i] == head)
      return i;
  return -1;
}

/* ---- inbound FIFO --------------------------------------------------- */

/* Append a chunk to the port FIFO.  The consumer thread is the only
   producer; readers drain under rx_lock.  Returns bytes accepted;
   the caller counts any shortfall as dropped (never silent). */
static size_t
vser_rx_push (struct vser_port *p, const uint8_t *data, size_t len)
{
  size_t n = len, i;

  pthread_mutex_lock (&p->rx_lock);
  if (n > VSER_RX_RING_SIZE - p->rx_count)
    n = VSER_RX_RING_SIZE - p->rx_count;
  for (i = 0; i < n; i++)
    {
      p->rx_ring[p->rx_tail] = data[i];
      p->rx_tail = (p->rx_tail + 1) % VSER_RX_RING_SIZE;
      p->rx_count++;
    }
  pthread_cond_broadcast (&p->rx_cv);
  pthread_mutex_unlock (&p->rx_lock);
  return n;
}

/* ---- per-port stream posts ------------------------------------------ */

static error_t
vser_post_in_slot (struct vser_port *p, int idx)
{
  struct virtio_buf buf;

  buf.addr = p->in_pool_phys + idx * VSER_IO_BUF_SIZE;
  buf.len = VSER_IO_BUF_SIZE;
  buf.flags = VIRTQ_DESC_F_WRITE;
  return virtio_queue_post_head (&p->inq, &buf, 1, &p->in_heads[idx]);
}

static int
vser_in_slot_of_head (struct vser_port *p, uint32_t head)
{
  int i;

  for (i = 0; i < VSER_IN_POOL; i++)
    if (p->in_posted[i] && p->in_heads[i] == head)
      return i;
  return -1;
}

static int
vser_out_slot_of_head (struct vser_port *p, uint32_t head)
{
  int i;

  for (i = 0; i < VSER_OUT_POOL; i++)
    if (p->out_state[i] == VSER_OUT_POSTED && p->out_heads[i] == head)
      return i;
  return -1;
}

/* ---- control message handling (consumer thread) --------------------- */

static const char *
vser_ctrl_event_name (uint16_t event)
{
  switch (event)
    {
    case VSER_CTRL_DEVICE_READY: return "DEVICE_READY";
    case VSER_CTRL_PORT_ADD: return "PORT_ADD";
    case VSER_CTRL_PORT_REMOVE: return "PORT_REMOVE";
    case VSER_CTRL_PORT_READY: return "PORT_READY";
    case VSER_CTRL_CONSOLE_PORT: return "CONSOLE_PORT";
    case VSER_CTRL_RESIZE: return "RESIZE";
    case VSER_CTRL_PORT_OPEN: return "PORT_OPEN";
    case VSER_CTRL_PORT_NAME: return "PORT_NAME";
    default: return "UNKNOWN";
    }
}

/* Post a payload-less control message, retrying briefly on
   pool-full (EAGAIN): the consumer reaps ctrl-out continuously,
   so a momentarily full pool drains within a few ms.  Silently
   dropping PORT_READY/OPEN desyncs host state for the port's
   lifetime, which is worse than a short spin here.  Returns the
   final error (EAGAIN after the bound, EIO when poisoned). */
static error_t
vser_ctrl_send_retry (struct vser *s, uint32_t id, uint16_t event,
                      uint16_t value)
{
  error_t err = EAGAIN;
  int tries;

  for (tries = 0; tries < 100 && err == EAGAIN; tries++)
    {
      if (__atomic_load_n (&s->stop, __ATOMIC_SEQ_CST)
          || __atomic_load_n (&s->stopping, __ATOMIC_SEQ_CST))
        return EIO;
      err = vser_ctrl_send (s, id, event, value, NULL, 0, 0);
      if (err == EAGAIN)
        usleep (1000);
    }
  return err;
}

/* Handle one host-to-guest control message body (BUF/LEN).  Runs on
   the consumer thread; port_open/close go through the public API
   which only needs dev_lock + ctrl_out_lock. */
static void
vser_handle_ctrl (struct vser *s, const uint8_t *buf, size_t len)
{
  uint32_t id;
  uint16_t event, value;
  struct vser_port *p;

  if (len < VSER_CTRL_HDR_SIZE)
    {
      __atomic_fetch_add (&s->bad_ctrl, 1, __ATOMIC_RELAXED);
      return;
    }
  id = vser_rd32 (buf);
  event = vser_rd16 (buf + 4);
  value = vser_rd16 (buf + 6);
  __atomic_fetch_add (&s->ctrl_rx, 1, __ATOMIC_RELAXED);
  if (vser_verbose)
    fprintf (stderr, "virtio-serial: ctrl rx %s id=%u value=%u (%zu bytes)\n",
             vser_ctrl_event_name (event), id, value, len);

  switch (event)
    {
    case VSER_CTRL_PORT_ADD:
      {
        error_t err;

        if (id >= (uint32_t) s->bound_ports)
          {
            /* Past the D6 cap: counted, never bound.  Replying
               PORT_READY would resurrect a port we cannot queue;
               stay silent (the host tolerates it) and report. */
            __atomic_fetch_add (&s->port_adds_overflow, 1,
                                __ATOMIC_RELAXED);
            if (vser_verbose)
              fprintf (stderr, "virtio-serial: PORT_ADD id=%u past cap "
                       "(%d bound), dropped\n", id, s->bound_ports);
            return;
          }
        p = &s->ports[id];
        pthread_mutex_lock (&s->dev_lock);
        if (!p->present)
          {
            /* Fresh (re)add: clear state a prior incarnation left
               (stale name/carrier from before REMOVE would make a
               re-added port resolve under its old host name). */
            p->present = 1;
            p->removed = 0;
            p->host_connected = 0;
            p->is_console = 0;
            p->have_name = 0;
            p->name_truncated = 0;
            p->name[0] = '\0';
            p->open_name[0] = '\0';
            vser_port_sync_atomic (p);
            __atomic_fetch_add (&s->port_adds_seen, 1,
                                __ATOMIC_RELAXED);
          }
        pthread_mutex_unlock (&s->dev_lock);
        /* Linux add_port() posts in-buffers, then PORT_READY(1);
           mirrors the queue-readiness gate: the host will not
           complete anything on this port's in-queue until buffers
           are posted and the port is guest-connected. */
        err = vser_dev_port_fill_ins (s, id);
        if (err && err != ENOSPC)
          {
            __atomic_fetch_add (&s->bad_completions, 1,
                                __ATOMIC_RELAXED);
            vser_ctrl_send_retry (s, id, VSER_CTRL_PORT_READY, 0);
            return;
          }
        {
          error_t serr = vser_ctrl_send_retry (s, id, VSER_CTRL_PORT_READY, 1);

          if (serr)
            __atomic_fetch_add (&s->bad_completions, 1,
                                __ATOMIC_RELAXED);
        }
        return;
      }
    case VSER_CTRL_PORT_REMOVE:
      p = vser_port_of (s, id);
      if (!p)
        {
          __atomic_fetch_add (&s->bad_ctrl, 1, __ATOMIC_RELAXED);
          return;
        }
      pthread_mutex_lock (&s->dev_lock);
      p->present = 0;
      p->removed = 1;
      p->guest_connected = 0;
      vser_port_sync_atomic (p);
      pthread_mutex_unlock (&s->dev_lock);
      __atomic_fetch_add (&s->port_removes, 1, __ATOMIC_RELAXED);
      /* Wake FIFO readers: a removed port reads as EOF once the
         buffered bytes are drained. */
      pthread_mutex_lock (&p->rx_lock);
      pthread_cond_broadcast (&p->rx_cv);
      pthread_mutex_unlock (&p->rx_lock);
      return;
    case VSER_CTRL_CONSOLE_PORT:
      p = vser_port_of (s, id);
      if (p && value)
        {
          pthread_mutex_lock (&s->dev_lock);
          p->is_console = 1;
          pthread_mutex_unlock (&s->dev_lock);
        }
      return;
    case VSER_CTRL_PORT_OPEN:
      p = vser_port_of (s, id);
      if (!p)
        {
          __atomic_fetch_add (&s->bad_ctrl, 1, __ATOMIC_RELAXED);
          return;
        }
      pthread_mutex_lock (&s->dev_lock);
      p->host_connected = value ? 1 : 0;
      vser_port_sync_atomic (p);
      pthread_mutex_unlock (&s->dev_lock);
      if (!value)
        {
          /* Mirror Linux reclaim-on-close: wake writers so they
             observe the new host state instead of sleeping on a
             stale snapshot. */
          pthread_mutex_lock (&p->out_lock);
          pthread_cond_broadcast (&p->out_cv);
          pthread_mutex_unlock (&p->out_lock);
        }
      return;
    case VSER_CTRL_PORT_NAME:
      {
        size_t avail, copylen;

        p = vser_port_of (s, id);
        if (!p)
          {
            __atomic_fetch_add (&s->bad_ctrl, 1, __ATOMIC_RELAXED);
            return;
          }
        if (len <= VSER_CTRL_HDR_SIZE)
          return;
        avail = len - VSER_CTRL_HDR_SIZE;
        /* PORT_NAME is host-controlled text (plan SR4): bounded
           copy, always NUL-terminated, truncation flagged so the
           device-open namespace never invents a longer name. */
        copylen = avail < VSER_NAME_MAX ? avail : VSER_NAME_MAX;
        pthread_mutex_lock (&s->dev_lock);
        memcpy (p->name, buf + VSER_CTRL_HDR_SIZE, copylen);
        p->name[copylen] = '\0';
        p->have_name = copylen > 0;
        p->name_truncated = avail > copylen;
        /* Device-open name: verbatim when it fits; else a bounded
           prefix plus a port-id suffix so two distinct long host
           names sharing the prefix stay distinguishable (SR4). */
        if (!p->name_truncated)
          {
            memcpy (p->open_name, p->name, copylen + 1);
          }
        else
          {
            size_t keep = VSER_NAME_MAX - 4; /* "-<id>" + NUL headroom */
            char suffix[16];
            size_t slen;

            if (keep > copylen)
              keep = copylen;
            memcpy (p->open_name, p->name, keep);
            snprintf (suffix, sizeof suffix, "-%u", id);
            slen = strlen (suffix);
            memcpy (p->open_name + keep, suffix, slen + 1);
          }
        pthread_mutex_unlock (&s->dev_lock);
        return;
      }
    case VSER_CTRL_RESIZE:
      /* F_SIZE is never negotiated (plan S4): a resize carries
         cols/rows for a console port we do not model.  Count and
         ignore rather than misapplying it to another port. */
      __atomic_fetch_add (&s->bad_ctrl, 1, __ATOMIC_RELAXED);
      return;
    default:
      __atomic_fetch_add (&s->bad_ctrl, 1, __ATOMIC_RELAXED);
      return;
    }
}

/* ---- consumer thread -------------------------------------------------- */

/* Drain one port's in-queue completions; returns completions seen. */
static int
vser_drain_port_in (struct vser *s, struct vser_port *p)
{
  struct virtio_used_elem used;
  int drained = 0;

  for (;;)
    {
      int slot;
      error_t err = virtio_queue_try_pop_used (&p->inq, &used);

      if (err == EAGAIN)
        return drained;
      if (err)
        {
          /* Corrupt used entry (id out of range): the queue core
             already advanced past it (K1-safe), but the exchange
             is untrustworthy from here, so fail visibly. */
          __atomic_fetch_add (&s->bad_completions, 1,
                              __ATOMIC_RELAXED);
          vser_consumer_fail (s);
          return drained + 1;
        }
      drained++;
      pthread_mutex_lock (&p->in_lock);
      slot = vser_in_slot_of_head (p, used.id);
      pthread_mutex_unlock (&p->in_lock);
      if (slot < 0 || used.len > VSER_IO_BUF_SIZE)
        {
          __atomic_fetch_add (&s->bad_completions, 1,
                              __ATOMIC_RELAXED);
          if (slot >= 0)
            {
              /* Oversize completion: recycle the slot anyway --
                 leaking it would shrink the backpressure pool by
                 one per corrupt entry until the port starves. */
              pthread_mutex_lock (&p->in_lock);
              p->in_posted[slot] = 0;
              if (vser_post_in_slot (p, slot) == 0)
                p->in_posted[slot] = 1;
              pthread_mutex_unlock (&p->in_lock);
            }
          continue;
        }
      pthread_mutex_lock (&p->in_lock);
      p->in_posted[slot] = 0;
      pthread_mutex_unlock (&p->in_lock);
      if (used.len > 0)
        {
          uint8_t *data = p->in_pool + slot * VSER_IO_BUF_SIZE;
          size_t pushed;

          /* FIFO overflow (host flooded past the ring) drops the
             tail and counts it: the alternative (stalling the
             repost) would deadlock the handshake burst. */
          pushed = vser_rx_push (p, data, used.len);
          if (pushed < used.len)
            __atomic_fetch_add (&s->rx_dropped_bytes,
                                used.len - pushed,
                                __ATOMIC_RELAXED);
          __atomic_fetch_add (&p->bytes_in, used.len,
                              __ATOMIC_RELAXED);
          __atomic_fetch_add (&s->bytes_in_total, used.len,
                              __ATOMIC_RELAXED);
          if (s->on_rx)
            s->on_rx (s->on_rx_ctx, p->id, data, used.len);
        }
      /* Repost immediately: the ring depth is the backpressure
         pool, and a consumed buffer handed straight back keeps the
         device completing (input precedent).  The chunk was copied
         to the FIFO (or the callback) above, so the device may
         overwrite the slot now. */
      pthread_mutex_lock (&p->in_lock);
      if (vser_post_in_slot (p, slot) == 0)
        p->in_posted[slot] = 1;
      else
        __atomic_fetch_add (&s->bad_completions, 1, __ATOMIC_RELAXED);
      pthread_mutex_unlock (&p->in_lock);
    }
}

/* Drain one port's out-queue completions (annotate slots DONE). */
static int
vser_drain_port_out (struct vser *s, struct vser_port *p)
{
  struct virtio_used_elem used;
  int drained = 0;

  for (;;)
    {
      int slot;
      error_t err = virtio_queue_try_pop_used (&p->outq, &used);

      if (err == EAGAIN)
        return drained;
      if (err)
        {
          __atomic_fetch_add (&s->bad_completions, 1,
                              __ATOMIC_RELAXED);
          vser_consumer_fail (s);
          return drained + 1;
        }
      drained++;
      pthread_mutex_lock (&p->out_lock);
      slot = vser_out_slot_of_head (p, used.id);
      if (slot >= 0)
        {
          p->out_state[slot] = VSER_OUT_DONE;
          pthread_cond_broadcast (&p->out_cv);
        }
      else
        __atomic_fetch_add (&s->bad_completions, 1,
                            __ATOMIC_RELAXED);
      pthread_mutex_unlock (&p->out_lock);
    }
}

/* One consumer pass over every queue; returns total events seen. */
static int
vser_consumer_pass (struct vser *s)
{
  struct virtio_used_elem used;
  int events = 0;
  int i;

  /* Control-in: decode, handle, repost.  Repost before handling so
     a burst that fills the pool still makes room for the replies'
     own completions (handshake case). */
  /* Arm control-in before draining: EVENT_IDX discipline. */
  virtio_queue_enable_used_cb_prepare (&s->civq);
  for (;;)
    {
      int slot;
      uint8_t copy[VSER_CTRL_BUF_SIZE];
      size_t clen;
      error_t err = virtio_queue_try_pop_used (&s->civq, &used);

      if (err == EAGAIN)
        break;
      if (err)
        {
          __atomic_fetch_add (&s->bad_completions, 1,
                              __ATOMIC_RELAXED);
          vser_consumer_fail (s);
          events += 1;
          break;
        }
      events++;
      pthread_mutex_lock (&s->ctrl_in_lock);
      slot = vser_ctrl_in_slot_of_head (s, used.id);
      pthread_mutex_unlock (&s->ctrl_in_lock);
      if (slot < 0 || used.len == 0 || used.len > VSER_CTRL_BUF_SIZE)
        {
          __atomic_fetch_add (&s->bad_completions, 1,
                              __ATOMIC_RELAXED);
          if (slot >= 0)
            {
              pthread_mutex_lock (&s->ctrl_in_lock);
              s->ctrl_in_posted[slot] = 0;
              if (vser_post_ctrl_in_slot (s, slot) == 0)
                s->ctrl_in_posted[slot] = 1;
              pthread_mutex_unlock (&s->ctrl_in_lock);
            }
          continue;
        }
      /* Copy out before the repost lets the device overwrite. */
      clen = used.len;
      memcpy (copy, s->ctrl_in_pool + slot * VSER_CTRL_BUF_SIZE, clen);
      pthread_mutex_lock (&s->ctrl_in_lock);
      s->ctrl_in_posted[slot] = 0;
      if (vser_post_ctrl_in_slot (s, slot) == 0)
        s->ctrl_in_posted[slot] = 1;
      pthread_mutex_unlock (&s->ctrl_in_lock);
      vser_handle_ctrl (s, copy, clen);
    }

  /* Control-out reaps (posts retire asynchronously). */
  vser_ctrl_out_reap (s);

  for (i = 0; i < s->bound_ports; i++)
    {
      struct vser_port *p = &s->ports[i];

      virtio_queue_enable_used_cb_prepare (&p->inq);
      events += vser_drain_port_in (s, p);
      virtio_queue_enable_used_cb_prepare (&p->outq);
      events += vser_drain_port_out (s, p);
    }
  return events;
}

/* Wait (one slice) on QUEUE for progress past TOKEN, or until any
   already-armed queue shows progress.  Used by the round-robin
   below: each queue is armed (prepare) exactly once per wait cycle
   and its token is the one waited on, so there is no double-arm. */
static int
vser_queue_progress (struct virtio_queue *q)
{
  uint16_t token = virtio_queue_enable_used_cb_prepare (q);

  if (virtio_queue_poll_used (q, token))
    return 1;
  return virtio_queue_wait_progress_ms (q, token, VSER_QUEUE_WAIT_MS) == 0;
}

/* Suppress interrupts on every consumer queue (budgeted-drain
   discipline: while polling a flood, stay quiet so the stop flag
   is still observed promptly). */
static void
vser_disarm_all (struct vser *s)
{
  int i;

  virtio_queue_disable_used_cb (&s->civq);
  virtio_queue_disable_used_cb (&s->covq);
  for (i = 0; i < s->bound_ports; i++)
    {
      virtio_queue_disable_used_cb (&s->ports[i].inq);
      virtio_queue_disable_used_cb (&s->ports[i].outq);
    }
}

static void *
vser_consumer_main (void *arg)
{
  struct vser *s = arg;
  int budget;

  while (!__atomic_load_n (&s->stop, __ATOMIC_SEQ_CST))
    {
      int events = 0;

      /* Arm before every wait (the gpu/arm-once lesson): each
         queue is prepared once per cycle and waited on with that
         exact token.  The IRQ handler broadcasts only the queue
         that completed, so waits round-robin over civq, covq, and
         every port queue with a short slice: a completion on any
         queue wakes promptly (its own wait returns progress), and
         the worst-case cross-queue notice is one slice
         (VSER_WAIT_SLICE_MS) instead of the old single-queue
         sleep's full timeout.  Stop is re-checked between queues
         and after a full quiet cycle. */
      {
        int progressed = 0;
        int qi;

        progressed |= vser_queue_progress (&s->civq);
        if (!progressed && !__atomic_load_n (&s->stop,
                                             __ATOMIC_SEQ_CST))
          progressed |= vser_queue_progress (&s->covq);
        for (qi = 0; !progressed && qi < s->bound_ports; qi++)
          {
            if (__atomic_load_n (&s->stop, __ATOMIC_SEQ_CST))
              break;
            progressed |= vser_queue_progress (&s->ports[qi].inq);
            if (!progressed)
              progressed |= vser_queue_progress (&s->ports[qi].outq);
          }
        if (!progressed)
        {
          /* Quiet cycle: all queues timed out within their slices.
             consumer_error is reserved for queue corruption (EIO
             pops) and real wait failures; a timeout here is the
             normal idle/stop path, not an error.  Loop to re-check
             stop at the top. */
          continue;
        }
      }

      /* Budgeted passes so a flood cannot starve the stop flag
         (input discipline): suppress interrupts after a full
         budget and re-arm on the next iteration. */
      for (budget = 0; budget < VSER_DRAIN_BUDGET; budget++)
        {
          int n = vser_consumer_pass (s);

          events += n;
          if (n == 0)
            break;
        }
      if (events >= VSER_DRAIN_BUDGET)
        vser_disarm_all (s);
    }
  return NULL;
}

/* ---- port open/close (public) ---------------------------------------- */

error_t
vser_dev_port_open (struct vser *s, uint32_t port_id)
{
  struct vser_port *p = vser_port_of (s, port_id);
  int first = 0;
  error_t err = 0;

  if (!p)
    return ENODEV;
  pthread_mutex_lock (&p->trans_lock);
  pthread_mutex_lock (&s->dev_lock);
  if (!p->present || p->removed)
    {
      pthread_mutex_unlock (&s->dev_lock);
      pthread_mutex_unlock (&p->trans_lock);
      return ENODEV;
    }
  if (p->handles == 0)
    {
      first = 1;
      p->guest_connected = 1;
    }
  p->handles++;
  pthread_mutex_unlock (&s->dev_lock);

  if (first && s->multiport)
    {
      /* Tell the host the guest side opened (Linux port_fops_open).
         The post runs under trans_lock (ctrl_out_lock is a leaf
         and this never waits), so OPEN(1)/OPEN(0) stay ordered
         against concurrent closes.  Pool-full retries briefly:
         silently dropping OPEN(1) desyncs host-side accounting
         for the life of the open (the old code deferred forever). */
      err = vser_ctrl_send_retry (s, port_id, VSER_CTRL_PORT_OPEN, 1);
      if (err)
        {
          pthread_mutex_lock (&s->dev_lock);
          if (--p->handles == 0)
            p->guest_connected = 0;
          pthread_mutex_unlock (&s->dev_lock);
          pthread_mutex_unlock (&p->trans_lock);
          return err;
        }
    }
  pthread_mutex_unlock (&p->trans_lock);
  return 0;
}

error_t
vser_dev_port_close (struct vser *s, uint32_t port_id)
{
  struct vser_port *p = vser_port_of (s, port_id);
  int last = 0;

  if (!p)
    return ENODEV;
  pthread_mutex_lock (&p->trans_lock);
  pthread_mutex_lock (&s->dev_lock);
  if (p->handles == 0)
    {
      /* Spurious/double close (engine callers beyond the hurd
         layer's idempotent close): no handle was held, so no
         transition happened and no PORT_OPEN(0) may be sent.
         Re-sending it would tell the host the guest closed a
         port it never opened (and could drop a later opener's
         state).  Count it on the close path as a no-op. */
      pthread_mutex_unlock (&s->dev_lock);
      pthread_mutex_unlock (&p->trans_lock);
      return 0;
    }
  p->handles--;
  if (p->handles == 0)
    {
      last = 1;
      if (s->multiport)
        p->guest_connected = 0;
      /* Non-multiport: guest_connected is implicit and never
         cleared guest-side (QEMU sets it at DRIVER_OK). */
    }
  pthread_mutex_unlock (&s->dev_lock);

  if (last && s->multiport)
    {
      error_t err = vser_ctrl_send_retry (s, port_id, VSER_CTRL_PORT_OPEN, 0);

      if (err && vser_verbose)
        fprintf (stderr, "virtio-serial: PORT_OPEN(0) id=%u: %s\n",
                 port_id, strerror (err));
      /* Pool-full here loses the close notification; the next
         open's OPEN(1) resyncs host state, and guest_connected
         clearing below is already done under dev_lock. */
    }
  pthread_mutex_unlock (&p->trans_lock);
  return 0;
}

error_t
vser_dev_port_fill_ins (struct vser *s, uint32_t port_id)
{
  struct vser_port *p = vser_port_of (s, port_id);
  int i;
  error_t err = 0;

  if (!p || !p->bound)
    return ENODEV;
  pthread_mutex_lock (&p->in_lock);
  for (i = 0; i < VSER_IN_POOL; i++)
    if (!p->in_posted[i])
      {
        err = vser_post_in_slot (p, i);
        if (err)
          {
            pthread_mutex_unlock (&p->in_lock);
            return err;
          }
        p->in_posted[i] = 1;
      }
  pthread_mutex_unlock (&p->in_lock);
  return err;
}

/* ---- FIFO read/write (public) ---------------------------------------- */

static void
vser_deadline (struct timespec *dl, int timeout_sec)
{
  clock_gettime (CLOCK_REALTIME, dl);
  dl->tv_sec += timeout_sec;
}

static int
vser_deadline_passed (const struct timespec *dl)
{
  struct timespec now;

  clock_gettime (CLOCK_REALTIME, &now);
  if (now.tv_sec != dl->tv_sec)
    return now.tv_sec > dl->tv_sec;
  return now.tv_nsec >= dl->tv_nsec;
}

error_t
vser_dev_port_read (struct vser *s, uint32_t port_id, void *buf,
                    size_t len, int timeout_sec, size_t *nread)
{
  struct vser_port *p = vser_port_of (s, port_id);
  struct timespec deadline;
  int have_deadline = timeout_sec >= 0;

  *nread = 0;
  if (!p || !p->bound)
    return ENODEV;
  if (len == 0)
    return 0;
  if (have_deadline)
    vser_deadline (&deadline, timeout_sec);

  pthread_mutex_lock (&p->rx_lock);
  for (;;)
    {
      size_t n, i;
      int stop = __atomic_load_n (&s->stop, __ATOMIC_SEQ_CST);
      /* Atomic snapshot, no dev_lock under rx_lock: the consumer's
         PORT_REMOVE path takes dev_lock -> rx_lock, so nesting the
         reverse here would invert the order and could deadlock.
         The atomic mirror is refreshed under dev_lock by every
         writer of removed (see vser_port_sync_atomic). */
      int removed = __atomic_load_n (&p->removed_atomic,
                                     __ATOMIC_SEQ_CST);

      if (p->rx_count > 0)
        {
          n = p->rx_count < len ? p->rx_count : len;
          for (i = 0; i < n; i++)
            {
              ((uint8_t *) buf)[i] = p->rx_ring[p->rx_head];
              p->rx_head = (p->rx_head + 1) % VSER_RX_RING_SIZE;
              p->rx_count--;
            }
          *nread = n;
          pthread_mutex_unlock (&p->rx_lock);
          return 0;
        }
      if (removed || stop)
        {
          /* EOF: drained ring on a removed/stopping port.  A
             timeout-0 caller also lands here only when removed or
             stopping; otherwise it falls through to EAGAIN. */
          pthread_mutex_unlock (&p->rx_lock);
          return 0;
        }
      if (have_deadline && vser_deadline_passed (&deadline))
        {
          pthread_mutex_unlock (&p->rx_lock);
          return EAGAIN;
        }
      {
        struct timespec slice;

        clock_gettime (CLOCK_REALTIME, &slice);
        slice.tv_nsec += VSER_WAIT_SLICE_MS * 1000 * 1000;
        if (slice.tv_nsec >= 1000000000L)
          {
            slice.tv_sec += 1;
            slice.tv_nsec -= 1000000000L;
          }
        if (have_deadline && slice.tv_sec * 1000000000LL + slice.tv_nsec
            > deadline.tv_sec * 1000000000LL + deadline.tv_nsec)
          slice = deadline;
        pthread_cond_timedwait (&p->rx_cv, &p->rx_lock, &slice);
      }
    }
}

error_t
vser_dev_port_write (struct vser *s, uint32_t port_id, const void *data,
                     size_t len, int timeout_sec, size_t *written)
{
  struct vser_port *p = vser_port_of (s, port_id);
  struct timespec deadline;
  struct timespec completion_deadline;
  int have_deadline = timeout_sec >= 0;
  size_t done = 0;
  error_t err = 0;

  *written = 0;
  if (!p || !p->bound)
    return ENODEV;
  if (len == 0)
    return 0;

  /* Teardown gate entry (blk discipline): CAS-increment inflight
     only while stopping is clear and the gate is unsealed;
     quiesce seals by CAS-ing inflight to -1, against which this
     CAS always fails.  Every exit below decrements via out_done. */
  {
    int cur = __atomic_load_n (&s->inflight, __ATOMIC_SEQ_CST);

    for (;;)
      {
        if (cur < 0 || __atomic_load_n (&s->stopping, __ATOMIC_SEQ_CST))
          return EIO;
        if (__atomic_compare_exchange_n (&s->inflight, &cur, cur + 1, 0,
                                         __ATOMIC_SEQ_CST,
                                         __ATOMIC_SEQ_CST))
          break;
      }
  }

  if (have_deadline)
    {
      vser_deadline (&deadline, timeout_sec);
      /* Slot wait uses `deadline` (NOWAIT=0 fails fast).  The
         posted-chunk completion wait uses completion_deadline:
         same bound for positive timeouts, safety bound for 0. */
      vser_deadline (&completion_deadline,
                     timeout_sec > 0 ? timeout_sec
                                     : VSER_NOWAIT_WRITE_DEADLINE_SEC);
    }

  while (done < len)
    {
      int slot = -1, i;
      size_t chunk;
      int host_open, removed;

      /* Snapshot via atomics (no dev_lock held across out_lock):
         the plain fields are authoritative for --status, these
         mirrors are the lock-free read view writers use. */
      host_open = __atomic_load_n (&p->host_connected_atomic,
                                   __ATOMIC_SEQ_CST);
      removed = __atomic_load_n (&p->removed_atomic,
                                 __ATOMIC_SEQ_CST);
      if (removed)
        {
          err = EIO;
          break;
        }

      pthread_mutex_lock (&p->out_lock);
      if (p->out_poisoned)
        {
          pthread_mutex_unlock (&p->out_lock);
          err = EIO;
          break;
        }
      for (i = 0; i < VSER_OUT_POOL; i++)
        if (p->out_state[i] == VSER_OUT_FREE)
          {
            slot = i;
            break;
          }
      if (slot < 0)
        {
          /* Pool full: wait for a completion (bounded slices so
             stop/removal and the deadline are still observed). */
          struct timespec slice;

          clock_gettime (CLOCK_REALTIME, &slice);
          slice.tv_sec += VSER_WAIT_SLICE_MS / 1000;
          slice.tv_nsec += (VSER_WAIT_SLICE_MS % 1000) * 1000 * 1000;
          if (slice.tv_nsec >= 1000000000L)
            {
              slice.tv_sec += 1;
              slice.tv_nsec -= 1000000000L;
            }
          if (have_deadline && vser_deadline_passed (&deadline))
            {
              pthread_mutex_unlock (&p->out_lock);
              err = EAGAIN;
              break;
            }
          if (__atomic_load_n (&s->stop, __ATOMIC_SEQ_CST)
              || __atomic_load_n (&s->stopping, __ATOMIC_SEQ_CST)
              || __atomic_load_n (&p->removed_atomic,
                                   __ATOMIC_SEQ_CST))
            {
              /* Stopping/removed while waiting for a slot: the
                 completion wait below already handles stop for a
                 posted chunk, but a writer that never got a slot
                 must also bail instead of sleeping across quiesce
                 (its slice re-check is the only wakeup). */
              pthread_mutex_unlock (&p->out_lock);
              err = EIO;
              break;
            }
          pthread_cond_timedwait (&p->out_cv, &p->out_lock, &slice);
          continue;
        }
      p->out_state[slot] = VSER_OUT_RESERVED;
      pthread_mutex_unlock (&p->out_lock);

      chunk = len - done;
      if (chunk > VSER_IO_BUF_SIZE)
        chunk = VSER_IO_BUF_SIZE;
      memcpy (p->out_pool + slot * VSER_IO_BUF_SIZE,
              (const uint8_t *) data + done, chunk);
      p->out_len[slot] = chunk;

      /* Deferred post closes the head race: post_head_deferred
         links the descriptor chain and records the head under
         q->lock WITHOUT notifying, so the device cannot see (let
         alone complete) the buffer until the explicit notify
         below, by which point out_heads[slot] is recorded under
         out_lock.  A consumer popping in between therefore always
         finds the head it is looking for (previously the head was
         stored after the notifying post returned, leaving a
         narrow window where an instant completion missed).  The
         state must read POSTED before the notify for the same
         reason. */
      pthread_mutex_lock (&p->out_lock);
      p->out_state[slot] = VSER_OUT_POSTED;
      pthread_mutex_unlock (&p->out_lock);

      {
        struct virtio_buf buf;

        buf.addr = p->out_pool_phys + slot * VSER_IO_BUF_SIZE;
        buf.len = (uint32_t) chunk;
        buf.flags = 0;
        virtio_queue_enable_used_cb_prepare (&p->outq);
        err = virtio_queue_post_head_deferred (&p->outq, &buf, 1,
                                               &p->out_heads[slot]);
        if (!err)
          virtio_queue_notify (&p->outq);
      }
      if (err)
        {
          pthread_mutex_lock (&p->out_lock);
          p->out_state[slot] = VSER_OUT_FREE;
          pthread_cond_broadcast (&p->out_cv);
          pthread_mutex_unlock (&p->out_lock);
          break;
        }

      /* Await this chunk's completion (another caller may post in
         parallel; completions annotate by head). */
      pthread_mutex_lock (&p->out_lock);
      while (p->out_state[slot] == VSER_OUT_POSTED)
        {
          struct timespec slice;

          if (timeout_sec >= 0
              && vser_deadline_passed (&completion_deadline))
            {
              /* Timed out with the chunk posted: the late
                 completion would corrupt the next user of this
                 slot, so poison the pool (gpu discipline) and
                 fail visibly.  timeout_sec==0 (D_NOWAIT) reaches
                 here only via the safety deadline armed at entry
                 (VSER_NOWAIT_WRITE_DEADLINE_SEC): once posted the
                 chunk is committed and completion is the reply,
                 but a wedged device must not hang forever.  The
                 slot-wait above is where NOWAIT fails fast. */
              p->out_poisoned = 1;
              pthread_mutex_unlock (&p->out_lock);
              err = ETIMEDOUT;
              goto out_done;
            }
          clock_gettime (CLOCK_REALTIME, &slice);
          slice.tv_nsec += VSER_WAIT_SLICE_MS * 1000 * 1000;
          if (slice.tv_nsec >= 1000000000L)
            {
              slice.tv_sec += 1;
              slice.tv_nsec -= 1000000000L;
            }
          pthread_cond_timedwait (&p->out_cv, &p->out_lock, &slice);
          if (__atomic_load_n (&s->stop, __ATOMIC_SEQ_CST))
            {
              /* Stopping with a chunk in flight: the device is
                 about to be reset under it, so the slot can never
                 complete.  Poison instead of leaking a live DMA
                 buffer into a dead queue. */
              p->out_poisoned = 1;
              pthread_mutex_unlock (&p->out_lock);
              err = EIO;
              goto out_done;
            }
        }
      /* DONE: free the slot for the next writer. */
      p->out_state[slot] = VSER_OUT_FREE;
      pthread_cond_broadcast (&p->out_cv);
      pthread_mutex_unlock (&p->out_lock);

      __atomic_fetch_add (&p->bytes_out, chunk, __ATOMIC_RELAXED);
      __atomic_fetch_add (&s->bytes_out_total, chunk, __ATOMIC_RELAXED);
      if (!host_open)
        {
          /* QEMU discards these with a normal completion: counted
             here so the loss is never silent (plan §6.3). */
          __atomic_fetch_add (&p->discarded_closed, chunk,
                              __ATOMIC_RELAXED);
          __atomic_fetch_add (&s->discarded_closed_total, chunk,
                              __ATOMIC_RELAXED);
        }
      done += chunk;
    }
out_done:
  *written = done;
  __atomic_fetch_sub (&s->inflight, 1, __ATOMIC_SEQ_CST);
  return err;
}

void
vser_dev_port_flush_rx (struct vser *s, uint32_t port_id)
{
  struct vser_port *p = vser_port_of (s, port_id);

  if (!p)
    return;
  pthread_mutex_lock (&p->rx_lock);
  p->rx_head = p->rx_tail = p->rx_count = 0;
  pthread_mutex_unlock (&p->rx_lock);
}

int
vser_dev_lookup (struct vser *s, const char *name)
{
  int i;

  /* Snapshot names under lock; resolution itself is lock-free over
     the copy (names are bounded, lookups are cold). */
  char names[VSER_MAX_BOUND_PORTS][VSER_NAME_MAX + 1];
  char open_names[VSER_MAX_BOUND_PORTS][VSER_NAME_MAX + 1];
  int present[VSER_MAX_BOUND_PORTS];
  int have[VSER_MAX_BOUND_PORTS];

  pthread_mutex_lock (&s->dev_lock);
  for (i = 0; i < VSER_MAX_BOUND_PORTS; i++)
    {
      present[i] = s->ports[i].present && !s->ports[i].removed;
      have[i] = s->ports[i].have_name;
      memcpy (names[i], s->ports[i].name, VSER_NAME_MAX + 1);
      memcpy (open_names[i], s->ports[i].open_name,
              VSER_NAME_MAX + 1);
    }
  pthread_mutex_unlock (&s->dev_lock);

  if (name && name[0] != '\0')
    {
      /* Path-shaped names (leading '/') select the first present
         port: our rendezvous node is one function, so a node-path
         open name (as a file-open-based client might pass) can
         only mean the default port.  Port names never start with
         '/', so this cannot shadow a real name.  (term -T device
         itself opens the kernel master and never reaches here;
         this covers file-master clients passing a path.) */
      if (name[0] == '/')
        {
          for (i = 0; i < VSER_MAX_BOUND_PORTS; i++)
            if (present[i])
              return i;
          return -1;
        }
      /* Open-name form first (unique per port even when truncated),
         then the verbatim PORT_NAME for non-truncated ports. */
      for (i = 0; i < VSER_MAX_BOUND_PORTS; i++)
        if (present[i] && have[i] && open_names[i][0] != '\0'
            && strcmp (open_names[i], name) == 0)
          return i;
      for (i = 0; i < VSER_MAX_BOUND_PORTS; i++)
        if (present[i] && have[i] && strcmp (names[i], name) == 0)
          return i;
      /* Synthetic virtio-serial<N> */
      {
        static const char pre[] = "virtio-serial";
        const char *p = name;
        long v = 0;
        int digits = 0;

        if (strncmp (p, pre, sizeof pre - 1) == 0)
          {
            p += sizeof pre - 1;
            while (*p >= '0' && *p <= '9')
              {
                v = v * 10 + (*p - '0');
                p++;
                digits++;
              }
            if (digits > 0 && *p == '\0' && v < VSER_MAX_BOUND_PORTS
                && present[v])
              return (int) v;
          }
      }
      /* Bare decimal id */
      {
        const char *p = name;
        long v = 0;
        int digits = 0;

        while (*p >= '0' && *p <= '9')
          {
            v = v * 10 + (*p - '0');
            p++;
            digits++;
          }
        if (digits > 0 && *p == '\0' && v < VSER_MAX_BOUND_PORTS
            && present[v])
          return (int) v;
      }
      return -1;
    }
  /* Empty name: port 0 when present (blk/net "" convention). */
  return present[0] ? 0 : -1;
}

error_t
vser_dev_port_info (struct vser *s, uint32_t port_id,
                    struct vser_port_info *info)
{
  struct vser_port *p = vser_port_of (s, port_id);

  if (!p)
    return ENODEV;
  pthread_mutex_lock (&s->dev_lock);
  memset (info, 0, sizeof *info);
  info->id = port_id;
  info->present = p->present;
  info->removed = p->removed;
  info->is_console = p->is_console;
  info->host_connected = p->host_connected;
  info->guest_connected = p->guest_connected;
  info->handles = p->handles;
  memcpy (info->name, p->name, VSER_NAME_MAX + 1);
  pthread_mutex_unlock (&s->dev_lock);
  info->bytes_in = __atomic_load_n (&p->bytes_in, __ATOMIC_RELAXED);
  info->bytes_out = __atomic_load_n (&p->bytes_out, __ATOMIC_RELAXED);
  info->discarded_closed = __atomic_load_n (&p->discarded_closed,
                                            __ATOMIC_RELAXED);
  return 0;
}

/* ---- bring-up -------------------------------------------------------- */

error_t
vser_dev_claim_check (struct vser *s)
{
  uint8_t status = virtio_pci_read_status (&s->pci);

  if (status == 0)
    return 0;
  if (!vser_force_takeover)
    {
      fprintf (stderr, "virtio-serial: %04x:%02x:%02x.%x is already in "
               "use (device status 0x%x); only one driver may own a "
               "virtio device\n  (a driver that died leaves the device "
               "in this state; take it over with --force)\n",
               s->pci.dev->domain, s->pci.dev->bus, s->pci.dev->dev,
               s->pci.dev->func, status);
      return EBUSY;
    }
  fprintf (stderr, "virtio-serial: taking over %04x:%02x:%02x.%x "
           "(device status 0x%x)\n",
           s->pci.dev->domain, s->pci.dev->bus, s->pci.dev->dev,
           s->pci.dev->func, status);
  return 0;
}

static void
vser_unmap_probe (struct vser *s)
{
  /* Owned-skip rollback (mirrors modern_claim): exact lengths from
     the probe's own records; the owned device was never reset. */
  if (s->pci.modern_device_cfg)
    pci_device_unmap_range (s->pci.dev,
                            (void *) s->pci.modern_device_cfg,
                            s->pci.modern_device_cfg_len);
  if (s->pci.modern_isr)
    pci_device_unmap_range (s->pci.dev,
                            (void *) s->pci.modern_isr,
                            s->pci.modern_isr_len);
  if (s->pci.modern_notify)
    pci_device_unmap_range (s->pci.dev,
                            (void *) s->pci.modern_notify,
                            s->pci.modern_notify_len);
  if (s->pci.modern_common)
    pci_device_unmap_range (s->pci.dev,
                            (void *) s->pci.modern_common,
                            s->pci.modern_common_len);
  s->pci.probed = 0;
  s->pci.dev = NULL;
  s->pci.modern_common = s->pci.modern_notify = NULL;
  s->pci.modern_isr = s->pci.modern_device_cfg = NULL;
}

static error_t
vser_dev_bring_up (struct vser *s, const char *override)
{
  struct virtio_queue *queues[VSER_MAX_QUEUES];
  uint32_t bound, i;
  void *pv;
  error_t err;

  pthread_mutex_init (&s->dev_lock, NULL);
  pthread_mutex_init (&s->ctrl_out_lock, NULL);
  pthread_mutex_init (&s->ctrl_in_lock, NULL);

  s->pci.name = "virtio-serial";
  s->pci.device_id = VSER_DEVICE_ID;
  s->pci.virtio_id = VSER_VIRTIO_ID;
  /* AUTO keeps its normal meaning (legacy-if-offered): this device
     genuinely has a transitional form, unlike gpu/input/sound. */
  s->pci.transport_mode = virtio_transport_mode_resolve (NULL);

  /* Probe + single-owner claim, skipping owned devices (input
     shape): status != 0 means another driver owns the function. */
  {
    char owned_slots[8][32];
    const char *ex[72];
    int nex = 0, attempts = 0;

    memset (ex, 0, sizeof ex);

    for (;;)
      {
        err = virtio_pci_probe_transport_ex (&s->pci, override, ex, nex,
                                             s->pci.transport_mode);
        if (err)
          return err;
        err = vser_dev_claim_check (s);
        if (!err)
          break;
        if (err != EBUSY || vser_force_takeover || override
            || attempts >= 7)
          return err;
        snprintf (owned_slots[attempts], sizeof owned_slots[attempts],
                  "%04x:%02x:%02x.%x",
                  s->pci.dev->domain, s->pci.dev->bus, s->pci.dev->dev,
                  s->pci.dev->func);
        ex[nex++] = owned_slots[attempts];
        attempts++;
        vser_unmap_probe (s);
        fprintf (stderr, "virtio-serial: %s owned, trying next device\n",
                 owned_slots[attempts - 1]);
      }
  }

  virtio_pci_reset (&s->pci);
  virtio_pci_set_driver (&s->pci);

  s->offered = virtio_pci_read_host_features64 (&s->pci);
  s->accepted = 0;
  if (s->pci.transport == VIRTIO_TRANSPORT_KIND_MODERN)
    {
      /* VERSION_1 is mandatory in modern mode, explicitly accepted. */
      if (!(s->offered & VIRTIO_F_VERSION_1))
        {
          fprintf (stderr, "virtio-serial: VIRTIO_F_VERSION_1 not "
                   "offered (host features 0x%llx)\n",
                   (unsigned long long) s->offered);
          return ENODEV;
        }
      s->accepted |= VIRTIO_F_VERSION_1;
    }
  if (s->offered & (1ull << VSER_F_MULTIPORT))
    s->accepted |= (1ull << VSER_F_MULTIPORT);
  if (s->offered & (1ull << VSER_EVENT_IDX_BIT))
    s->accepted |= (1ull << VSER_EVENT_IDX_BIT);
  /* F_SIZE / F_EMERG_WRITE deliberately not accepted (plan S4). */
  virtio_pci_set_guest_features64 (&s->pci, s->accepted);
  s->multiport = (s->accepted & (1ull << VSER_F_MULTIPORT)) != 0;
  s->event_idx = (s->accepted & (1ull << VSER_EVENT_IDX_BIT)) != 0;
  fprintf (stderr, "virtio-serial: offered features 0x%llx, accepted "
           "0x%llx (transport=%s, multiport=%d)\n",
           (unsigned long long) s->offered,
           (unsigned long long) s->accepted,
           s->pci.transport == VIRTIO_TRANSPORT_KIND_MODERN
             ? "modern" : "legacy",
           s->multiport);

  err = virtio_pci_features_ok (&s->pci);
  if (err)
    return err;

  /* Config before queue setup (size-bounded window read). */
  err = vser_dev_read_config (s);
  if (err)
    return err;

  /* Port cap (plan D6): bind the capped prefix.  max_nr_ports is
     the device's port capacity; the advertised queue count is the
     structural bound (2 + 2*ports).  Both bounds are honored and
     the truncation is reported, never silently assumed away. */
  bound = s->max_nr_ports;
  if (bound > VSER_MAX_BOUND_PORTS)
    bound = VSER_MAX_BOUND_PORTS;
  if (s->pci.transport == VIRTIO_TRANSPORT_KIND_MODERN)
    {
      s->advertised_queues = s->pci.modern_num_queues;
      if (s->advertised_queues < 2 + 2 * bound)
        {
          /* Fewer queues than the cap claims: shrink the bind so
             queue setup can never index past the device. */
          bound = s->advertised_queues >= 4
                    ? (s->advertised_queues - 2) / 2 : 1;
          if (bound == 0)
            bound = 1;
        }
    }
  s->bound_ports = (int) bound;
  s->truncated = (s->max_nr_ports > bound)
                 || (s->pci.transport == VIRTIO_TRANSPORT_KIND_MODERN
                     && s->advertised_queues > 2 + 2 * bound);
  if (s->truncated)
    fprintf (stderr, "virtio-serial: truncated bind: device offers "
             "%u ports / %u queues, binding %u ports (cap %d)\n",
             s->max_nr_ports, s->advertised_queues, bound,
             VSER_MAX_BOUND_PORTS);

  /* Queue setup in wire order: port 0 pair, control pair, then
     per-port pairs.  Any failure resets (the init wrapper resets
     again, harmless) so no half-setup queue stays armed. */
  err = virtio_queue_setup (&s->pci, &s->ports[0].inq, vser_in_qidx (0));
  if (err)
    return err;
  err = virtio_queue_setup (&s->pci, &s->ports[0].outq, vser_out_qidx (0));
  if (err)
    {
      virtio_pci_reset (&s->pci);
      return err;
    }
  /* Control pair exists on the wire always (queues 2/3), even when
     MULTIPORT was not negotiated: setting it up is harmless and
     keeps the index math identical in both negotiations. */
  err = virtio_queue_setup (&s->pci, &s->civq, VSER_VQ_CTRL_IN);
  if (err)
    {
      virtio_pci_reset (&s->pci);
      return err;
    }
  err = virtio_queue_setup (&s->pci, &s->covq, VSER_VQ_CTRL_OUT);
  if (err)
    {
      virtio_pci_reset (&s->pci);
      return err;
    }
  for (i = 1; i < bound; i++)
    {
      err = virtio_queue_setup (&s->pci, &s->ports[i].inq,
                                vser_in_qidx (i));
      if (err)
        {
          virtio_pci_reset (&s->pci);
          return err;
        }
      err = virtio_queue_setup (&s->pci, &s->ports[i].outq,
                                vser_out_qidx (i));
      if (err)
        {
          virtio_pci_reset (&s->pci);
          return err;
        }
    }
  virtio_queue_set_event_idx (&s->civq, s->event_idx);
  virtio_queue_set_event_idx (&s->covq, s->event_idx);
  for (i = 0; i < bound; i++)
    {
      virtio_queue_set_event_idx (&s->ports[i].inq, s->event_idx);
      virtio_queue_set_event_idx (&s->ports[i].outq, s->event_idx);
    }
  for (i = 0; i < bound; i++)
    {
      s->ports[i].id = i;
      s->ports[i].bound = 1;
      pthread_mutex_init (&s->ports[i].out_lock, NULL);
      pthread_cond_init (&s->ports[i].out_cv, NULL);
      pthread_mutex_init (&s->ports[i].in_lock, NULL);
      pthread_mutex_init (&s->ports[i].trans_lock, NULL);
      pthread_mutex_init (&s->ports[i].rx_lock, NULL);
      pthread_cond_init (&s->ports[i].rx_cv, NULL);
    }

  /* Buffer pools (never freed; see header lifetime note). */
  err = virtio_dma_alloc (&s->pci,
                          VSER_CTRL_IN_POOL * VSER_CTRL_BUF_SIZE,
                          &pv, &s->ctrl_in_phys);
  if (err)
    return err;
  s->ctrl_in_pool = pv;
  memset (s->ctrl_in_pool, 0, VSER_CTRL_IN_POOL * VSER_CTRL_BUF_SIZE);
  err = virtio_dma_alloc (&s->pci,
                          VSER_CTRL_OUT_POOL * VSER_CTRL_BUF_SIZE,
                          &pv, &s->ctrl_out_phys);
  if (err)
    return err;
  s->ctrl_out_pool = pv;
  memset (s->ctrl_out_pool, 0, VSER_CTRL_OUT_POOL * VSER_CTRL_BUF_SIZE);
  for (i = 0; i < bound; i++)
    {
      struct vser_port *p = &s->ports[i];

      err = virtio_dma_alloc (&s->pci, VSER_IN_POOL * VSER_IO_BUF_SIZE,
                              &pv, &p->in_pool_phys);
      if (err)
        return err;
      p->in_pool = pv;
      memset (p->in_pool, 0, VSER_IN_POOL * VSER_IO_BUF_SIZE);
      err = virtio_dma_alloc (&s->pci, VSER_OUT_POOL * VSER_IO_BUF_SIZE,
                              &pv, &p->out_pool_phys);
      if (err)
        return err;
      p->out_pool = pv;
      /* Out buffers are memcpy-filled before posting; no zeroing
         needed beyond what the writers do. */
      /* FIFO is plain memory the device never DMAs; heap, not a
         contiguous DMA allocation. */
      pv = malloc (VSER_RX_RING_SIZE);
      if (!pv)
        return ENOMEM;
      memset (pv, 0, VSER_RX_RING_SIZE);
      p->rx_ring = pv;
    }

  err = virtio_pci_driver_ok (&s->pci);
  if (err)
    return err;

  /* Handshake may already have raised interrupts. */
  virtio_pci_read_isr (&s->pci);

  /* IRQ install over the tracked queues only (installer rejects
     > VIRTIO_IRQ_MAX_QUEUES; the cap guarantees we fit). */
  {
    size_t nq = 0;

    queues[nq++] = &s->ports[0].inq;
    queues[nq++] = &s->ports[0].outq;
    queues[nq++] = &s->civq;
    queues[nq++] = &s->covq;
    for (i = 1; i < bound; i++)
      {
        queues[nq++] = &s->ports[i].inq;
        queues[nq++] = &s->ports[i].outq;
      }
    return virtio_irq_install (&s->irq, &s->pci, queues, nq);
  }
}

error_t
vser_dev_init (struct vser *s, const char *override)
{
  error_t err = vser_dev_bring_up (s, override);

  if (err)
    /* Failed bring-up must not leave the device configured (input
       rule): reset disarms every queue before the dying task's DMA
       goes away with it. */
    virtio_pci_reset (&s->pci);
  return err;
}

error_t
vser_dev_start (struct vser *s,
                void (*on_rx) (void *, uint32_t, const uint8_t *, size_t),
                void *ctx)
{
  int i;
  error_t err;

  /* Claim the consumer slot atomically (mirror of stop's
     exchange): two concurrent starters cannot both spawn. */
  if (__atomic_exchange_n (&s->consumer_started, 1, __ATOMIC_SEQ_CST))
    return EBUSY;
  s->on_rx = on_rx;
  s->on_rx_ctx = ctx;
  __atomic_store_n (&s->stop, 0, __ATOMIC_SEQ_CST);
  __atomic_store_n (&s->stopping, 0, __ATOMIC_SEQ_CST);
  __atomic_store_n (&s->consumer_error, 0, __ATOMIC_SEQ_CST);

  if (!s->multiport)
    {
      /* Port 0 is implicitly present and guest-connected (QEMU
         sets guest_connected at DRIVER_OK without MULTIPORT). */
      pthread_mutex_lock (&s->dev_lock);
      s->ports[0].present = 1;
      s->ports[0].guest_connected = 1;
      pthread_mutex_unlock (&s->dev_lock);
    }

  /* Fill control-in and per-port in pools before the thread starts
     (readiness gate: the host completes nothing until buffers are
     posted).  Restart-safe: already-posted slots are skipped. */
  pthread_mutex_lock (&s->ctrl_in_lock);
  for (i = 0; i < VSER_CTRL_IN_POOL; i++)
    if (!s->ctrl_in_posted[i])
      {
        err = vser_post_ctrl_in_slot (s, i);
        if (err)
          {
            pthread_mutex_unlock (&s->ctrl_in_lock);
            __atomic_store_n (&s->consumer_started, 0, __ATOMIC_SEQ_CST);
            return err;
          }
        s->ctrl_in_posted[i] = 1;
      }
  pthread_mutex_unlock (&s->ctrl_in_lock);
  for (i = 0; i < s->bound_ports; i++)
    {
      err = vser_dev_port_fill_ins (s, (uint32_t) i);
      if (err)
        {
          __atomic_store_n (&s->consumer_started, 0, __ATOMIC_SEQ_CST);
          return err;
        }
    }

  err = pthread_create (&s->consumer, NULL, vser_consumer_main, s);
  if (err)
    {
      fprintf (stderr, "virtio-serial: consumer create: %s\n",
               strerror (err));
      __atomic_store_n (&s->consumer_started, 0, __ATOMIC_SEQ_CST);
      return err;
    }
  if (vser_verbose)
    fprintf (stderr, "virtio-serial: consumer started\n");

  if (s->multiport)
    {
      /* DEVICE_READY after DRIVER_OK with control buffers posted
         (Linux virtcons_probe order).  id is BAD_ID: the host
         branch ignores it for this event.  Wait for the completion
         (the host consumed the message) before returning: callers
         immediately open ports and expect the PORT_ADD burst to be
         owned by the consumer thread, not racing this thread's
         return.  The wait polls the slot flag the consumer's reap
         clears, so it cannot race the single covq consumer. */
      err = vser_ctrl_send (s, VSER_BAD_ID, VSER_CTRL_DEVICE_READY, 1,
                            NULL, 0, 1);
      if (err)
        {
          fprintf (stderr, "virtio-serial: DEVICE_READY: %s\n",
                   strerror (err));
          return err;
        }
    }
  return 0;
}

void
vser_dev_stop (struct vser *s)
{
  if (!__atomic_exchange_n (&s->consumer_started, 0,
                            __ATOMIC_SEQ_CST))
    return;
  __atomic_store_n (&s->stop, 1, __ATOMIC_SEQ_CST);
  pthread_join (s->consumer, NULL);
}

void
vser_dev_quiesce (struct vser *s)
{
  /* Close the write gate and drain in-flight writers BEFORE
     stopping the consumer: entrants fail at the gate, and each
     in-flight writer ends at its own deadline (NOWAIT safety
     bound or caller timeout), which the drain bound outlasts.
     The seal CAS (inflight 0 -> -1) is attempted inside the drain
     loop: entrants that won the entry CAS against stopping are
     still counted until the seal lands, and after it the entry
     CAS always fails, so a zero count cannot be overtaken.  On
     deadline expiry the gate stays unsealed and the device reset
     in uninstall stills any straggler chain. */
  __atomic_store_n (&s->stopping, 1, __ATOMIC_SEQ_CST);
  {
    struct timespec deadline;

    clock_gettime (CLOCK_REALTIME, &deadline);
    deadline.tv_sec += VSER_DRAIN_TIMEOUT_SEC;
    for (;;)
      {
        int cur = __atomic_load_n (&s->inflight, __ATOMIC_SEQ_CST);
        struct timespec now;

        if (cur < 0)
          break;
        if (cur == 0)
          {
            if (__atomic_compare_exchange_n (&s->inflight, &cur, -1, 0,
                                             __ATOMIC_SEQ_CST,
                                             __ATOMIC_SEQ_CST))
              break;
            continue;
          }
        clock_gettime (CLOCK_REALTIME, &now);
        if (now.tv_sec > deadline.tv_sec
            || (now.tv_sec == deadline.tv_sec
                && now.tv_nsec >= deadline.tv_nsec))
          {
            fprintf (stderr, "virtio-serial: quiesce: %d write(s) still "
                     "in flight after %ds, resetting device under them\n",
                     cur, VSER_DRAIN_TIMEOUT_SEC);
            break;
          }
        usleep (VSER_DRAIN_POLL_MS * 1000);
      }
  }

  /* Stop the consumer BEFORE uninstalling IRQs (load-bearing
     order, mirroring the harness stop): the serve goaway path
     calls only quiesce, and uninstalling/resetting under a running
     consumer would let it drain a dying ring (the scaffold's
     goaway exits the process right after, so a still-running
     consumer would also race exit).  Idempotent via the exchange
     guard in stop when the harness already stopped it. */
  vser_dev_stop (s);
  virtio_irq_uninstall (&s->irq);
}

error_t
vser_dev_wait_handshake (struct vser *s, int timeout_sec)
{
  struct timespec deadline;
  unsigned long seen0;
  int quiet = 0;

  if (!s->multiport)
    return 0;
  vser_deadline (&deadline, timeout_sec);
  seen0 = __atomic_load_n (&s->ctrl_rx, __ATOMIC_RELAXED);
  /* The protocol has no end-of-burst marker: settle when the
     control-in count is stable across several polls (or the
     deadline passes).  Individual PORT_NAME/OPEN replies may
     still land after their PORT_READY; the quiet window covers
     the burst QEMU sends synchronously from one PORT_READY. */
  while (!vser_deadline_passed (&deadline))
    {
      unsigned long now = __atomic_load_n (&s->ctrl_rx,
                                           __ATOMIC_RELAXED);
      struct timespec ts = { 0, 200 * 1000 * 1000 };

      if (now != seen0)
        {
          seen0 = now;
          quiet = 0;
        }
      else if (++quiet >= VSER_QUIET_POLLS)
        return 0;
      nanosleep (&ts, NULL);
      if (__atomic_load_n (&s->stop, __ATOMIC_SEQ_CST))
        return EIO;
    }
  return ETIMEDOUT;
}
