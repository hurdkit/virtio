/* virtio-vsock protocol engine: modern-only bring-up, credit
   flow-controlled stream connections, responder RST, and the
   RX/EVENT reconnect/reset handling.  See virtio-vsock.h for the
   Linux accounting mapping and the consumer model.

   Wire format (Linux virtio_transport.c): TX packets are a 2-buffer
   chain (header, payload); RX buffers are one buffer holding
   header+payload, prefilled to the pool depth.  Completions for TX
   carry the total length (header+payload) in the used entry.

   Threading: the RX/EVENT consumer owns the RX and EVENT pools and
   runs the packet state machine under the device mutex (short
   critical sections; payload copies happen under the device lock
   too because the pool is small -- 16 x 4 KiB worst case per drain
   pass, bounded by the drain budget).  The TX consumer owns TX
   slot recycling and only touches tx_lock.  Senders wait on the
   connection condvar (signalled with the device mutex held) for
   credit; the consumer signals it on every inbound packet.
   Receivers wait on the same condvar for queued chunks. */

#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <time.h>

#include "virtio-vsock.h"
#include "virtio-pci-modern.h"

/* ---- wire helpers -------------------------------------------------- */

/* Little-endian field access on the packed wire header.  The host
   is x86_64 (LE), but explicit helpers keep the layout honest if
   this file is ever built elsewhere and document the offsets. */
static uint64_t
vvsock_get64 (const uint8_t *p)
{
  uint64_t v;
  memcpy (&v, p, 8);
  return v;
}

static uint32_t
vvsock_get32 (const uint8_t *p)
{
  uint32_t v;
  memcpy (&v, p, 4);
  return v;
}

static uint16_t
vvsock_get16 (const uint8_t *p)
{
  uint16_t v;
  memcpy (&v, p, 2);
  return v;
}

static void
vvsock_put64 (uint8_t *p, uint64_t v)
{
  memcpy (p, &v, 8);
}

static void
vvsock_put32 (uint8_t *p, uint32_t v)
{
  memcpy (p, &v, 4);
}

static void
vvsock_put16 (uint8_t *p, uint16_t v)
{
  memcpy (p, &v, 2);
}

/* Header field offsets (struct virtio_vsock_hdr, 44 bytes). */
#define VS_HDR_SRC_CID   0
#define VS_HDR_DST_CID   8
#define VS_HDR_SRC_PORT  16
#define VS_HDR_DST_PORT  20
#define VS_HDR_LEN       24
#define VS_HDR_TYPE      28
#define VS_HDR_OP        30
#define VS_HDR_FLAGS     32
#define VS_HDR_BUF_ALLOC 36
#define VS_HDR_FWD_CNT   40

/* ---- deadlines ------------------------------------------------------ */

/* CLOCK_REALTIME deadlines: the queue core's condvars also use
   realtime (virtio-queue.c wait_used), so one clock serves both. */
static void
vvsock_deadline (int timeout_sec, struct timespec *out)
{
  clock_gettime (CLOCK_REALTIME, out);
  out->tv_sec += timeout_sec;
}

static int
vvsock_deadline_passed (const struct timespec *dl)
{
  struct timespec now;
  clock_gettime (CLOCK_REALTIME, &now);
  if (now.tv_sec != dl->tv_sec)
    return now.tv_sec > dl->tv_sec;
  return now.tv_nsec >= dl->tv_nsec;
}

/* ---- connection table helpers (device lock held) -------------------- */

static struct vvsock_conn *
vvsock_conn_alloc_locked (struct vvsock *d)
{
  int i;
  for (i = 0; i < VVSOCK_MAX_CONNS; i++)
    {
      struct vvsock_conn *c = &d->conns[i];
      if (!c->in_use)
        {
          /* Condvar was initialized at bring-up and survives reuse;
             all other fields reset (closed=0: the double-close
             guard arms only after vvsock_conn_close runs). */
          pthread_cond_t save_cv = c->cv;
          uint32_t gen_save = c->gen;
          memset (c, 0, sizeof *c);
          c->cv = save_cv;
          c->gen = gen_save + 1; /* new incarnation (ABA guard) */
          c->in_use = 1;
          c->buf_alloc = VVSOCK_BUF_ALLOC;
          return c;
        }
    }
  return NULL;
}

static void
vvsock_conn_free_locked (struct vvsock *d, struct vvsock_conn *c)
{
  (void) d;
  while (c->rx_head)
    {
      struct vvsock_rx_chunk *ch = c->rx_head;
      c->rx_head = ch->next;
      free (ch->data);
      free (ch);
    }
  c->rx_tail = NULL;
  c->rx_bytes = 0;
  c->in_use = 0;
  c->state = VVSOCK_ST_FREE;
  c->accept_next = NULL;
  c->gen++; /* invalidate lock-dropping waiters' snapshots */
  /* `closed` intentionally stays 1: it is the double-close guard
     for stale pointers, cleared only by conn_alloc's memset when
     the slot is genuinely reused. */
}

static struct vvsock_conn *
vvsock_conn_lookup_locked (struct vvsock *d, uint64_t src_cid,
                           uint32_t src_port, uint32_t dst_port)
{
  int i;
  for (i = 0; i < VVSOCK_MAX_CONNS; i++)
    {
      struct vvsock_conn *c = &d->conns[i];
      if (!c->in_use || c->closed)
        continue;
      if (c->remote_cid == src_cid && c->remote_port == src_port
          && c->local_port == dst_port)
        return c;
    }
  return NULL;
}

static struct vvsock_listener *
vvsock_listener_lookup_locked (struct vvsock *d, uint32_t port)
{
  int i;
  for (i = 0; i < VVSOCK_MAX_CONNS; i++)
    if (d->listeners[i].in_use && d->listeners[i].port == port)
      return &d->listeners[i];
  return NULL;
}

static void
vvsock_conn_wake_locked (struct vvsock_conn *c)
{
  pthread_cond_broadcast (&c->cv);
}

/* ABA snapshot for lock-dropping waits.  Caller holds d->lock.
   After relocking, vvsock_conn_still_valid() decides whether the
   snapshot still names the same incarnation. */
static uint32_t
vvsock_conn_snapshot (struct vvsock_conn *c)
{
  return c->gen;
}

static int
vvsock_conn_still_valid (struct vvsock_conn *c, uint32_t gen)
{
  return c->in_use && !c->closed && c->gen == gen;
}

/* ---- credit accounting (device lock held; Linux mapping) ----------- */

static uint32_t
vvsock_tx_buf_size_locked (const struct vvsock_conn *c)
{
  return c->peer_buf_alloc < c->buf_alloc ? c->peer_buf_alloc
                                          : c->buf_alloc;
}

static int64_t
vvsock_has_space_locked (const struct vvsock_conn *c)
{
  /* Internal counters are u64 (wire fields stay u32), so the
     Linux 4 GiB wrap never occurs here: tx_cnt64/peer_fwd_cnt64
     grow monotonically for any realistic connection.  The peer's
     u32 fwd_cnt is extended monotonically in space_update, so
     (tx_cnt64 - peer_fwd_cnt64) is exact even across the peer's
     wire wrap.  s64 clamp handles a shrinking peer window. */
  int64_t bytes = (int64_t) vvsock_tx_buf_size_locked (c)
                  - (int64_t) (c->tx_cnt64 - c->peer_fwd_cnt64);
  return bytes < 0 ? 0 : bytes;
}

static uint32_t
vvsock_get_credit_locked (struct vvsock_conn *c, uint32_t credit)
{
  int64_t space;
  uint32_t ret;
  if (credit == 0)
    return 0;
  space = vvsock_has_space_locked (c);
  ret = credit < (uint32_t) space ? credit : (uint32_t) space;
  c->tx_cnt64 += ret;
  return ret;
}

static void
vvsock_put_credit_locked (struct vvsock_conn *c, uint32_t credit)
{
  if (credit)
    c->tx_cnt64 -= credit;
}

static void
vvsock_stamp_credit_locked (struct vvsock_conn *c, uint8_t *hdr)
{
  c->last_fwd_cnt64 = c->fwd_cnt64;
  vvsock_put32 (hdr + VS_HDR_BUF_ALLOC, c->buf_alloc);
  vvsock_put32 (hdr + VS_HDR_FWD_CNT, (uint32_t) c->fwd_cnt64);
}

static void
vvsock_space_update_locked (struct vvsock_conn *c, uint32_t peer_buf_alloc,
                            uint32_t peer_fwd_wire)
{
  /* Extend the peer's u32 wire fwd_cnt into our u64 counter
     monotonically: the low 32 bits must match the wire value, and
     the high bits advance only when the wire value wraps
     (small forward jump across 2^32) or grows.  A backward jump
     larger than the window is a stale/garbage header and is
     dropped (peer_buf_alloc still adopts: window shrink is
     always safe to honor).  This keeps has_space exact across
     the peer's 4 GiB wrap instead of stalling or overrunning. */
  uint32_t cur_low = (uint32_t) c->peer_fwd_cnt64;
  int32_t delta = (int32_t) (peer_fwd_wire - cur_low);
  if (delta >= 0)
    {
      uint64_t adv = c->peer_fwd_cnt64 + (uint64_t) (uint32_t) delta;
      /* Never adopt a fwd past bytes we sent: a peer claiming
         more is corrupt/replayed.  Capping keeps has_space from
         going negative-forever (deadlock) on such input. */
      c->peer_fwd_cnt64 = adv <= c->tx_cnt64 ? adv : c->tx_cnt64;
    }
  else if ((uint32_t) (-(int64_t) delta)
           <= vvsock_tx_buf_size_locked (c) + VVSOCK_TX_PAYLOAD_MAX)
    {
      /* Small backward step (reordered/stale packet): pull back
         by the same amount, never below the bytes we have acked
         via tx_cnt accounting (peer_fwd_cnt64 cannot go below
         tx_cnt64 - window; clamp defensively). */
      uint64_t back = (uint64_t) (-(int64_t) delta);
      uint64_t floor = c->tx_cnt64 > vvsock_tx_buf_size_locked (c)
                           ? c->tx_cnt64 - vvsock_tx_buf_size_locked (c)
                           : 0;
      c->peer_fwd_cnt64 = c->peer_fwd_cnt64 > back
                              ? c->peer_fwd_cnt64 - back
                              : 0;
      if (c->peer_fwd_cnt64 < floor)
        c->peer_fwd_cnt64 = floor;
    }
  /* else: stale header, keep the monotonic value. */
  c->peer_buf_alloc = peer_buf_alloc;
}

/* ---- TX slot pool --------------------------------------------------- */

static int
vvsock_tx_reserve (struct vvsock *d)
{
  int i;
  pthread_mutex_lock (&d->tx_lock);
  for (i = 0; i < VVSOCK_TX_POOL; i++)
    if (!d->tx_used[i])
      {
        d->tx_used[i] = 1;
        pthread_mutex_unlock (&d->tx_lock);
        return i;
      }
  pthread_mutex_unlock (&d->tx_lock);
  return -1;
}

static void
vvsock_tx_release (struct vvsock *d, int slot)
{
  pthread_mutex_lock (&d->tx_lock);
  d->tx_used[slot] = 0;
  pthread_cond_broadcast (&d->tx_cv);
  pthread_mutex_unlock (&d->tx_lock);
}

static int
vvsock_tx_slot_of_head (struct vvsock *d, uint32_t head)
{
  int i;
  pthread_mutex_lock (&d->tx_lock);
  for (i = 0; i < VVSOCK_TX_POOL; i++)
    if (d->tx_used[i] == 2 && d->tx_head_arr[i] == head)
      {
        pthread_mutex_unlock (&d->tx_lock);
        return i;
      }
  pthread_mutex_unlock (&d->tx_lock);
  return -1;
}

/* Post one packet on CONN.  Caller (device lock held) has taken
   credit for payload-bearing RW already; control ops take none.
   Deferred post: the descriptor chain is published (avail ring)
   without a kick, the slot is marked POSTED under tx_lock with its
   head recorded, and only then does virtio_queue_notify kick the
   device -- so a completion can never outrun the head record and
   alias onto a freed slot (serial discipline; the immediate-kick
   form raced this and could recycle the wrong slot).  On post
   failure the slot is released here and the caller refunds credit. */
static error_t
vvsock_post_packet_locked (struct vvsock *d, struct vvsock_conn *c,
                           uint16_t op, uint32_t flags,
                           const uint8_t *payload, uint32_t len, int slot)
{
  struct virtio_buf bufs[2];
  uint8_t *base = d->tx_pool + slot * VVSOCK_TX_BUF_SIZE;
  uint16_t head;
  error_t err;

  uint64_t saved_last_fwd = c->last_fwd_cnt64;
  memset (base, 0, VVSOCK_HDR_SIZE);
  vvsock_put64 (base + VS_HDR_SRC_CID, d->guest_cid);
  vvsock_put64 (base + VS_HDR_DST_CID, c->remote_cid);
  vvsock_put32 (base + VS_HDR_SRC_PORT, c->local_port);
  vvsock_put32 (base + VS_HDR_DST_PORT, c->remote_port);
  vvsock_put32 (base + VS_HDR_LEN, len);
  vvsock_put16 (base + VS_HDR_TYPE, VVSOCK_TYPE_STREAM);
  vvsock_put16 (base + VS_HDR_OP, op);
  vvsock_put32 (base + VS_HDR_FLAGS, flags);
  vvsock_stamp_credit_locked (c, base);
  if (len && payload)
    memcpy (base + VVSOCK_HDR_SIZE, payload, len);

  bufs[0].addr = d->tx_pool_phys + slot * VVSOCK_TX_BUF_SIZE;
  bufs[0].len = VVSOCK_HDR_SIZE;
  bufs[0].flags = 0;
  bufs[1].addr = d->tx_pool_phys + slot * VVSOCK_TX_BUF_SIZE + VVSOCK_HDR_SIZE;
  bufs[1].len = len;
  bufs[1].flags = 0;
  if (len == 0)
    err = virtio_queue_post_head_deferred (&d->txq, bufs, 1, &head);
  else
    err = virtio_queue_post_head_deferred (&d->txq, bufs, 2, &head);
  if (err)
    {
      /* Caller refunds credit for RW (send path); control posts
         take none.  Stamp stays rolled back either way (below). */
      /* Roll back the credit stamp: last_fwd_cnt must name the
         last SUCCESSFULLY posted header, or a failed post would
         suppress the next real CREDIT_UPDATE (delta reads 0). */
      c->last_fwd_cnt64 = saved_last_fwd;
      vvsock_tx_release (d, slot);
      return err;
    }
  pthread_mutex_lock (&d->tx_lock);
  d->tx_head_arr[slot] = head;
  d->tx_used[slot] = 2; /* POSTED: visible to the consumer now */
  pthread_mutex_unlock (&d->tx_lock);
  virtio_queue_notify (&d->txq);
  __atomic_fetch_add (&d->pkts_tx, 1, __ATOMIC_RELAXED);
  return 0;
}

/* Send a zero-payload control packet.  Device lock held.  Pool
   exhaustion returns EAGAIN; callers that must not block (RX
   consumer responder paths) drop-count instead of stalling
   consumption. */
static error_t
vvsock_send_control_locked (struct vvsock *d, struct vvsock_conn *c,
                            uint16_t op, uint32_t flags)
{
  int slot = vvsock_tx_reserve (d);
  int tries;
  if (slot >= 0)
    return vvsock_post_packet_locked (d, c, op, flags, NULL, 0, slot);
  /* TX pool dry: control packets (RST/SHUTDOWN/RESPONSE) must not
     be silently dropped -- a lost RST leaves the peer hanging
     until its timeout.  Retry briefly (2 x 5 ms, dropping d->lock
     across the wait so other conns proceed).  Bounded tight: the
     RX consumer calls this under d->lock, and a long stall here
     starves every other connection's delivery.  Beyond 10 ms the
     drop is counted (EAGAIN caller-visible for connect/shutdown;
     responder paths accept the loss -- Linux drops identically
     when its send queue is full). */
  for (tries = 0; tries < 2 && slot < 0; tries++)
    {
      struct timespec slice;
      clock_gettime (CLOCK_REALTIME, &slice);
      slice.tv_nsec += 5 * 1000 * 1000;
      if (slice.tv_nsec >= 1000000000L)
        {
          slice.tv_sec++;
          slice.tv_nsec -= 1000000000L;
        }
      pthread_mutex_lock (&d->tx_lock);
      pthread_mutex_unlock (&d->lock);
      pthread_cond_timedwait (&d->tx_cv, &d->tx_lock, &slice);
      pthread_mutex_unlock (&d->tx_lock);
      pthread_mutex_lock (&d->lock);
      slot = vvsock_tx_reserve (d);
    }
  if (slot < 0)
    return EAGAIN;
  return vvsock_post_packet_locked (d, c, op, flags, NULL, 0, slot);
}

/* CREDIT_UPDATE emission (Linux stream_do_dequeue policy). */
static void
vvsock_maybe_credit_update_locked (struct vvsock *d, struct vvsock_conn *c)
{
  uint64_t delta64 = c->fwd_cnt64 - c->last_fwd_cnt64;
  uint32_t delta = delta64 > 0xffffffffULL ? 0xffffffffU : (uint32_t) delta64;
  uint32_t free_space;
  if (delta == 0)
    return;
  /* Saturating: delta (bytes consumed since last stamp) can
     exceed buf_alloc after a >4GiB connection or a rollback --
     plain subtraction would wrap to a huge "free" value and
     suppress CREDIT_UPDATE indefinitely. */
  free_space = delta < c->buf_alloc ? c->buf_alloc - delta : 0;
  if (free_space < VVSOCK_TX_PAYLOAD_MAX
      || c->rx_bytes < VVSOCK_CREDIT_LOW_WATER)
    {
      error_t err = vvsock_send_control_locked (d, c,
                                                VVSOCK_OP_CREDIT_UPDATE, 0);
      (void) err; /* a dropped update stalls, never corrupts */
    }
}

/* ---- RX pool -------------------------------------------------------- */

static error_t
vvsock_post_rx_slot (struct vvsock *d, int idx)
{
  struct virtio_buf buf;
  buf.addr = d->rx_pool_phys + idx * VVSOCK_RX_BUF_SIZE;
  buf.len = VVSOCK_RX_BUF_SIZE;
  buf.flags = VIRTQ_DESC_F_WRITE;
  return virtio_queue_post_head (&d->rxq, &buf, 1, &d->rx_head_arr[idx]);
}

static int
vvsock_rx_slot_of_head (struct vvsock *d, uint32_t head)
{
  int i;
  for (i = 0; i < VVSOCK_RX_POOL; i++)
    if (d->rx_posted[i] && d->rx_head_arr[i] == head)
      return i;
  return -1;
}

static error_t
vvsock_post_event_slot (struct vvsock *d, int idx)
{
  struct virtio_buf buf;
  buf.addr = d->event_pool_phys + idx * sizeof (uint32_t);
  buf.len = sizeof (uint32_t);
  buf.flags = VIRTQ_DESC_F_WRITE;
  return virtio_queue_post_head (&d->eventq, &buf, 1,
                                 &d->event_head_arr[idx]);
}

static int
vvsock_event_slot_of_head (struct vvsock *d, uint32_t head)
{
  int i;
  for (i = 0; i < VVSOCK_EVENT_POOL; i++)
    if (d->event_posted[i] && d->event_head_arr[i] == head)
      return i;
  return -1;
}

/* ---- RX dispatch (device lock held) --------------------------------- */

static void
vvsock_conn_terminate_locked (struct vvsock *d, struct vvsock_conn *c,
                              int err)
{
  if (c->done)
    return;
  c->done = 1;
  c->connect_err = err;
  c->state = VVSOCK_ST_CLOSING;
  vvsock_conn_wake_locked (c);
  /* Senders parked on TX-slot wait (tx_cv) must recheck `done`
     promptly, not only on the next recycle (an unbounded send on a
     dead conn would otherwise sleep forever). */
  pthread_mutex_lock (&d->tx_lock);
  pthread_cond_broadcast (&d->tx_cv);
  pthread_mutex_unlock (&d->tx_lock);
}

/* Handle one inbound packet.  Payload bytes are copied out of the
   DMA buffer by the caller after this returns (the caller reposts
   the slot only after copying -- see rx_consumer_main). */
static void
vvsock_handle_rx_locked (struct vvsock *d, const uint8_t *raw,
                         uint32_t used_len)
{
  uint64_t src_cid, dst_cid;
  uint32_t src_port, dst_port, len, peer_buf_alloc, peer_fwd;
  uint16_t type, op;
  uint32_t flags;
  struct vvsock_conn *c;

  if (used_len < VVSOCK_HDR_SIZE)
    {
      __atomic_fetch_add (&d->bad_completions, 1, __ATOMIC_RELAXED);
      return;
    }
  src_cid = vvsock_get64 (raw + VS_HDR_SRC_CID);
  dst_cid = vvsock_get64 (raw + VS_HDR_DST_CID);
  src_port = vvsock_get32 (raw + VS_HDR_SRC_PORT);
  dst_port = vvsock_get32 (raw + VS_HDR_DST_PORT);
  len = vvsock_get32 (raw + VS_HDR_LEN);
  type = vvsock_get16 (raw + VS_HDR_TYPE);
  op = vvsock_get16 (raw + VS_HDR_OP);
  flags = vvsock_get32 (raw + VS_HDR_FLAGS);
  peer_buf_alloc = vvsock_get32 (raw + VS_HDR_BUF_ALLOC);
  peer_fwd = vvsock_get32 (raw + VS_HDR_FWD_CNT);

  if (len > used_len - VVSOCK_HDR_SIZE
      || len > VVSOCK_RX_PAYLOAD_MAX)
    {
      __atomic_fetch_add (&d->bad_completions, 1, __ATOMIC_RELAXED);
      return;
    }
  if (dst_cid != d->guest_cid && dst_cid != VVSOCK_CID_ANY)
    return;
  if (src_cid == VVSOCK_CID_LOCAL)
    return;
  /* Our own packets looped back (backend misroute): drop.  Linux
     drops dst==guest_cid sends at the transport; an inbound echo
     of our TX would otherwise inject phantom RW data. */
  if (src_cid == d->guest_cid && dst_cid == d->guest_cid)
    return;

  /* Stream-only engine: SEQPACKET was never negotiated, so a
     seqpacket packet is a peer protocol error (Linux would
     dispatch it to a seqpacket socket; we have none).  RST it
     (responder path) instead of feeding stream semantics. */
  if (type != VVSOCK_TYPE_STREAM)
    goto responder_rst;

  c = vvsock_conn_lookup_locked (d, src_cid, src_port, dst_port);
  if (!c)
    {
      struct vvsock_listener *lst
          = vvsock_listener_lookup_locked (d, dst_port);
      if (lst && op == VVSOCK_OP_REQUEST && type == VVSOCK_TYPE_STREAM)
        {
          struct vvsock_conn *nc = vvsock_conn_alloc_locked (d);
          error_t err;
          if (!nc)
            goto responder_rst;
          nc->state = VVSOCK_ST_CONNECTED;
          nc->remote_cid = src_cid;
          nc->remote_port = src_port;
          nc->local_port = dst_port;
          nc->accepted = 1;
          vvsock_space_update_locked (nc, peer_buf_alloc, peer_fwd);
          err = vvsock_send_control_locked (d, nc, VVSOCK_OP_RESPONSE, 0);
          (void) err; /* RESPONSE loss (TX pool dry): the peer
                         times out and may reconnect; the accepted
                         conn is still queued below for accept().
                         Retrying from the RX consumer would stall
                         consumption -- Linux faces the same bound. */
          nc->accept_next = NULL;
          if (lst->accept_tail)
            lst->accept_tail->accept_next = nc;
          else
            lst->accept_head = nc;
          lst->accept_tail = nc;
          pthread_cond_broadcast (&lst->cv);
          return;
        }
      goto responder_rst;
    }

  vvsock_space_update_locked (c, peer_buf_alloc, peer_fwd);

  if (c->done)
    return; /* straggler for a dying connection; silently dropped
               (answering could resurrect a freed tuple) */

  switch (c->state)
    {
    case VVSOCK_ST_CONNECTING:
      if (op == VVSOCK_OP_RESPONSE)
        {
          c->state = VVSOCK_ST_CONNECTED;
          vvsock_conn_wake_locked (c);
        }
      else if (op == VVSOCK_OP_RST)
        {
          vvsock_conn_terminate_locked (d, c, ECONNRESET);
        }
      else if (op != VVSOCK_OP_INVALID)
        {
          (void) vvsock_send_control_locked (d, c, VVSOCK_OP_RST, 0);
          vvsock_conn_terminate_locked (d, c, EPROTO);
        }
      break;

    case VVSOCK_ST_CONNECTED:
      switch (op)
        {
        case VVSOCK_OP_RW:
          /* rx_bytes is bounded by buf_alloc (256 KiB) via this
             check, so the addition cannot wrap u32. */
          if (c->rx_bytes + len > c->buf_alloc)
            {
              (void) vvsock_send_control_locked (d, c, VVSOCK_OP_RST, 0);
              __atomic_fetch_add (&d->discarded, 1, __ATOMIC_RELAXED);
              vvsock_conn_terminate_locked (d, c, ENOBUFS);
              break;
            }
            {
              struct vvsock_rx_chunk *ch;
              c->rx_bytes += len;
              if (len == 0)
                break;
              ch = malloc (sizeof *ch);
              if (!ch)
                {
                  c->rx_bytes -= len;
                  (void) vvsock_send_control_locked (d, c, VVSOCK_OP_RST, 0);
                  vvsock_conn_terminate_locked (d, c, ENOMEM);
                  break;
                }
              ch->data = malloc (len);
              if (!ch->data)
                {
                  free (ch);
                  c->rx_bytes -= len;
                  vvsock_conn_terminate_locked (d, c, ENOMEM);
                  break;
                }
              memcpy (ch->data, raw + VVSOCK_HDR_SIZE, len);
              ch->len = len;
              ch->next = NULL;
              if (c->rx_tail)
                c->rx_tail->next = ch;
              else
                c->rx_head = ch;
              c->rx_tail = ch;
              vvsock_conn_wake_locked (c);
            }
          break;
        case VVSOCK_OP_CREDIT_REQUEST:
          /* Reply CREDIT_UPDATE; stamp refresh happens in
             post_packet (last_fwd_cnt advances), so the peer's
             space_update adopts fresh fwd_cnt.  No prefatory
             stamp change needed. */
          (void) vvsock_send_control_locked (d, c,
                                             VVSOCK_OP_CREDIT_UPDATE, 0);
          break;
        case VVSOCK_OP_CREDIT_UPDATE:
          vvsock_conn_wake_locked (c);
          break;
        case VVSOCK_OP_SHUTDOWN:
          if (flags & VVSOCK_SHUTDOWN_RCV)
            c->peer_shutdown |= VVSOCK_SHUTDOWN_RCV;
          if (flags & VVSOCK_SHUTDOWN_SEND)
            c->peer_shutdown |= VVSOCK_SHUTDOWN_SEND;
          /* Half-close (one direction) is NOT terminal: Linux sets
             the per-direction flag and wakes readers (EOF) or
             writers (EPIPE) without killing the connection.  Only
             when BOTH directions are peer-shut does Linux reply
             RST (when the queue is drained) and terminate.  The
             old code terminated with ECONNRESET on full shutdown
             and recv() reported an error after draining instead of
             a clean 0 -- the selftest passed only because its
             post-shutdown recv happened to race ahead of the
             default-terminate.  Fixed: SEND-only records the flag;
             recv() synthesizes EOF on queue drain (see recv). */
          if (c->peer_shutdown == VVSOCK_SHUTDOWN_MASK)
            {
              if (c->rx_bytes == 0)
                (void) vvsock_send_control_locked (d, c, VVSOCK_OP_RST, 0);
              vvsock_conn_terminate_locked (d, c, ECONNRESET);
            }
          vvsock_conn_wake_locked (c);
          break;
        case VVSOCK_OP_RST:
          vvsock_conn_terminate_locked (d, c, ECONNRESET);
          break;
        default:
          __atomic_fetch_add (&d->bad_completions, 1, __ATOMIC_RELAXED);
          break;
        }
      break;

    case VVSOCK_ST_CLOSING:
      if (op == VVSOCK_OP_RST)
        vvsock_conn_terminate_locked (d, c, ECONNRESET);
      break;

    default:
      goto responder_rst;
    }
  return;

responder_rst:
  if (op == VVSOCK_OP_RST)
    return;
  {
    struct vvsock_conn shim;
    int slot;
    memset (&shim, 0, sizeof shim);
    shim.remote_cid = src_cid;
    shim.remote_port = src_port;
    shim.local_port = dst_port;
    shim.buf_alloc = VVSOCK_BUF_ALLOC;
    slot = vvsock_tx_reserve (d);
    if (slot >= 0)
      {
        error_t err = vvsock_post_packet_locked (d, &shim, VVSOCK_OP_RST,
                                                 0, NULL, 0, slot);
        if (err == 0)
          __atomic_fetch_add (&d->rst_no_sock, 1, __ATOMIC_RELAXED);
      }
  }
}

/* Current device config generation (modern transport register
   at offset 0x15 in common config).  Direct read: the cached
   mirror only refreshes inside virtio_pci_read_isr, and an ISR
   read also ACKs pending interrupts the caller may own. */
static uint8_t
vvsock_config_generation (struct vvsock *d)
{
  if (d->pci.transport == VIRTIO_TRANSPORT_KIND_MODERN
      && d->pci.modern_common)
    return *(volatile uint8_t *) (d->pci.modern_common
                                  + VIRTIO_PCIRC_CONFIG_GENERATION);
  return d->pci.modern_config_generation;
}

/* TRANSPORT_RESET: fail every connection with ECONNRESET (Linux
   virtio_vsock_reset_sock), refresh the guest CID from config
   (migration can change it).  Listeners survive (Linux keeps
   listeners; only connected sockets reset). */
static void
vvsock_handle_reset_locked (struct vvsock *d)
{
  int i;
  __atomic_fetch_add (&d->resets_seen, 1, __ATOMIC_RELAXED);
  /* Refresh CID (size-bounded config read; ignore failure, keep
     the old CID: a failed read must not wedge reset handling). */
  {
    /* Generation-seqlock read (see vvsock_dev_read_config): ISR
       read refreshes the mirror; retry until stable so a swap
       mid-read cannot mix CID halves. */
    uint32_t lo = 0, hi = 0;
    int tries;
    for (tries = 0; tries < 5; tries++)
      {
        uint8_t gen0 = vvsock_config_generation (d);
        lo = virtio_pci_read_config (&d->pci, 0);
        hi = virtio_pci_read_config (&d->pci, 4);
        if (gen0 == vvsock_config_generation (d))
          break;
      }
    {
      uint64_t cid = ((uint64_t) hi << 32) | lo;
      if (cid > 2 && cid <= 0xffffffffULL)
        d->guest_cid = cid;
    }
  }
  for (i = 0; i < VVSOCK_MAX_CONNS; i++)
    {
      struct vvsock_conn *c = &d->conns[i];
      /* Client and accepted connections alike die on reset
         (Linux virtio_vsock_reset_sock covers every connected
         socket); listeners survive. */
      if (c->in_use)
        vvsock_conn_terminate_locked (d, c, ECONNRESET);
    }
  /* Wake TX-slot waiters: terminate() already woke conn-cv
     credit waiters; slot waiters park on tx_cv and recheck done
     after each wakeup. */
  pthread_mutex_lock (&d->tx_lock);
  pthread_cond_broadcast (&d->tx_cv);
  pthread_mutex_unlock (&d->tx_lock);
  /* Wake acceptors too: listeners stay registered but no accept
     should succeed on pre-reset state. */
  for (i = 0; i < VVSOCK_MAX_CONNS; i++)
    if (d->listeners[i].in_use)
      pthread_cond_broadcast (&d->listeners[i].cv);
}

/* ---- consumers ------------------------------------------------------ */

/* Consumer-death teardown: a dead consumer thread means no packet
   will ever be delivered again.  Fail every connection (waking all
   waiters with ECONNRESET) instead of leaving send/recv/accept
   parked until their deadlines -- an unbounded wait would hang
   forever on a dead engine.  Called from both consumer exit paths
   before returning; the harness/proxy then observe consumer_error
   and exit. */
static void
vvsock_consumer_fail_all (struct vvsock *d)
{
  int i;
  __atomic_store_n (&d->consumer_error, 1, __ATOMIC_SEQ_CST);
  if (!d->lock_init)
    return;
  pthread_mutex_lock (&d->lock);
  for (i = 0; i < VVSOCK_MAX_CONNS; i++)
    if (d->conns[i].in_use && !d->conns[i].closed)
      vvsock_conn_terminate_locked (d, &d->conns[i], ECONNRESET);
  for (i = 0; i < VVSOCK_MAX_CONNS; i++)
    if (d->listeners[i].in_use)
      pthread_cond_broadcast (&d->listeners[i].cv);
  pthread_mutex_unlock (&d->lock);
  pthread_mutex_lock (&d->tx_lock);
  pthread_cond_broadcast (&d->tx_cv);
  pthread_mutex_unlock (&d->tx_lock);
}

/* RX/EVENT consumer: round-robin over rxq and eventq with
   wait_progress_ms slices (serial precedent: one queue's condvar
   does not wake the other queue's wait, so slices bound cross-queue
   latency), drain budgeted per pass, arm-per-wait EVENT_IDX. */
static void *
vvsock_rx_consumer_main (void *arg)
{
  struct vvsock *d = arg;

  while (!__atomic_load_n (&d->stop, __ATOMIC_SEQ_CST))
    {
      int did_work = 0;
      int q;
      for (q = 0; q < 2; q++)
        {
          struct virtio_queue *queue = q == 0 ? &d->rxq : &d->eventq;
          struct virtio_used_elem used;
          error_t err;
          uint16_t token;
          int drained;

          token = virtio_queue_enable_used_cb_prepare (queue);
          if (!virtio_queue_poll_used (queue, token))
            {
              err = virtio_queue_wait_progress_ms (queue, token, 5);
              if (err == ETIMEDOUT)
                continue;
              if (err)
                {
                  fprintf (stderr, "virtio-vsock: queue %u wait failed: %s\n",
                           queue->index, strerror (err));
                  vvsock_consumer_fail_all (d);
                  return NULL;
                }
            }

          for (drained = 0; drained < VVSOCK_DRAIN_BUDGET; drained++)
            {
              int slot;
              err = virtio_queue_try_pop_used (queue, &used);
              if (err == EAGAIN)
                break;
              if (err)
                {
                  __atomic_fetch_add (&d->bad_completions, 1,
                                      __ATOMIC_RELAXED);
                  break;
                }
              did_work = 1;
              __atomic_fetch_add (&d->pkts_rx, 1, __ATOMIC_RELAXED);

              if (q == 0)
                {
                  slot = vvsock_rx_slot_of_head (d, used.id);
                  if (slot < 0)
                    {
                      __atomic_fetch_add (&d->bad_completions, 1,
                                          __ATOMIC_RELAXED);
                      continue;
                    }
                  d->rx_posted[slot] = 0;
                  {
                    uint8_t *raw = d->rx_pool + slot * VVSOCK_RX_BUF_SIZE;
                    pthread_mutex_lock (&d->lock);
                    vvsock_handle_rx_locked (d, raw, used.len);
                    pthread_mutex_unlock (&d->lock);
                  }
                  /* Repost immediately: pool depth is backpressure,
                     and the payload was copied out under the lock
                     before the slot returns to the device. */
                  if (vvsock_post_rx_slot (d, slot) == 0)
                    d->rx_posted[slot] = 1;
                  else if (vvsock_post_rx_slot (d, slot) == 0)
                    {
                      /* One retry: queue-full is transient (device
                         drains avail between kicks). */
                      d->rx_posted[slot] = 1;
                    }
                  else
                    __atomic_fetch_add (&d->bad_completions, 1,
                                        __ATOMIC_RELAXED);
                }
              else
                {
                  slot = vvsock_event_slot_of_head (d, used.id);
                  if (slot < 0)
                    {
                      __atomic_fetch_add (&d->bad_completions, 1,
                                          __ATOMIC_RELAXED);
                      continue;
                    }
                  d->event_posted[slot] = 0;
                  if (used.len == sizeof (uint32_t)
                      && d->event_pool[slot] == 0 /* TRANSPORT_RESET */)
                    {
                      pthread_mutex_lock (&d->lock);
                      vvsock_handle_reset_locked (d);
                      pthread_mutex_unlock (&d->lock);
                    }
                  if (vvsock_post_event_slot (d, slot) == 0)
                    d->event_posted[slot] = 1;
                  else
                    __atomic_fetch_add (&d->bad_completions, 1,
                                        __ATOMIC_RELAXED);
                }
            }
          if (drained == VVSOCK_DRAIN_BUDGET)
            virtio_queue_disable_used_cb (queue);
        }
      if (!did_work)
        {
          /* Idle: one poll-slice sleep via the rx queue wait already
             happened above (5 ms per queue); loop rechecks stop. */
        }
    }
  return NULL;
}

/* TX consumer: recycle slots as completions arrive.  Heads are
   recorded before the deferred post is kicked (see
   vvsock_post_packet_locked), so a completion always resolves to
   its POSTED slot; an unresolved head is genuine corruption and
   is counted bad. */
static void *
vvsock_tx_consumer_main (void *arg)
{
  struct vvsock *d = arg;

  while (!__atomic_load_n (&d->stop, __ATOMIC_SEQ_CST))
    {
      struct virtio_used_elem used;
      error_t err;
      uint16_t token;
      int drained;

      token = virtio_queue_enable_used_cb_prepare (&d->txq);
      if (!virtio_queue_poll_used (&d->txq, token))
        {
          err = virtio_queue_wait_progress_ms (&d->txq, token, 5);
          if (err == ETIMEDOUT)
            continue;
          if (err)
            {
              fprintf (stderr, "virtio-vsock: tx wait failed: %s\n",
                       strerror (err));
              vvsock_consumer_fail_all (d);
              return NULL;
            }
        }

      for (drained = 0; drained < VVSOCK_DRAIN_BUDGET; drained++)
        {
          int slot;
          err = virtio_queue_try_pop_used (&d->txq, &used);
          if (err == EAGAIN)
            break;
          if (err)
            {
              __atomic_fetch_add (&d->bad_completions, 1,
                                  __ATOMIC_RELAXED);
              break;
            }
          slot = vvsock_tx_slot_of_head (d, used.id);
          if (slot < 0)
            {
              __atomic_fetch_add (&d->bad_completions, 1,
                                  __ATOMIC_RELAXED);
              continue;
            }
          vvsock_tx_release (d, slot);
        }
      if (drained == VVSOCK_DRAIN_BUDGET)
        virtio_queue_disable_used_cb (&d->txq);
    }
  return NULL;
}

error_t
vvsock_dev_start_consumers (struct vvsock *d)
{
  error_t err;
  int i;

  if (__atomic_load_n (&d->rx_consumer_started, __ATOMIC_SEQ_CST)
      || __atomic_load_n (&d->tx_consumer_started, __ATOMIC_SEQ_CST))
    return EBUSY;

  __atomic_store_n (&d->stop, 0, __ATOMIC_SEQ_CST);
  __atomic_store_n (&d->consumer_error, 0, __ATOMIC_SEQ_CST);

  /* Initial fills happen before the threads start, so the pools'
     posted[] bookkeeping is single-threaded at handoff (input
     precedent).  Restart-after-stop refills only consumed slots:
     slots the dead consumer left posted are still device-side
     valid, and reposting would double-post. */
  for (i = 0; i < VVSOCK_RX_POOL; i++)
    if (!d->rx_posted[i])
      {
        err = vvsock_post_rx_slot (d, i);
        if (err)
          return err;
        d->rx_posted[i] = 1;
      }
  for (i = 0; i < VVSOCK_EVENT_POOL; i++)
    if (!d->event_posted[i])
      {
        err = vvsock_post_event_slot (d, i);
        if (err)
          return err;
        d->event_posted[i] = 1;
      }

  err = pthread_create (&d->rx_consumer, NULL, vvsock_rx_consumer_main, d);
  if (err)
    return err;
  __atomic_store_n (&d->rx_consumer_started, 1, __ATOMIC_SEQ_CST);

  err = pthread_create (&d->tx_consumer, NULL, vvsock_tx_consumer_main, d);
  if (err)
    {
      /* RX consumer is running with posted pools; stop it before
         returning so no thread outlives the failed start. */
      __atomic_exchange_n (&d->rx_consumer_started, 0, __ATOMIC_SEQ_CST);
      __atomic_store_n (&d->stop, 1, __ATOMIC_SEQ_CST);
      pthread_join (d->rx_consumer, NULL);
      return err;
    }
  __atomic_store_n (&d->tx_consumer_started, 1, __ATOMIC_SEQ_CST);
  if (vvsock_verbose)
    fprintf (stderr, "virtio-vsock: consumers started (rx=%d tx=%d event=%d)\n",
             VVSOCK_RX_POOL, VVSOCK_TX_POOL, VVSOCK_EVENT_POOL);
  return 0;
}

void
vvsock_dev_stop_consumers (struct vvsock *d)
{
  int i;

  /* Fail every live connection first, so blocked send/recv/accept
     waiters wake with an error instead of hanging on a joining
     thread (and so the harness/proxy threads unwind before the
     consumers are joined -- a waiter that holds d->lock briefly
     cannot deadlock the join because joins wait only for the
     consumer loops, which contend on d->lock fairly). */
  /* Set stop FIRST (before terminating conns): senders/recv/
     accept waiters recheck it on every wakeup and must not race
     a post past the join below. */
  __atomic_store_n (&d->stop, 1, __ATOMIC_SEQ_CST);
  if (d->lock_init)
    {
      pthread_mutex_lock (&d->lock);
      for (i = 0; i < VVSOCK_MAX_CONNS; i++)
        if (d->conns[i].in_use)
          {
            /* Terminate ONLY (never free here): proxy/hold copy
               threads may be blocked in send/recv on these conns;
               the harness joins them before stop_device, and
               terminate wakes them with ECONNRESET.  Freeing here
               would UAF those pointers and discard RX they could
               still drain.  Slots recycle via the TX-pool clear
               below + next bring-up's memset. */
            vvsock_conn_terminate_locked (d, &d->conns[i], ECONNRESET);
          }
      for (i = 0; i < VVSOCK_MAX_CONNS; i++)
        if (d->listeners[i].in_use)
          pthread_cond_broadcast (&d->listeners[i].cv);
      pthread_mutex_unlock (&d->lock);
      /* Wake TX-slot waiters (vvsock_send's reserve loop): they
         recheck done/stop and exit EPIPE instead of parking on a
         consumer about to be joined. */
      pthread_mutex_lock (&d->tx_lock);
      pthread_cond_broadcast (&d->tx_cv);
      pthread_mutex_unlock (&d->tx_lock);
    }

  /* stop=1 was stored before the terminate loop above: waiters
     waking on terminate observe it, and no new send/recv can slip
     a post past teardown.  Exchange-guarded joins (input
     precedent). */
  if (__atomic_exchange_n (&d->rx_consumer_started, 0, __ATOMIC_SEQ_CST))
    pthread_join (d->rx_consumer, NULL);
  if (__atomic_exchange_n (&d->tx_consumer_started, 0, __ATOMIC_SEQ_CST))
    pthread_join (d->tx_consumer, NULL);
  /* Leak-free restart: clear any POSTED TX slots (completions for
     them will be counted bad if they ever arrive; the device was
     reset by the caller's teardown or will be on next bring-up). */
  if (d->lock_init)
    {
      int s2;
      pthread_mutex_lock (&d->tx_lock);
      for (s2 = 0; s2 < VVSOCK_TX_POOL; s2++)
        d->tx_used[s2] = 0;
      pthread_mutex_unlock (&d->tx_lock);
    }
}

void
vvsock_dev_quiesce (struct vvsock *d)
{
  virtio_irq_uninstall (&d->irq);
}

/* ---- connection API ------------------------------------------------- */

error_t
vvsock_connect (struct vvsock *d, uint64_t dst_cid, uint32_t dst_port,
                int timeout_sec, struct vvsock_conn **out_conn)
{
  struct vvsock_conn *c;
  struct timespec dl;
  error_t err;

  if (!d->lock_init)
    return ENODEV;
  if (timeout_sec <= 0)
    timeout_sec = VVSOCK_CONNECT_TIMEOUT_SEC;
  /* CID 1 is loopback (no virtio loopback transport exists);
     CID 0 is ANY.  Both are caller bugs, not wire failures. */
  if (dst_cid == VVSOCK_CID_LOCAL || dst_cid == VVSOCK_CID_ANY)
    return EINVAL;
  if (dst_port == 0)
    return EINVAL;

  pthread_mutex_lock (&d->lock);
  c = vvsock_conn_alloc_locked (d);
  if (!c)
    {
      pthread_mutex_unlock (&d->lock);
      return ENOBUFS;
    }
  c->remote_cid = dst_cid;
  c->remote_port = dst_port;
  /* Ephemeral allocation skips ports still in use (wrap safety:
     after ~4B connects the counter wraps; a live conn's port must
     never be reissued for the same tuple). */
  {
    uint32_t cand;
    int tries;
    for (tries = 0; tries < VVSOCK_MAX_CONNS; tries++)
      {
        int i2, clash = 0;
        cand = VVSOCK_EPHEMERAL_BASE + (d->next_ephemeral++);
        for (i2 = 0; i2 < VVSOCK_MAX_CONNS; i2++)
          if (d->conns[i2].in_use && d->conns[i2].local_port == cand
              && !d->conns[i2].closed)
            {
              clash = 1;
              break;
            }
        if (!clash)
          for (i2 = 0; i2 < VVSOCK_MAX_CONNS; i2++)
            if (d->listeners[i2].in_use
                && d->listeners[i2].port == cand)
              {
                clash = 1;
                break;
              }
        if (!clash)
          break;
      }
    c->local_port = cand;
  }
  c->state = VVSOCK_ST_CONNECTING;
  vvsock_deadline (timeout_sec, &dl);
  /* REQUEST carries our credit window (buf_alloc/fwd_cnt stamped
     by post): the peer's RESPONSE will carry its own.  A dry TX
     pool (EAGAIN) retries within the connect deadline instead of
     failing a connect the peer would have accepted. */
  for (;;)
    {
      err = vvsock_send_control_locked (d, c, VVSOCK_OP_REQUEST, 0);
      if (err != EAGAIN)
        break;
      if (vvsock_deadline_passed (&dl))
        break;
      pthread_mutex_lock (&d->tx_lock);
      pthread_mutex_unlock (&d->lock);
      pthread_cond_timedwait (&d->tx_cv, &d->tx_lock, &dl);
      pthread_mutex_unlock (&d->tx_lock);
      pthread_mutex_lock (&d->lock);
      if (__atomic_load_n (&d->stop, __ATOMIC_SEQ_CST))
        {
          err = ECONNRESET;
          break;
        }
    }
  if (err)
    {
      vvsock_conn_free_locked (d, c);
      pthread_mutex_unlock (&d->lock);
      return err;
    }
  while (c->state == VVSOCK_ST_CONNECTING && !c->done)
    {
      if (vvsock_deadline_passed (&dl))
        {
          __atomic_fetch_add (&d->connect_timeouts, 1, __ATOMIC_RELAXED);
          (void) vvsock_send_control_locked (d, c, VVSOCK_OP_RST, 0);
          vvsock_conn_terminate_locked (d, c, ETIMEDOUT);
          break;
        }
      pthread_cond_timedwait (&c->cv, &d->lock, &dl);
      if (__atomic_load_n (&d->stop, __ATOMIC_SEQ_CST))
        {
          vvsock_conn_terminate_locked (d, c, ECONNRESET);
          break;
        }
    }
  err = 0;
  if (c->done)
    err = c->connect_err ? c->connect_err : ECONNRESET;
  if (err)
    {
      vvsock_conn_free_locked (d, c);
      pthread_mutex_unlock (&d->lock);
      return err;
    }
  *out_conn = c;
  pthread_mutex_unlock (&d->lock);
  return 0;
}

error_t
vvsock_listen (struct vvsock *d, uint32_t port,
               struct vvsock_listener **out_listener)
{
  struct vvsock_listener *lst;
  int i;

  if (!d->lock_init)
    return ENODEV;
  pthread_mutex_lock (&d->lock);
  lst = vvsock_listener_lookup_locked (d, port);
  if (lst)
    {
      *out_listener = lst;
      pthread_mutex_unlock (&d->lock);
      return 0;
    }
  for (i = 0; i < VVSOCK_MAX_CONNS; i++)
    if (!d->listeners[i].in_use)
      {
        lst = &d->listeners[i];
        {
          /* Preserve the bring-up-initialized condvar (same rule
             as conn_alloc: memset would zero it and every later
             wait on it is UB). */
          pthread_cond_t save_cv = lst->cv;
          memset (lst, 0, sizeof *lst);
          lst->cv = save_cv;
        }
        lst->in_use = 1;
        lst->port = port;
        *out_listener = lst;
        pthread_mutex_unlock (&d->lock);
        return 0;
      }
  pthread_mutex_unlock (&d->lock);
  return ENOBUFS;
}

error_t
vvsock_accept (struct vvsock *d, struct vvsock_listener *lst,
               int timeout_sec, struct vvsock_conn **out_conn)
{
  struct timespec dl;
  const struct timespec *dlp = NULL;

  if (timeout_sec == 0)
    timeout_sec = VVSOCK_CONNECT_TIMEOUT_SEC;
  if (timeout_sec > 0)
    {
      vvsock_deadline (timeout_sec, &dl);
      dlp = &dl;
    }

  pthread_mutex_lock (&d->lock);
  for (;;)
    {
      /* Drop connections terminated while queued (TRANSPORT_RESET
         fails accepted conns in place; handing one out would give
         the caller a dead conn that looks established). */
      while (lst->accept_head
             && (lst->accept_head->done || lst->accept_head->closed))
        {
          struct vvsock_conn *dead = lst->accept_head;
          lst->accept_head = dead->accept_next;
          if (!lst->accept_head)
            lst->accept_tail = NULL;
          dead->accept_next = NULL;
          dead->closed = 1;
          vvsock_conn_free_locked (d, dead);
        }
      /* Mid-queue dead entries (reset while a valid conn ahead of
         them waits) are purged too, so slots recycle promptly
         instead of at head-arrival time. */
      {
        struct vvsock_conn **pp = &lst->accept_head;
        while (*pp)
          {
            if ((*pp)->done || (*pp)->closed)
              {
                struct vvsock_conn *dead = *pp;
                *pp = dead->accept_next;
                if (lst->accept_tail == dead)
                  {
                    lst->accept_tail = NULL;
                    struct vvsock_conn *q;
                    for (q = lst->accept_head; q; q = q->accept_next)
                      lst->accept_tail = q;
                  }
                dead->accept_next = NULL;
                dead->closed = 1;
                vvsock_conn_free_locked (d, dead);
                continue;
              }
            pp = &(*pp)->accept_next;
          }
      }
      /* Purge above guarantees head is live (or absent): accept
         never starves behind a dead entry. */
      if (lst->accept_head)
        {
          struct vvsock_conn *c = lst->accept_head;
          lst->accept_head = c->accept_next;
          if (!lst->accept_head)
            lst->accept_tail = NULL;
          c->accept_next = NULL;
          /* Revalidate: a queued conn closed concurrently (close
             unlinks, but a racing dequeuer may hold the pointer):
             done/closed entries are freed, never handed out. */
          if (c->done || c->closed || !vvsock_conn_still_valid (c, c->gen))
            {
              c->closed = 1;
              vvsock_conn_free_locked (d, c);
              continue;
            }
          *out_conn = c;
          pthread_mutex_unlock (&d->lock);
          return 0;
        }
      if (__atomic_load_n (&d->stop, __ATOMIC_SEQ_CST))
        {
          pthread_mutex_unlock (&d->lock);
          return ECONNABORTED;
        }
      if (dlp && vvsock_deadline_passed (dlp))
        {
          pthread_mutex_unlock (&d->lock);
          return ETIMEDOUT;
        }
      if (dlp)
        pthread_cond_timedwait (&lst->cv, &d->lock, dlp);
      else
        pthread_cond_wait (&lst->cv, &d->lock);
    }
}

error_t
vvsock_send (struct vvsock *d, struct vvsock_conn *c,
             const uint8_t *buf, size_t len, int timeout_sec,
             size_t *sent_out)
{
  struct timespec dl;
  const struct timespec *dlp = NULL;
  size_t sent = 0;
  error_t err = 0;
  uint32_t snap_gen;

  if (!d->lock_init || !c)
    return ENODEV;
  if (sent_out)
    *sent_out = 0;
  if (timeout_sec > 0)
    {
      vvsock_deadline (timeout_sec, &dl);
      dlp = &dl;
    }
  else if (timeout_sec == 0)
    {
      vvsock_deadline (VVSOCK_CONNECT_TIMEOUT_SEC, &dl);
      dlp = &dl;
    }

  pthread_mutex_lock (&d->lock);
  snap_gen = vvsock_conn_snapshot (c);
  while (sent < len)
    {
      uint32_t want, grant;
      int slot;
      error_t perr;

      /* ABA revalidation at loop top (after any lock drop below):
         closed/freed/reallocated slots fail EPIPE. */
      if (!vvsock_conn_still_valid (c, snap_gen)
          || c->done || c->state != VVSOCK_ST_CONNECTED
          || (c->peer_shutdown & VVSOCK_SHUTDOWN_RCV))
        {
          err = EPIPE;
          break;
        }
      /* Reserve a TX slot BEFORE taking credit (grant==posted
         atomic under d->lock; see round-1 note). */
      slot = -1;
      for (;;)
        {
          slot = vvsock_tx_reserve (d);
          if (slot >= 0)
            break;
          if (dlp && vvsock_deadline_passed (dlp))
            {
              err = ETIMEDOUT;
              break;
            }
          /* Drop d->lock across the slot wait (holding it stalls
             every other connection); revalidate on relock. */
          pthread_mutex_lock (&d->tx_lock);
          pthread_mutex_unlock (&d->lock);
          if (dlp)
            pthread_cond_timedwait (&d->tx_cv, &d->tx_lock, dlp);
          else
            pthread_cond_wait (&d->tx_cv, &d->tx_lock);
          pthread_mutex_unlock (&d->tx_lock);
          pthread_mutex_lock (&d->lock);
          if (!vvsock_conn_still_valid (c, snap_gen) || c->done
              || __atomic_load_n (&d->stop, __ATOMIC_SEQ_CST))
            {
              err = EPIPE;
              break;
            }
        }
      if (err)
        break;
      want = (uint32_t) ((len - sent) < VVSOCK_TX_PAYLOAD_MAX
                             ? (len - sent)
                             : VVSOCK_TX_PAYLOAD_MAX);
      grant = vvsock_get_credit_locked (c, want);
      if (grant == 0)
        {
          vvsock_tx_release (d, slot);
          __atomic_fetch_add (&d->credit_stalls, 1, __ATOMIC_RELAXED);
          if (dlp && vvsock_deadline_passed (dlp))
            {
              err = ETIMEDOUT;
              break;
            }
          if (dlp)
            pthread_cond_timedwait (&c->cv, &d->lock, dlp);
          else
            pthread_cond_wait (&c->cv, &d->lock);
          /* cond wait kept d->lock discipline (no ABA window: the
             wait reacquires before returning, gen rechecked at
             loop top). */
          continue;
        }
      perr = vvsock_post_packet_locked (d, c, VVSOCK_OP_RW, 0,
                                        buf + sent, grant, slot);
      if (perr)
        {
          vvsock_put_credit_locked (c, grant);
          err = perr;
          break;
        }
      sent += grant;
    }
  pthread_mutex_unlock (&d->lock);
  if (sent_out)
    *sent_out = sent;
  if (err && sent && err != ETIMEDOUT)
    return 0; /* partial success (stream semantics); timeout
                 reports ETIMEDOUT with the count */
  return err;
}

error_t
vvsock_recv (struct vvsock *d, struct vvsock_conn *c,
             uint8_t *buf, size_t len, int timeout_sec,
             size_t *recv_out)
{
  struct timespec dl;
  const struct timespec *dlp = NULL;
  error_t err = 0;
  size_t got = 0;
  uint32_t snap;

  if (!d->lock_init || !c)
    return ENODEV;
  if (recv_out)
    *recv_out = 0;
  if (len == 0)
    return 0;
  if (timeout_sec > 0)
    {
      vvsock_deadline (timeout_sec, &dl);
      dlp = &dl;
    }
  else if (timeout_sec == 0)
    {
      vvsock_deadline (VVSOCK_CONNECT_TIMEOUT_SEC, &dl);
      dlp = &dl;
    }

  pthread_mutex_lock (&d->lock);
  if (c->closed || !c->in_use)
    {
      pthread_mutex_unlock (&d->lock);
      return EPIPE;
    }
  /* ABA guard: cond waits release d->lock; an owner close during
     the wait frees+possibly reallocates this slot.  Revalidate
     the generation at loop top after every wakeup. */
  snap = vvsock_conn_snapshot (c);
  while (got == 0)
    {
      if (!vvsock_conn_still_valid (c, snap))
        {
          err = EPIPE;
          break;
        }
      if (c->rx_head)
        {
          struct vvsock_rx_chunk *ch = c->rx_head;
          uint32_t take = ch->len < (len - got) ? ch->len : (uint32_t) (len - got);
          memcpy (buf + got, ch->data, take);
          got += take;
          if (take == ch->len)
            {
              c->rx_head = ch->next;
              if (!c->rx_head)
                c->rx_tail = NULL;
              free (ch->data);
              free (ch);
              /* dec_rx_pkt: fwd_cnt advances only on consumption. */
              c->rx_bytes -= take;
              c->fwd_cnt64 += take;
            }
          else
            {
              memmove (ch->data, ch->data + take, ch->len - take);
              ch->len -= take;
              c->rx_bytes -= take;
              c->fwd_cnt64 += take;
            }
          break;
        }
      /* Half-close EOF: peer sent SHUTDOWN(SEND) and the queue is
         drained -> clean EOF (0 bytes), even though the connection
         is still live for sending.  Checked before done so a
         peer that fully shut down (done + both flags) also lands
         here after draining. */
      if (!c->rx_head && (c->peer_shutdown & VVSOCK_SHUTDOWN_SEND))
        {
          pthread_mutex_unlock (&d->lock);
          if (recv_out)
            *recv_out = 0;
          return 0;
        }
      if (c->done)
        {
          err = c->connect_err ? c->connect_err : ECONNRESET;
          break;
        }
      if (__atomic_load_n (&d->stop, __ATOMIC_SEQ_CST))
        {
          err = ECONNRESET;
          break;
        }
      if (dlp)
        {
          pthread_cond_timedwait (&c->cv, &d->lock, dlp);
          if (!c->rx_head && !c->done && vvsock_deadline_passed (dlp))
            {
              err = ETIMEDOUT;
              break;
            }
        }
      else
        pthread_cond_wait (&c->cv, &d->lock);
    }
  if (!err)
    vvsock_maybe_credit_update_locked (d, c);
  pthread_mutex_unlock (&d->lock);
  if (recv_out)
    *recv_out = got;
  return err;
}

error_t
vvsock_shutdown_send (struct vvsock *d, struct vvsock_conn *c)
{
  error_t err;
  if (!d->lock_init || !c)
    return ENODEV;
  pthread_mutex_lock (&d->lock);
  if (!vvsock_conn_still_valid (c, c->gen))
    {
      pthread_mutex_unlock (&d->lock);
      return EPIPE;
    }
  /* Idempotent: already shut that direction, or the conn is done
     (peer full-shutdown terminated it -- nothing left to send). */
  if ((c->local_shutdown & VVSOCK_SHUTDOWN_SEND) || c->done)
    {
      pthread_mutex_unlock (&d->lock);
      return 0;
    }
  err = vvsock_send_control_locked (d, c, VVSOCK_OP_SHUTDOWN,
                                    VVSOCK_SHUTDOWN_SEND);
  if (err == 0)
    c->local_shutdown |= VVSOCK_SHUTDOWN_SEND;
  pthread_mutex_unlock (&d->lock);
  return err;
}

error_t
vvsock_shutdown_both (struct vvsock *d, struct vvsock_conn *c)
{
  error_t err;
  if (!d->lock_init || !c)
    return ENODEV;
  pthread_mutex_lock (&d->lock);
  if (!vvsock_conn_still_valid (c, c->gen))
    {
      pthread_mutex_unlock (&d->lock);
      return EPIPE;
    }
  if (c->done || (c->local_shutdown & VVSOCK_SHUTDOWN_MASK)
      == VVSOCK_SHUTDOWN_MASK)
    {
      pthread_mutex_unlock (&d->lock);
      return 0; /* already fully shut: idempotent no-op */
    }
  err = vvsock_send_control_locked (d, c, VVSOCK_OP_SHUTDOWN,
                                    VVSOCK_SHUTDOWN_MASK);
  if (err == 0)
    c->local_shutdown |= VVSOCK_SHUTDOWN_MASK;
  pthread_mutex_unlock (&d->lock);
  return err;
}

void
vvsock_conn_close (struct vvsock *d, struct vvsock_conn *c, int linger_sec)
{
  struct timespec dl;
  int timed;

  if (linger_sec <= 0)
    linger_sec = VVSOCK_CLOSE_TIMEOUT_SEC;
  timed = linger_sec > 0;
  if (timed)
    vvsock_deadline (linger_sec, &dl);

  pthread_mutex_lock (&d->lock);
  /* Double-close is a no-op: the first close freed the slot, and a
     second caller's pointer may already name a REUSED slot (the
     proxy stop path raced serve_pair's close in validation).
     `closed` is cleared only by conn_alloc, so a recycled slot's
     fresh occupant is never mistaken for the old one -- but the
     stale pointer still aliases it.  Callers must not close twice;
     the guard turns the common race (stop vs. serve_pair) into a
     harmless no-op instead of freeing a live connection. */
  if (!c->in_use || c->closed)
    {
      pthread_mutex_unlock (&d->lock);
      return;
    }
  c->closed = 1;

  /* Unlink from any listener accept queue (a pending accepted conn
     closed before accept() dequeued it must not hand out a freed
     slot). */
  {
    int i;
    for (i = 0; i < VVSOCK_MAX_CONNS; i++)
      {
        struct vvsock_listener *lst = &d->listeners[i];
        struct vvsock_conn **pp;
        if (!lst->in_use)
          continue;
        pp = &lst->accept_head;
        while (*pp)
          {
            if (*pp == c)
              {
                *pp = c->accept_next;
                if (lst->accept_tail == c)
                  {
                    /* Rebuild tail from the (possibly empty) list:
                       head==NULL must leave tail==NULL, never a
                       stale pointer to the freed conn. */
                    lst->accept_tail = NULL;
                    {
                      struct vvsock_conn *q;
                      for (q = lst->accept_head; q; q = q->accept_next)
                        lst->accept_tail = q;
                    }
                  }
                break;
              }
            pp = &(*pp)->accept_next;
          }
      }
  }

  if (c->peer_shutdown == VVSOCK_SHUTDOWN_MASK)
    {
      (void) vvsock_send_control_locked (d, c, VVSOCK_OP_RST, 0);
    }
  else if (!(c->local_shutdown & VVSOCK_SHUTDOWN_MASK)
           && c->state == VVSOCK_ST_CONNECTED)
    {
      error_t err = vvsock_send_control_locked (d, c, VVSOCK_OP_SHUTDOWN,
                                                VVSOCK_SHUTDOWN_MASK);
      if (err == 0)
        c->local_shutdown |= VVSOCK_SHUTDOWN_MASK;
      c->state = VVSOCK_ST_CLOSING;
      /* Linger polls on c->cv: cond_wait releases d->lock while
         sleeping, so the RX consumer can still deliver the peer
         SHUTDOWN that ends this loop.  No self-deadlock. */
      while (!c->done && c->peer_shutdown != VVSOCK_SHUTDOWN_MASK)
        {
          if (timed && vvsock_deadline_passed (&dl))
            {
              (void) vvsock_send_control_locked (d, c, VVSOCK_OP_RST, 0);
              break;
            }
          if (timed)
            pthread_cond_timedwait (&c->cv, &d->lock, &dl);
          else
            pthread_cond_wait (&c->cv, &d->lock);
        }
      if (c->peer_shutdown == VVSOCK_SHUTDOWN_MASK && !c->done)
        (void) vvsock_send_control_locked (d, c, VVSOCK_OP_RST, 0);
    }
  else if (c->state == VVSOCK_ST_CONNECTING)
    {
      /* Close of a half-open connect (owner gave up): RST so the
         peer's RESPONSE (if any) resolves as refused, not a live
         accepted conn nobody owns. */
      (void) vvsock_send_control_locked (d, c, VVSOCK_OP_RST, 0);
    }
  vvsock_conn_terminate_locked (d, c, ECONNRESET);
  vvsock_conn_free_locked (d, c);
  pthread_mutex_unlock (&d->lock);
}

int
vvsock_conn_readable (struct vvsock *d, struct vvsock_conn *c)
{
  int r;
  if (!d->lock_init || !c)
    return 1; /* unreadable device: report readable so pollers wake */
  pthread_mutex_lock (&d->lock);
  r = c->rx_head != NULL || c->done || c->closed;
  pthread_mutex_unlock (&d->lock);
  return r;
}

int
vvsock_conn_writable (struct vvsock *d, struct vvsock_conn *c)
{
  int r;
  if (!d->lock_init || !c)
    return 0;
  pthread_mutex_lock (&d->lock);
  r = !c->done && c->state == VVSOCK_ST_CONNECTED
      && vvsock_has_space_locked (c) > 0;
  pthread_mutex_unlock (&d->lock);
  return r;
}

int
vvsock_conn_done (struct vvsock *d, struct vvsock_conn *c)
{
  int r;
  if (!d->lock_init || !c)
    return 1;
  pthread_mutex_lock (&d->lock);
  r = c->done;
  pthread_mutex_unlock (&d->lock);
  return r;
}

/* ---- bring-up ------------------------------------------------------- */

static error_t
vvsock_dev_bring_up (struct vvsock *d, const char *override,
                     const char *const *exclude, int nexclude)
{
  struct virtio_queue *queues[3];
  uint64_t offered, accepted;
  void *pv;
  error_t err;
  int i;

  d->pci.name = "virtio-vsock";
  d->pci.device_id = VVSOCK_DEVICE_ID;
  d->pci.virtio_id = VVSOCK_VIRTIO_ID;
  /* vsock is modern-only (vhost-backed, forces virtio 1), so AUTO
     must not legacy-probe first.  Resolve AUTO to MODERN here; an
     explicit --transport=legacy still goes through the legacy
     probe and fails ENODEV at the modern-only check below. */
  d->pci.transport_mode = virtio_transport_mode_resolve (NULL);
  if (d->pci.transport_mode == VIRTIO_TRANSPORT_AUTO)
    d->pci.transport_mode = VIRTIO_TRANSPORT_MODERN;

  /* Initialize the connection table lock/condvars before any probe
     (claim-skip retries reuse the same struct). */
  if (!d->lock_init)
    {
      pthread_mutex_init (&d->lock, NULL);
      pthread_mutex_init (&d->tx_lock, NULL);
      pthread_cond_init (&d->tx_cv, NULL);
      for (i = 0; i < VVSOCK_MAX_CONNS; i++)
        {
          pthread_cond_init (&d->conns[i].cv, NULL);
          pthread_cond_init (&d->listeners[i].cv, NULL);
        }
      d->lock_init = 1;
      d->next_ephemeral = 0;
    }

  {
    char owned_slots[8][32];
    const char *ex[72];
    int nex = 0, attempts = 0, k;

    for (k = 0; k < nexclude && nex < 64; k++)
      ex[nex++] = exclude[k];

    for (;;)
      {
        err = virtio_pci_probe_transport_ex (&d->pci, override, ex, nex,
                                             d->pci.transport_mode);
        if (err)
          return err;
        if (d->pci.transport != VIRTIO_TRANSPORT_KIND_MODERN)
          {
            fprintf (stderr, "virtio-vsock: device bound to legacy "
                     "transport; virtio-vsock requires modern virtio-pci\n");
            return ENODEV;
          }

        err = vvsock_dev_claim_check (d);
        if (!err)
          break;
        if (err != EBUSY || vvsock_force_takeover || override
            || attempts >= 7)
          return err;

        snprintf (owned_slots[attempts], sizeof owned_slots[attempts],
                  "%04x:%02x:%02x.%x",
                  d->pci.dev->domain, d->pci.dev->bus, d->pci.dev->dev,
                  d->pci.dev->func);
        ex[nex++] = owned_slots[attempts];
        attempts++;
        if (d->pci.modern_device_cfg)
          pci_device_unmap_range (d->pci.dev,
                                  (void *) d->pci.modern_device_cfg,
                                  d->pci.modern_device_cfg_len);
        if (d->pci.modern_isr)
          pci_device_unmap_range (d->pci.dev,
                                  (void *) d->pci.modern_isr,
                                  d->pci.modern_isr_len);
        if (d->pci.modern_notify)
          pci_device_unmap_range (d->pci.dev,
                                  (void *) d->pci.modern_notify,
                                  d->pci.modern_notify_len);
        if (d->pci.modern_common)
          pci_device_unmap_range (d->pci.dev,
                                  (void *) d->pci.modern_common,
                                  d->pci.modern_common_len);
        d->pci.probed = 0;
        d->pci.dev = NULL;
        d->pci.modern_common = d->pci.modern_notify = NULL;
        d->pci.modern_isr = d->pci.modern_device_cfg = NULL;
        fprintf (stderr, "virtio-vsock: %s owned, trying next device\n",
                 owned_slots[attempts - 1]);
      }
  }

  virtio_pci_reset (&d->pci);
  virtio_pci_set_driver (&d->pci);

  offered = virtio_pci_read_host_features64 (&d->pci);
  if (!(offered & VIRTIO_F_VERSION_1))
    {
      fprintf (stderr, "virtio-vsock: VIRTIO_F_VERSION_1 not offered "
               "(host features 0x%llx)\n",
               (unsigned long long) offered);
      return ENODEV;
    }
  accepted = VIRTIO_F_VERSION_1;
  if (offered & (1ull << VVSOCK_EVENT_IDX_BIT))
    accepted |= (1ull << VVSOCK_EVENT_IDX_BIT);
  /* SEQPACKET (bit 1) deliberately not accepted: stream MVP. */
  virtio_pci_set_guest_features64 (&d->pci, accepted);
  fprintf (stderr, "virtio-vsock: offered features 0x%llx, accepted 0x%llx\n",
           (unsigned long long) offered, (unsigned long long) accepted);

  err = virtio_pci_features_ok (&d->pci);
  if (err)
    return err;

  err = virtio_queue_setup (&d->pci, &d->rxq, VVSOCK_VQ_RX);
  if (err)
    return err;
  err = virtio_queue_setup (&d->pci, &d->txq, VVSOCK_VQ_TX);
  if (err)
    {
      virtio_pci_reset (&d->pci);
      return err;
    }
  err = virtio_queue_setup (&d->pci, &d->eventq, VVSOCK_VQ_EVENT);
  if (err)
    {
      virtio_pci_reset (&d->pci);
      return err;
    }
  /* Fresh queues: posted bookkeeping must reset with them (a
     restart after reset would otherwise skip reposting slots the
     reset device no longer holds). */
  memset (d->rx_posted, 0, sizeof d->rx_posted);
  memset (d->event_posted, 0, sizeof d->event_posted);
  memset (d->tx_used, 0, sizeof d->tx_used);
  virtio_queue_set_event_idx (&d->rxq, (accepted >> VVSOCK_EVENT_IDX_BIT) & 1);
  virtio_queue_set_event_idx (&d->txq, (accepted >> VVSOCK_EVENT_IDX_BIT) & 1);
  virtio_queue_set_event_idx (&d->eventq,
                              (accepted >> VVSOCK_EVENT_IDX_BIT) & 1);

  /* DMA pools: one contiguous allocation each.  Never freed (see
     the lifetime note in the header). */
  err = virtio_dma_alloc (&d->pci,
                          VVSOCK_RX_POOL * VVSOCK_RX_BUF_SIZE,
                          &pv, &d->rx_pool_phys);
  if (err)
    return err;
  d->rx_pool = pv;
  memset (d->rx_pool, 0, VVSOCK_RX_POOL * VVSOCK_RX_BUF_SIZE);

  err = virtio_dma_alloc (&d->pci,
                          VVSOCK_TX_POOL * VVSOCK_TX_BUF_SIZE,
                          &pv, &d->tx_pool_phys);
  if (err)
    return err;
  d->tx_pool = pv;
  memset (d->tx_pool, 0, VVSOCK_TX_POOL * VVSOCK_TX_BUF_SIZE);

  err = virtio_dma_alloc (&d->pci,
                          VVSOCK_EVENT_POOL * sizeof (uint32_t),
                          &pv, &d->event_pool_phys);
  if (err)
    return err;
  d->event_pool = pv;
  memset (d->event_pool, 0, VVSOCK_EVENT_POOL * sizeof (uint32_t));

  err = virtio_pci_driver_ok (&d->pci);
  if (err)
    return err;

  virtio_pci_read_isr (&d->pci);

  queues[0] = &d->rxq;
  queues[1] = &d->txq;
  queues[2] = &d->eventq;
  return virtio_irq_install (&d->irq, &d->pci, queues, 3);
}

error_t
vvsock_dev_claim_check (struct vvsock *d)
{
  uint8_t status = virtio_pci_read_status (&d->pci);

  if (status == 0)
    return 0;
  if (!vvsock_force_takeover)
    {
      fprintf (stderr, "virtio-vsock: %04x:%02x:%02x.%x is already in use "
               "(device status 0x%x); only one driver may own a virtio "
               "device\n  (a driver that died leaves the device in this "
               "state; take it over with --force)\n",
               d->pci.dev->domain, d->pci.dev->bus, d->pci.dev->dev,
               d->pci.dev->func, status);
      return EBUSY;
    }
  fprintf (stderr, "virtio-vsock: taking over %04x:%02x:%02x.%x "
           "(device status 0x%x)\n",
           d->pci.dev->domain, d->pci.dev->bus, d->pci.dev->dev,
           d->pci.dev->func, status);
  return 0;
}

error_t
vvsock_dev_read_config (struct vvsock *d)
{
  /* guest_cid is the only config field (u64 at offset 0).  Read
     size-bounded: two dwords, rejecting reserved values (input
     lesson: a device publishing fewer bytes must not have its
     tail invented).  Plausibility is the CID itself: > 2 and
     <= UINT32_MAX per the QEMU property validation.

     Seqlock against migration CID swaps using the direct
     generation register read (see helper). */
  uint32_t lo = 0, hi = 0;
  uint64_t cid = 0;
  int tries;

  for (tries = 0; tries < 5; tries++)
    {
      uint8_t gen0 = vvsock_config_generation (d);
      lo = virtio_pci_read_config (&d->pci, 0);
      hi = virtio_pci_read_config (&d->pci, 4);
      if (gen0 == vvsock_config_generation (d))
        break;
    }
  cid = ((uint64_t) hi << 32) | lo;

  if (cid <= 2 || cid > 0xffffffffULL)
    {
      fprintf (stderr, "virtio-vsock: implausible guest_cid %llu\n",
               (unsigned long long) cid);
      return EIO;
    }
  d->guest_cid = cid;
  if (vvsock_verbose)
    fprintf (stderr, "virtio-vsock: guest_cid=%llu\n",
             (unsigned long long) cid);
  return 0;
}

error_t
vvsock_dev_init (struct vvsock *d, const char *override)
{
  return vvsock_dev_init_ex (d, override, NULL, 0);
}

error_t
vvsock_dev_init_ex (struct vvsock *d, const char *override,
                    const char *const *exclude, int nexclude)
{
  error_t err = vvsock_dev_bring_up (d, override, exclude, nexclude);

  if (err)
    virtio_pci_reset (&d->pci);
  return err;
}
