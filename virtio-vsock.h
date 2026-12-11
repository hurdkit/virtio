/* virtio-vsock (device 19) driver for GNU/Hurd (plan
   stuff/virtio_vsock_plan.md).

   Modern-only: QEMU exposes vsock only as vhost-backed devices
   (vhost-vsock-pci / vhost-user-vsock-pci), both forcing virtio 1,
   so AUTO resolves to MODERN explicitly (gpu/input precedent: a
   legacy probe enables I/O space on candidates and must not run
   first) and --transport=legacy fails ENODEV.  There is no
   transitional form and no emulated device.

   Protocol: three queues (RX 0 host->guest, TX 1 guest->host,
   EVENT 2), connection handshake REQUEST/RESPONSE/RST, stream
   data OP_RW, and credit flow control.  The engine mirrors Linux
   net/vmw_vsock/virtio_transport_common.c accounting field for
   field: per-connection buf_alloc (our advertised receive buffer),
   fwd_cnt (bytes the peer has consumed from us, advanced only on
   consumption), peer_buf_alloc/peer_fwd_cnt (peer's latest header),
   tx_cnt (credit taken via get_credit, refunded via put_credit on
   partial sends).  Sendable space is
   min(peer_buf_alloc, buf_alloc) - (tx_cnt - peer_fwd_cnt), clamped
   at zero in s64 (a peer shrinking its window mid-connection must
   not underflow).  Zero-credit OP_RW packets are never posted.

   RX buffers are posted continuously (one header+payload buffer
   per slot, Linux virtio_transport.c rx_fill shape); the pool
   depth is the receive backpressure.  A connection's advertised
   buf_alloc never exceeds the bytes actually posted plus the bytes
   queued for delivery, so an honest advertisement is structural:
   inc_rx rejects payload past buf_alloc exactly like Linux.

   Connections are keyed by (src_cid, src_port, dst_port) tuples.
   The engine is stream-only for MVP (no SEQPACKET negotiation):
   packets with an unknown type get the responder RST.  Inbound
   packets for unknown tuples also get RST (Linux
   reset_no_sock), except RST itself which is never answered.
   Inbound REQUESTs on a listening guest port synthesize an
   accepted connection and answer RESPONSE (Phase 2 listen path);
   with no listener registered they fall through to the RST reply.

   One RX/EVENT consumer thread owns the RX and EVENT queues
   (arm-per-wait EVENT_IDX discipline, budgeted drain so a flood
   cannot starve the stop flag); a TX consumer thread owns TX
   completions.  All connection state lives under one device
   mutex (d->lock); senders and receivers wait on per-connection
   condvars signalled with that mutex held.  There is no lock
   nesting except d->lock -> tx_lock in the TX reserve/record path
   (a leaf lock taken briefly, never held across a cond wait), and
   the queue core's own lock inside post/pop.

   Accepted connections (inbound REQUEST on a listening port) sit
   in the listener's accept queue until vvsock_accept() dequeues
   them; accepted implies already RESPONSEd (Linux inserts the
   child connected and sends RESPONSE before accept returns it).

   DMA lifetime (mirrors gpu/input/block/net): queue regions and
   buffer pools are allocated with virtio_dma_alloc
   (vm_allocate_contiguous) and deliberately never freed.  They are
   reclaimed by the kernel at task exit, after teardown quiesces
   the device.  */

#ifndef VIRTIO_VSOCK_H
#define VIRTIO_VSOCK_H

#include <stdint.h>
#include <stddef.h>
#include <pthread.h>

#include "virtio-pci.h"
#include "virtio-queue.h"

/* PCI 0x1af4:0x1053 (modern, 0x1040 + 19). */
#define VVSOCK_DEVICE_ID 0x1053
#define VVSOCK_VIRTIO_ID 19

/* Feature bits (virtio_vsock.h).  SEQPACKET is never negotiated in
   the stream MVP: negotiating it without EOM/EOR handling would
   corrupt message boundaries (plan section 4.3). */
#define VVSOCK_F_SEQPACKET 1
#define VVSOCK_EVENT_IDX_BIT 29

/* Queue roles (Linux VSOCK_VQ_*): RX host->guest (guest posts
   buffers), TX guest->host (guest posts packets), EVENT
   device->guest reset notifications. */
#define VVSOCK_VQ_RX 0
#define VVSOCK_VQ_TX 1
#define VVSOCK_VQ_EVENT 2

/* Packet header (struct virtio_vsock_hdr, packed, little-endian):
   8+8+4+4+4+2+2+4+4+4 = 44 bytes. */
#define VVSOCK_HDR_SIZE 44

/* Types and ops (virtio_vsock.h enums). */
#define VVSOCK_TYPE_STREAM    1
#define VVSOCK_TYPE_SEQPACKET 2

#define VVSOCK_OP_INVALID         0
#define VVSOCK_OP_REQUEST         1
#define VVSOCK_OP_RESPONSE        2
#define VVSOCK_OP_RST             3
#define VVSOCK_OP_SHUTDOWN        4
#define VVSOCK_OP_RW              5
#define VVSOCK_OP_CREDIT_UPDATE   6
#define VVSOCK_OP_CREDIT_REQUEST  7

/* SHUTDOWN direction flags. */
#define VVSOCK_SHUTDOWN_RCV  1
#define VVSOCK_SHUTDOWN_SEND 2
#define VVSOCK_SHUTDOWN_MASK 3

/* Connection states (engine-local names for the Linux socket
   states the transport dispatches on). */
#define VVSOCK_ST_FREE       0
#define VVSOCK_ST_CONNECTING 1  /* SYN_SENT: REQUEST sent, await RESPONSE */
#define VVSOCK_ST_CONNECTED  2  /* ESTABLISHED */
#define VVSOCK_ST_CLOSING    3  /* local close sent, awaiting peer/timeout */

/* Reserved CIDs (vm_sockets.h): 0 any, 1 local loopback, 2 host. */
#define VVSOCK_CID_ANY   0ULL
#define VVSOCK_CID_LOCAL 1ULL
#define VVSOCK_CID_HOST  2ULL

/* Ephemeral source port base for guest-initiated connects.  Linux
   picks a free port near VMADDR_PORT_ANY assignments; a simple
   counter from a high base is collision-free within one driver
   lifetime and avoids the well-known guest-listen space. */
#define VVSOCK_EPHEMERAL_BASE 100000u

/* Geometry.  RX pool depth is receive backpressure: each slot is
   one packet buffer (header + payload).  buf_alloc advertised to
   the peer is the pool's total payload capacity, so the honest-
   advertisement rule holds by construction.  TX pool depth bounds
   in-flight packets; the credit window bounds in-flight bytes. */
#define VVSOCK_RX_POOL 16
#define VVSOCK_RX_PAYLOAD_MAX 4096
#define VVSOCK_RX_BUF_SIZE (VVSOCK_HDR_SIZE + VVSOCK_RX_PAYLOAD_MAX)
#define VVSOCK_BUF_ALLOC (VVSOCK_RX_POOL * VVSOCK_RX_PAYLOAD_MAX)

#define VVSOCK_TX_POOL 16
#define VVSOCK_TX_PAYLOAD_MAX 4096
#define VVSOCK_TX_BUF_SIZE (VVSOCK_HDR_SIZE + VVSOCK_TX_PAYLOAD_MAX)

/* Linux caps each packet payload at 64 KiB
   (VIRTIO_VSOCK_MAX_PKT_BUF_SIZE); our pool uses 4 KiB packets,
   and the send loop splits larger user writes at the pool size,
   which is stricter and therefore compliant. */

/* EVENT queue pool: Linux posts a small list of event buffers and
   refills each consumed one.  Four buffers cover reset bursts
   without unbounded DMA footprint. */
#define VVSOCK_EVENT_POOL 4

/* Connection table size: one driver process owns one guest CID;
   agent/control channels need a handful of concurrent streams.
   Listeners share the table size (one listen slot per table row).
   Excess connects fail ENOBUFS rather than growing the table. */
#define VVSOCK_MAX_CONNS 16

/* Consumer waits.  Poll slice bounds stop latency; budget bounds
   one drain pass so a flood cannot starve the stop flag (input
   precedent: VINPUT_POLL_SEC / VINPUT_EVT_BUDGET). */
#define VVSOCK_POLL_SEC 1
#define VVSOCK_DRAIN_BUDGET 64

/* Credit-update policy (Linux stream_do_dequeue): emit CREDIT_UPDATE
   when fwd_cnt advanced since the last outbound header AND free
   space is below one packet max OR the queued rx bytes fell to the
   low-water mark.  Mirrored at recv-delivery points. */
#define VVSOCK_CREDIT_LOW_WATER 4096

/* Timeouts.  Connect: Linux VSOCK_DEFAULT_CONNECT_TIMEOUT is 2 s.
   Close linger: VSOCK_CLOSE_TIMEOUT is 8 s.  Both are engine
   defaults, overridable per call. */
#define VVSOCK_CONNECT_TIMEOUT_SEC 2
#define VVSOCK_CLOSE_TIMEOUT_SEC 8

/* Harness hold-loop tick (mirrors input). */
#define VVSOCK_TICK_MS 200

struct vvsock_conn;

/* One delivered RX chunk queued inside a connection.  Payload is
   copied out of the DMA pool before the RX slot is reposted, so
   chunks own their bytes. */
struct vvsock_rx_chunk
{
  uint32_t len;
  uint8_t *data; /* malloc-owned, freed on consume */
  struct vvsock_rx_chunk *next;
};

/* Connection state.  All fields are guarded by the device mutex
   (d->lock) except the condvar itself.  Credit fields mirror
   Linux struct virtio_vsock_sock member-for-member.

   Ownership: a vvsock_conn* is a pointer into the device's
   connection table.  The caller that created it (connect/accept
   success) owns it until vvsock_conn_close(); after close the
   slot returns to the free pool and the pointer is invalid.
   accept_next threads the listener accept queue through
   accept_next (guarded by d->lock). */
struct vvsock_conn
{
  int in_use;
  /* ABA guard for lock-dropping waits: bumped on every alloc and
     every close-free.  A waiter that drops d->lock (TX-slot wait,
     proxy copy threads) snapshots (in_use, gen) before sleeping
     and revalidates after: a mismatch means the slot was freed
     and possibly reallocated -- the stale pointer must not be
     dereferenced further.  Mirrors serial's removed_atomic
     discipline, generalized to a generation. */
  uint32_t gen;
  int state; /* VVSOCK_ST_* */
  uint64_t remote_cid;
  uint32_t remote_port;
  uint32_t local_port; /* our ephemeral (client) or listen port (accepted) */

  /* Credit accounting (Linux names kept so the mapping is
     auditable against virtio_transport_common.c). */
  uint32_t buf_alloc;     /* our advertised receive buffer (wire) */
  uint64_t fwd_cnt64;     /* bytes consumed from peer (internal u64;
                             wire field is low 32 bits) */
  uint64_t last_fwd_cnt64;
  uint32_t peer_buf_alloc;
  uint64_t peer_fwd_cnt64; /* adopted peer fwd_cnt, monotonic-extended */
  uint64_t tx_cnt64;       /* credit taken (get_credit adds, put refunds) */
  uint32_t rx_bytes;      /* buffered, unconsumed payload */

  int peer_shutdown;     /* VVSOCK_SHUTDOWN_* bits from peer SHUTDOWN */
  int local_shutdown;    /* VVSOCK_SHUTDOWN_* bits we have sent */
  int done;              /* terminal: senders/recv observe error/EOF */
  int closed;            /* vvsock_conn_close() ran (slot reusable);
                            a second close is a no-op, not a UAF */
  int connect_err;       /* errno mapped for waiters (ECONNRESET etc.) */
  int accepted;          /* arrived via guest listen (Phase 2) */

  struct vvsock_rx_chunk *rx_head;
  struct vvsock_rx_chunk *rx_tail;

  /* Listener accept-queue link (valid while accepted && queued). */
  struct vvsock_conn *accept_next;

  pthread_cond_t cv;     /* signalled on data/credit/state change */
};

/* Guest listen registration (Phase 2).  A listening port accepts
   inbound REQUESTs; accepted connections land on the accept queue
   until vvsock_accept() dequeues them.  One listener per port;
   duplicate listens return the existing listener. */
struct vvsock_listener
{
  int in_use;
  uint32_t port;
  struct vvsock_conn *accept_head;
  struct vvsock_conn *accept_tail;
  pthread_cond_t cv;
};

struct vvsock
{
  struct virtio_pci_dev pci;
  struct virtio_queue rxq;
  struct virtio_queue txq;
  struct virtio_queue eventq;
  struct virtio_irq irq;

  uint64_t guest_cid;

  /* RX pool: RX_POOL single-packet DMA buffers in one contiguous
     allocation, indexed by slot.  rx_posted[] is consumer-private
     (the RX consumer thread posts/pops, plus the initial fill
     before the thread starts), so no lock: same discipline as
     input evt. */
  uint8_t *rx_pool;
  uint64_t rx_pool_phys;
  uint16_t rx_head_arr[VVSOCK_RX_POOL];
  int rx_posted[VVSOCK_RX_POOL];

  /* TX pool: TX_POOL packet buffers.  Slots are reserved under
     tx_lock by senders and recycled by the TX consumer.  A slot is
     FREE -> RESERVED (poster filling) -> POSTED (head recorded,
     deferred post published) -> FREE (consumer recycled).  The
     head is recorded BEFORE the deferred post is kicked, so a
     completion can never outrun the record and alias onto a
     recycled slot (serial POSTED-before-notify discipline). */
  uint8_t *tx_pool;
  uint64_t tx_pool_phys;
  uint16_t tx_head_arr[VVSOCK_TX_POOL];
  int tx_used[VVSOCK_TX_POOL]; /* 0 free, 1 reserved/filling, 2 posted */
  pthread_mutex_t tx_lock;
  pthread_cond_t tx_cv; /* signalled when a slot frees (senders wait here) */

  /* EVENT pool: EVENT_POOL 4-byte event buffers, consumer-owned
     exactly like RX. */
  uint32_t *event_pool;
  uint64_t event_pool_phys;
  uint16_t event_head_arr[VVSOCK_EVENT_POOL];
  int event_posted[VVSOCK_EVENT_POOL];

  /* Connection table and listeners, guarded by lock.  The lock is
     initialized at bring-up (before any consumer starts); condvars
     inside table entries are also initialized there. */
  pthread_mutex_t lock;
  int lock_init;
  struct vvsock_conn conns[VVSOCK_MAX_CONNS];
  struct vvsock_listener listeners[VVSOCK_MAX_CONNS];
  uint32_t next_ephemeral;
  uint32_t conn_gen_next; /* bumped per alloc/free (wraps harmlessly:
                             ABA across 2^32 reuses is unreachable) */

  /* Consumer threads: RX/EVENT consumer owns rxq+eventq; TX CHER
     consumer owns txq completions.  STOP is written by teardown
     and read by the threads with seq-cst atomics; *_STARTED is
     exchanged at stop so a second stop cannot re-join a dead
     thread (input/net precedent). */
  pthread_t rx_consumer;
  int rx_consumer_started;
  pthread_t tx_consumer;
  int tx_consumer_started;
  int stop;
  int consumer_error;

  /* Counters (relaxed atomics; harness summary reads them). */
  unsigned long pkts_rx;
  unsigned long pkts_tx;
  unsigned long bad_completions;
  unsigned long rst_no_sock;     /* responder RSTs sent */
  unsigned long credit_stalls;   /* sends that found zero window */
  unsigned long discarded;       /* RX payload dropped (overrun/closed) */
  unsigned long resets_seen;     /* TRANSPORT_RESET events */
  unsigned long connect_timeouts;
};

extern int vvsock_verbose;
/* --force takeover (claim rule mirrors gpu/input). */
extern int vvsock_force_takeover;

/* virtio-vsock-dev.c */
error_t vvsock_dev_init (struct vvsock *, const char *override);
error_t vvsock_dev_init_ex (struct vvsock *, const char *override,
                            const char *const *exclude, int nexclude);
error_t vvsock_dev_claim_check (struct vvsock *);
/* Read guest_cid size-bounded into d->guest_cid.  Callable after
   FEATURES_OK, before or after DRIVER_OK (config is gated on the
   former, not the latter). */
error_t vvsock_dev_read_config (struct vvsock *);
/* Start the RX/EVENT and TX consumer threads (posts all pools). */
error_t vvsock_dev_start_consumers (struct vvsock *);
/* Stop both consumers (flag + join) and fail every live
   connection (done=1, ECONNRESET) so no waiter hangs.  Safe when
   consumers never started. */
void vvsock_dev_stop_consumers (struct vvsock *);
/* Uninstall IRQs only.  Consumers must already be stopped. */
void vvsock_dev_quiesce (struct vvsock *);

/* Connection API (all lock internally; none may be called while
   holding d->lock -- the harness/proxy never do). */

/* Guest-initiated connect: allocate a connection, send REQUEST,
   wait for RESPONSE/RST/timeout.  On success *OUT_CONN holds the
   connection (caller owns it until vvsock_conn_close).  TIMEOUT_SEC
   <= 0 selects the 2 s default.  Returns 0, ECONNRESET on peer
   RST, ETIMEDOUT on expiry, ENOBUFS when the table is full. */
error_t vvsock_connect (struct vvsock *, uint64_t dst_cid, uint32_t dst_port,
                        int timeout_sec, struct vvsock_conn **out_conn);

/* Guest listen: register PORT for host-initiated connects.
   Idempotent per port (second call returns the same listener via
   *OUT_LISTENER).  Accepted connections are retrieved with
   vvsock_accept. */
error_t vvsock_listen (struct vvsock *, uint32_t port,
                       struct vvsock_listener **out_listener);

/* Accept one host-initiated connection: blocks until one arrives,
   TIMEOUT_SEC elapses (ETIMEDOUT) or the device stops.  TIMEOUT_SEC
   < 0 blocks until accepted or stopped; 0 selects a 2 s default. */
error_t vvsock_accept (struct vvsock *, struct vvsock_listener *,
                       int timeout_sec, struct vvsock_conn **out_conn);

/* Send LEN bytes on CONN, credit-gated: splits into packets of at
   most VVSOCK_TX_PAYLOAD_MAX, never exceeds the peer window, and
   blocks while the window is exhausted until credit arrives,
   TIMEOUT_SEC elapses (ETIMEDOUT; bytes sent so far in *SENT_OUT
   when non-NULL and >0 the error is still returned with the count)
   or the connection dies (EPIPE).  TIMEOUT_SEC < 0 is unbounded
   (bounded by connection death).  *SENT_OUT is set on success too. */
error_t vvsock_send (struct vvsock *, struct vvsock_conn *,
                     const uint8_t *buf, size_t len, int timeout_sec,
                     size_t *sent_out);

/* Receive up to LEN bytes: blocks until >=1 byte, EOF (peer full
   shutdown and queue drained -> 0 bytes, return 0), error (done
   with no data -> ECONNRESET), or TIMEOUT_SEC elapses (ETIMEDOUT).
   TIMEOUT_SEC < 0 blocks until data/EOF/error/device-stop.  Dec_rx
   credit accounting happens here (fwd_cnt advances on consumption)
   and a CREDIT_UPDATE is emitted under the Linux policy. */
error_t vvsock_recv (struct vvsock *, struct vvsock_conn *,
                     uint8_t *buf, size_t len, int timeout_sec,
                     size_t *recv_out);

/* Half-close helpers (Linux semantics): shutdown_send sends
   SHUTDOWN(SEND); shutdown_both sends SHUTDOWN(RCV|SEND). */
error_t vvsock_shutdown_send (struct vvsock *, struct vvsock_conn *);
error_t vvsock_shutdown_both (struct vvsock *, struct vvsock_conn *);

/* Full close: SHUTDOWN(both) unless the peer already fully shut
   (then RST, Linux close), await peer completion up to linger
   TIMEOUT_SEC (default 8 s), then RST.  Marks done, wakes waiters,
   frees queued RX data, unlinks any pending accept, and returns
   the slot to the table pool.  Idempotent: a second call on the
   same pointer is a no-op (engine `closed` guard) -- but callers
   must still not USE the conn after close, since the slot may be
   reallocated to a new connection. */
void vvsock_conn_close (struct vvsock *, struct vvsock_conn *,
                        int linger_sec);

/* Poll helpers for the proxy copy loops. */
int vvsock_conn_readable (struct vvsock *, struct vvsock_conn *);
int vvsock_conn_writable (struct vvsock *, struct vvsock_conn *);
int vvsock_conn_done (struct vvsock *, struct vvsock_conn *);

#endif /* VIRTIO_VSOCK_H */
