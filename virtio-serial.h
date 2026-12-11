/* virtio-serial (device 3) driver for GNU/Hurd (plan
   stuff/virtio_serial_plan.md).
 *
 * Unlike sound/gpu/input this device has both a transitional
   (legacy, PCI 1af4:1003) and a modern (virtio-1.0, PCI 1af4:1043)
   form, so AUTO keeps its normal meaning (legacy-if-offered else
   modern) and --transport selects the form explicitly.  A function
   carries one control queue pair (queues 2/3) plus an in/out pair
   per port: port 0 at queues 0/1, port N>=1 at 2+2N/3+2N.  The repo
   tracks at most VIRTIO_IRQ_MAX_QUEUES (8) queues, so the driver
   binds at most VSER_MAX_BOUND_PORTS (3) ports and reports the
   truncation when the device advertises more (plan D6/S5).
 *
 * Handshake (multiport): after DRIVER_OK the driver posts
   control-in buffers, sends DEVICE_READY, and the host answers
   PORT_ADD per realized port; the driver replies PORT_READY and
   the host follows with CONSOLE_PORT / PORT_NAME / PORT_OPEN.
   Without MULTIPORT there is no handshake: port 0 is implicitly
   guest-connected at DRIVER_OK.  One consumer thread polls the
   control and per-port queues (the queue core has no multi-queue
   wait primitive, and stop latency matters more than the 1 ms idle
   poll), arm-per-cycle EVENT_IDX discipline included.
 *
 * Open gates are asymmetric in QEMU (plan §4.2): host-to-guest data
   needs both sides connected, while guest-to-host writes to a
   host-closed port are silently discarded by the device.  The
   engine therefore tracks host/guest open state per port and
   counts bytes submitted while host-closed (discarded_closed)
   instead of pretending they were delivered.
 *
 * DMA lifetime (mirrors gpu/input/blk/net): queue regions and
   buffer pools are allocated with virtio_dma_alloc
   (vm_allocate_contiguous) and deliberately never freed.  They are
   reclaimed by the kernel at task exit, after teardown quiesces
   the device.  Freeing them while the device could still DMA
   would let it write into freed pages; stop-consumer-before-
   quiesce ordering makes the leak-by-design safe. */

#ifndef VIRTIO_SERIAL_H
#define VIRTIO_SERIAL_H

#include <stdint.h>
#include <stddef.h>
#include <pthread.h>

#include "virtio-pci.h"
#include "virtio-queue.h"

/* PCI 0x1af4:0x1003 (legacy) / 0x1af4:0x1043 (modern, 0x1040 + 3). */
#define VSER_DEVICE_ID 0x1003
#define VSER_VIRTIO_ID 3

/* Device feature bits (virtio_console.h).  EMERG_WRITE is always
   offered by QEMU but never negotiated: the emergency register is
   an oops escape hatch, not a data path (plan §4.4), and leaving it
   unnegotiated keeps the config window driver-read-only here. */
#define VSER_F_SIZE        0
#define VSER_F_MULTIPORT   1
#define VSER_F_EMERG_WRITE 2
#define VSER_EVENT_IDX_BIT 29

/* Control events (virtio_console.h). */
#define VSER_CTRL_DEVICE_READY   0
#define VSER_CTRL_PORT_ADD       1
#define VSER_CTRL_PORT_REMOVE    2
#define VSER_CTRL_PORT_READY     3
#define VSER_CTRL_CONSOLE_PORT   4
#define VSER_CTRL_RESIZE         5
#define VSER_CTRL_PORT_OPEN      6
#define VSER_CTRL_PORT_NAME      7

/* Queue roles.  QEMU creates port 0 pairs first (backward compat),
   then the control pair, then pairs for ports 1..max_ports-1. */
#define VSER_VQ_PORT0_IN  0
#define VSER_VQ_PORT0_OUT 1
#define VSER_VQ_CTRL_IN   2
#define VSER_VQ_CTRL_OUT  3
#define VSER_VQ_PORT_IN(id)  (2 + 2 * (id))  /* id >= 1 */
#define VSER_VQ_PORT_OUT(id) (3 + 2 * (id))  /* id >= 1 */

/* Port cap (plan D6): 3 ports bound the tracked queues at exactly
   the shared 8-queue ceiling (2 port pairs + control pair = 8).
   Ports the host announces past the cap are dropped with a counter
   and reported truncated in --status, never silently bound. */
#define VSER_MAX_BOUND_PORTS 3
#define VSER_MAX_QUEUES 8

/* Buffer geometry.  A control buffer holds the 8-byte header plus a
   bounded PORT_NAME payload; PORT_NAME values past the device-open
   name limit (127 chars) are truncated at store time.  Stream
   buffers are one page: the host splits larger writes across
   posted in-buffers, and the engine chunks larger guest writes. */
#define VSER_CTRL_BUF_SIZE 256
#define VSER_CTRL_HDR_SIZE 8
#define VSER_NAME_MAX 127
#define VSER_IO_BUF_SIZE 4096

/* Posted-buffer pools.  In-buffer depth is backpressure: the host
   stops completing when the guest stops reposting.  Control-in
   depth covers the full post-READY burst (ADD + NAME/OPEN/CONSOLE
   per port) without the consumer needing to win a race. */
#define VSER_CTRL_IN_POOL 16
#define VSER_CTRL_OUT_POOL 16
#define VSER_IN_POOL 8
#define VSER_OUT_POOL 8

/* Per-port host-to-guest FIFO (inbound chunks land here even in
   harness mode, where the callback also observes them).  Overflow
   drops are counted (rx_dropped_bytes), never silent. */
#define VSER_RX_RING_SIZE (64 * 1024)

/* Consumer queue-wait slice per queue (ms): the consumer round-robins
   wait_progress_ms over its queues, so any one queue's completion
   is noticed within one slice even though interrupts broadcast
   only that queue's condvar.  5 ms bounds cross-queue latency
   while keeping idle wakeups negligible (8 queues x 5 ms worst
   case is still ~1600 polls/s only while a wait is outstanding;
   the common case wakes on the first busy queue). */
#define VSER_QUEUE_WAIT_MS 5
/* Stop-flag slice (ms): the round-robin re-checks stop at least
   this often even when every wait times out. */
#define VSER_STOP_SLICE_MS 5
/* Bounded ctrl_send wait rounds (see virtio-serial-dev.c): each
   round is one 1 ms poll of the slot flag; 5000 rounds = 5 s. */
#define VSER_CTRL_WAIT_ROUNDS 5000

/* Handshake quiet period: a handful of consecutive no-event polls
   after the last control message marks the burst complete (the
   protocol has no end-of-burst marker). */
#define VSER_QUIET_POLLS 5
#define VSER_DRAIN_BUDGET 64

/* Wait slices for blocking read/write waits: the condvar is woken
   promptly by completions, the slice only bounds stop/removal and
   deadline re-evaluation latency. */
#define VSER_WAIT_SLICE_MS 200

/* Safety deadline (sec) for a posted write chunk when the caller
   passed timeout 0 (D_NOWAIT): once posted, the chunk is committed
   and its completion is the reply, but a wedged device must not
   hang the RPC thread forever.  Ten seconds is far beyond any
   legitimate queue drain (pool of 8 x 4 KiB) yet bounds the hang. */
#define VSER_NOWAIT_WRITE_DEADLINE_SEC 10

/* Quiesce drain bound for in-flight writes (blk discipline):
   writers end at their own deadlines (NOWAIT safety bound above,
   or the caller's timeout); the drain bound outlasts the longest
   legitimate wait, after which quiesce resets the device under
   any straggler rather than hanging teardown forever. */
#define VSER_DRAIN_TIMEOUT_SEC (VSER_NOWAIT_WRITE_DEADLINE_SEC + 5)
#define VSER_DRAIN_POLL_MS 100

/* Harness hold-loop tick (mirrors input). */
#define VSER_TICK_MS 200

/* Control "id" for device-scoped messages (Linux uses BAD_ID). */
#define VSER_BAD_ID 0xffffffffu

/* Config offsets (struct virtio_console_config): cols/rows share
   dword 0; max_nr_ports is dword 1.  Only the published prefix of
   the config window is ever read (size-bounded, input lesson). */
#define VSER_CFG_DWORD0 0
#define VSER_CFG_MAX_PORTS 4

/* Out-slot states (VSER_OUT_*): reserved/posted/done give the
   completion path a slot to annotate without the poster racing
   the device (posts are deferred until the slot is recorded). */
#define VSER_OUT_FREE 0
#define VSER_OUT_RESERVED 1
#define VSER_OUT_POSTED 2
#define VSER_OUT_DONE 3

struct vser_port
{
  uint32_t id;              /* device port id (== slot index, positional) */
  int bound;                /* queues set up for this slot */
  int present;              /* PORT_ADD seen (or implicit port 0) */
  int removed;              /* PORT_REMOVE seen */
  int is_console;
  int have_name;
  int name_truncated;
  /* Open name for device_open: the full PORT_NAME when it fits,
     else a 124-char prefix plus "-<id>" suffix, unique per port
     so two long host names sharing a prefix never collide on
     lookup (plan SR4 follow-up). */
  char open_name[VSER_NAME_MAX + 1];
  char name[VSER_NAME_MAX + 1];
  int host_connected;       /* host side open (PORT_OPEN from host) */
  int guest_connected;      /* our side open (PORT_OPEN sent / implicit) */
  /* Atomic mirrors of the two flags readers poll without dev_lock
     (read EOF checks removed; write host_open snapshot).  Kept in
     sync under dev_lock by every writer of the plain fields;
     readers load with seq-cst atomics and never nest rx/out locks
     under dev_lock. */
  volatile int removed_atomic;
  volatile int host_connected_atomic;
  int handles;              /* guest opens (engine-managed) */
  /* Serializes guest open/close transitions (handles count +
     guest_connected + PORT_OPEN post ordering): without it, a
     close's OPEN(0) can overtake a concurrent open's OPEN(1) on
     the control queue.  Taken only around short dev_lock sections
     and the non-blocking ctrl post; never held across waits. */
  pthread_mutex_t trans_lock;

  struct virtio_queue inq;  /* host -> guest */
  struct virtio_queue outq; /* guest -> host */

  /* In pool: fill (start thread / PORT_ADD) and repost (consumer)
     both check-then-post slots; in_lock serializes those sequences
     so a slot can never be posted twice.  Queue-core locks still
     guard the descriptors themselves. */
  uint8_t *in_pool;
  uint64_t in_pool_phys;
  uint16_t in_heads[VSER_IN_POOL];
  int in_posted[VSER_IN_POOL];
  pthread_mutex_t in_lock;

  /* Out pool: writers reserve slots under out_lock; the consumer
     annotates completions under the same lock. */
  uint8_t *out_pool;
  uint64_t out_pool_phys;
  uint16_t out_heads[VSER_OUT_POOL];
  size_t out_len[VSER_OUT_POOL];
  int out_state[VSER_OUT_POOL];
  /* Guarded by out_lock (set and read only under it). */
  int out_poisoned;
  pthread_mutex_t out_lock;
  pthread_cond_t out_cv;

  /* Inbound FIFO (plain memory, not DMA). */
  uint8_t *rx_ring;
  size_t rx_head, rx_tail, rx_count;
  pthread_mutex_t rx_lock;
  pthread_cond_t rx_cv;

  /* Per-port counters (atomic adds; read by harness/status). */
  unsigned long bytes_in;
  unsigned long bytes_out;
  unsigned long discarded_closed;
};

/* Snapshot of one port for --status / serve diagnostics. */
struct vser_port_info
{
  uint32_t id;
  int present;
  int removed;
  int is_console;
  int host_connected;
  int guest_connected;
  int handles;
  char name[VSER_NAME_MAX + 1];
  unsigned long bytes_in;
  unsigned long bytes_out;
  unsigned long discarded_closed;
};

struct vser
{
  struct virtio_pci_dev pci;
  struct virtio_irq irq;

  uint64_t offered, accepted;
  uint32_t max_nr_ports;    /* device-reported (config) */
  uint32_t advertised_queues;
  uint16_t cols, rows;
  int multiport;
  int event_idx;
  int bound_ports;          /* <= VSER_MAX_BOUND_PORTS */
  int truncated;            /* device offers more ports than bound */

  struct virtio_queue civq; /* host -> guest control */
  struct virtio_queue covq; /* guest -> host control */
  struct vser_port ports[VSER_MAX_BOUND_PORTS];

  /* Control pools.  In-pool is consumer-private; out-pool posts
     come from the consumer (handshake replies) and from guest
     open/close callers, serialized by ctrl_out_lock. */
  uint8_t *ctrl_in_pool;
  uint64_t ctrl_in_phys;
  uint16_t ctrl_in_heads[VSER_CTRL_IN_POOL];
  int ctrl_in_posted[VSER_CTRL_IN_POOL];
  /* Serializes ctrl_in check-post-mark sequences (initial fill
     on the start thread vs consumer repost), mirroring in_lock. */
  pthread_mutex_t ctrl_in_lock;
  uint8_t *ctrl_out_pool;
  uint64_t ctrl_out_phys;
  uint16_t ctrl_out_heads[VSER_CTRL_OUT_POOL];
  int ctrl_out_posted[VSER_CTRL_OUT_POOL];
  /* Set when a wait_complete ctrl post timed out with its message
     still device-side posted: the late completion would be reaped
     as a later post's reply, so further posts refuse (EIO),
     mirroring input sts poisoning.  The caller fails the process;
     the next claimant's bring-up reset drains the device. */
  /* Guarded by ctrl_out_lock (set and read only under it). */
  int ctrl_out_poisoned;
  pthread_mutex_t ctrl_out_lock;

  /* Guards the port table fields (present/name/open state/handles).
     Global lock order (never inverted): dev_lock -> ctrl_out_lock
     is forbidden (ctrl_out posted under its own lock only);
     dev_lock -> rx_lock -> out_lock for state snapshots.  Readers
     snapshot removed/host state under dev_lock BEFORE taking
     rx_lock so the consumer's PORT_REMOVE path (dev_lock then
     rx_lock) cannot deadlock against a reader holding rx_lock.
     Writers snapshot under dev_lock, release it, then take
     out_lock.  The consumer never holds dev_lock across rx_lock
     or out_lock waits beyond the short snapshot sections. */
  pthread_mutex_t dev_lock;

  /* Consumer thread state (input discipline: seq-cst stop flag,
     exchange-guarded join, 1 ms poll bounds stop latency).  All
     three flags are accessed only via __atomic builtins. */
  pthread_t consumer;
  volatile int consumer_started;
  volatile int stop;
  volatile int consumer_error;

  /* Teardown gate for port writes (blk discipline): writers
     CAS-increment inflight at entry while stopping is clear;
     quiesce seals by CAS-ing inflight to -1 after drain.  A
     writer that never enters must not touch the out pool while
     quiesce resets the device under it. */
  volatile int stopping;
  volatile int inflight;

  /* Stream callback (harness): invoked by the consumer thread with
     a copy of each inbound chunk, valid only during the call.  Runs
     on the consumer thread: must not block or call back into the
     queue.  NULL in serve mode (the FIFO carries the stream). */
  void (*on_rx) (void *ctx, uint32_t port_id, const uint8_t *data,
                 size_t len);
  void *on_rx_ctx;

  /* Counters (relaxed atomics). */
  unsigned long ctrl_rx, ctrl_tx, bad_ctrl;
  unsigned long port_adds_seen, port_adds_overflow, port_removes;
  unsigned long bad_completions, rx_dropped_bytes;
  unsigned long bytes_in_total, bytes_out_total, discarded_closed_total;
};

extern int vser_verbose;
/* Take over a device another driver still owns (status != 0).  Set by
   --force; the bring-up claim check refuses without it. */
extern int vser_force_takeover;

/* virtio-serial-dev.c */
error_t vser_dev_init (struct vser *, const char *override);
/* Claim check after probe, before reset: EBUSY when another driver
   owns the device (status != 0) and --force was not given. */
error_t vser_dev_claim_check (struct vser *);
/* Read cols/rows/max_nr_ports from the size-bounded config window. */
error_t vser_dev_read_config (struct vser *);
/* Post the initial buffer pools, start the consumer thread, and
   (multiport) send DEVICE_READY.  Must follow a successful init. */
error_t vser_dev_start (struct vser *,
                        void (*on_rx) (void *, uint32_t,
                                       const uint8_t *, size_t),
                        void *ctx);
/* Stop the consumer thread (flag + join).  Safe when never started. */
void vser_dev_stop (struct vser *);
/* Uninstall IRQs only; the consumer must already be stopped. */
void vser_dev_quiesce (struct vser *);
/* Wait (bounded) until the control burst settles after DEVICE_READY
   (multiport) or immediately succeeds (non-multiport). */
error_t vser_dev_wait_handshake (struct vser *, int timeout_sec);
/* Guest-open accounting: the first open sends PORT_OPEN(1) (multiport
   only; port 0 is implicitly guest-connected without MULTIPORT),
   the last close sends PORT_OPEN(0). */
error_t vser_dev_port_open (struct vser *, uint32_t port_id);
error_t vser_dev_port_close (struct vser *, uint32_t port_id);
/* Read up to LEN bytes from the port FIFO.  TIMEOUT_SEC < 0 waits
   indefinitely (stop/removal still wake it); 0 is a single
   nonblocking check.  Returns 0 with *NREAD==0 on EOF (port removed
   or driver stopping, drained), EAGAIN on timeout with no data. */
error_t vser_dev_port_read (struct vser *, uint32_t port_id, void *buf,
                            size_t len, int timeout_sec, size_t *nread);
/* Write LEN bytes, chunked over the out pool.  Bytes submitted
   while the host side is closed are still posted (QEMU discards
   them) and counted in discarded_closed.  *WRITTEN always reports
   completed chunks, including on error. */
error_t vser_dev_port_write (struct vser *, uint32_t port_id,
                             const void *data, size_t len,
                             int timeout_sec, size_t *written);
/* Drop queued inbound bytes for a port (TTY_FLUSH read side). */
void vser_dev_port_flush_rx (struct vser *, uint32_t port_id);
/* Resolve a device_open name to a bound port id, or -1: exact
   PORT_NAME first, then synthetic "virtio-serial<N>", then a
   decimal id, then "" (port 0).  Only present, non-removed ports
   resolve (except "" which requires port 0 present). */
int vser_dev_lookup (struct vser *, const char *name);
/* Snapshot port ID into *INFO (by slot == id).  ENODEV if unbound. */
error_t vser_dev_port_info (struct vser *, uint32_t port_id,
                            struct vser_port_info *info);

/* virtio-serial-hurd.c: Mach device semantics layer (one handle per
   device_open).  The serve translator (virtio-serial-serve.c)
   publishes these; the definitions live in virtio-serial-hurd.h so
   this header stays free of Mach device types. */

#endif /* VIRTIO_SERIAL_H */
