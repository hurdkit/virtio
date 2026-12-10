#ifndef VIRTIO_INPUT_H
#define VIRTIO_INPUT_H

/* virtio-input (device 18) driver for GNU/Hurd (plan
   stuff/virtio_input_plan.md).
 *
 * Phase 1 harness: modern-transport bring-up, config discovery
   (name/serial/devids + EV_BITS/ABS_INFO bitmaps), evt/sts queue
   setup, and an asynchronous evt consumer thread that decodes
   EV_KEY/EV_REL/EV_ABS events into EV_SYN-terminated frames and
   logs them.  There is no guest delivery yet (that is the Phase 2
   console-client module); this stage proves probe, config,
   asynchronous consumption and backpressure in the VM.
 *
 * The transport is modern-only: virtio-input-pci forces virtio 1 in
   QEMU, so --transport=legacy fails at probe with ENODEV and
   --transport=auto binds modern without a legacy probe attempt
   (mirrors virtio-gpu).
 *
 * Event consumption is asynchronous, unlike gpu's synchronous
   commands: evt buffers are posted continuously, completed events
   arrive unsolicited, and the consumer thread reposts each consumed
   buffer.  The ring depth is the buffer pool: when the consumer
   stalls the device simply stops completing (QEMU queues the
   report host-side and drops it only if the ring stays full), so
   nothing is lost silently.  fini stops the thread before the
   device is reset, and an all-released (VEOF) frame is synthesized
   on removal so a died-mid-press consumer cannot leave keys stuck
   pressed in the next owner (plan IR8).
 *
 * Status queue: the driver posts EV_LED events for lock-key state
   (Phase 1 posts the initial all-off state once, proving the
   queue round-trips; the map layer owns LED generation from
   Phase 2 on).  QEMU's sts handler consumes posts and notifies;
   an idle sts queue is tolerated either way (plan S2/IR5).
 *
 * DMA lifetime (mirrors gpu/blk/net): queue regions and the evt
   buffers are allocated with virtio_dma_alloc
   (vm_allocate_contiguous) and are deliberately never freed by
   this driver.  They are reclaimed by the kernel at task exit,
   after the device has been quiesced by fini/teardown.  Freeing
   them while the device could still DMA would let it write into
   freed/reused pages; stop-consumer-before-quiesce ordering makes
   the leak-by-design safe. */

#include <stdint.h>
#include <stddef.h>
#include <pthread.h>

#include "virtio-pci.h"
#include "virtio-queue.h"

/* Config select values (virtio_input.h). */
#define VIRTIO_INPUT_CFG_UNSET       0x00
#define VIRTIO_INPUT_CFG_ID_NAME     0x01
#define VIRTIO_INPUT_CFG_ID_SERIAL   0x02
#define VIRTIO_INPUT_CFG_ID_DEVIDS   0x03
#define VIRTIO_INPUT_CFG_PROP_BITS   0x10
#define VIRTIO_INPUT_CFG_EV_BITS     0x11
#define VIRTIO_INPUT_CFG_ABS_INFO    0x12

/* Event types / codes the harness decodes (linux/input-event-codes.h).
   Only the values the MVP names are defined; expanding the decode
   table means adding the code and its consumer, not just the define. */
#define EV_SYN        0x00
#define EV_KEY        0x01
#define EV_REL        0x02
#define EV_ABS        0x03
#define EV_LED        0x11

#define SYN_REPORT    0
#define SYN_CONFIG    1

#define REL_X         0x00
#define REL_Y         0x01
#define REL_WHEEL     0x08

#define ABS_X         0x00
#define ABS_Y         0x01

#define BTN_LEFT      0x110
#define BTN_RIGHT     0x111
#define BTN_MIDDLE    0x112

#define LED_NUML      0x00
#define LED_CAPSL     0x01
#define LED_SCROLLL   0x02

/* PCI device 0x1af4:0x1052 (virtio device ID 18, modern only). */
#define VINPUT_DEVICE_ID 0x1052

/* Queue roles: QEMU realizes evt at 0 (device->driver events) and
   sts at 1 (driver->device status), 64 entries each. */
#define VINPUT_VQ_EVT 0
#define VINPUT_VQ_STS 1

/* Number of evt buffers kept posted.  The queue is 64 deep; a
   16-buffer pool leaves the device room to complete a report batch
   while the consumer wakes, and bounds the DMA footprint.  The
   pool is a compile-time constant because the buffers are one
   contiguous allocation indexed by slot. */
#define VINPUT_EVT_POOL 16

/* Interrupt-wait tick for the harness hold/selftest loops.  The
   200 ms quantum bounds signal-response latency while keeping CPU
   wakeups negligible (mirrors the gpu harness hold loop). */
#define VINPUT_TICK_MS 200

/* Bounded wait for the sts completion (the fallback for a lost
   interrupt, not the normal path). */
#define VINPUT_STS_TIMEOUT 5

/* Upper bound on completions drained per consumer pass before
   re-arming interrupts (mirrors net's VNET_RX_POLL_BUDGET): a
   saturated device must not starve the stop-flag poll, and the
   re-arm after a budgeted pass keeps the wakeup discipline. */
#define VINPUT_EVT_BUDGET 64

/* Consumer wakeup poll interval: the wait_progress timeout that
   bounds stop latency when no interrupt arrives. */
#define VINPUT_POLL_SEC 1

/* Config payload (struct virtio_input_config): the selector header
   is driver-written, the payload is device-written.  136 bytes
   total; the union is 128 bytes so a full bitmap fits. */
#define VINPUT_CFG_SIZE 136
#define VINPUT_CFG_PAYLOAD 128

struct vinput_absinfo
{
  int32_t min, max, fuzz, flat, res;
};

struct vinput_devids
{
  uint16_t bustype, vendor, product, version;
};

/* One decoded report frame: the events between SYN_REPORTs,
   assembled by the consumer thread and handed to the callback.
   ARR holds at most VINPUT_FRAME_MAX events; excess events in an
   over-long frame are counted (dropped_events) but not stored, so
   a pathological device cannot overflow the frame. */
#define VINPUT_FRAME_MAX 32

struct vinput_event
{
  uint16_t type, code;
  int32_t value;
};

struct vinput_frame
{
  struct vinput_event ev[VINPUT_FRAME_MAX];
  int nev;
  int dropped;
};

/* Discovered device configuration, filled by
   vinput_dev_read_config at bring-up.  NAME/SERIAL are NUL-terminated
   copies of the device strings (bounded by the 128-byte payload).
   EV_* bitmaps hold only the published prefix (size-bounded, zero
   past it): bytes past a bitmap's size in the config window are
   outside the device's published entry and must never be read as
   advertised codes. */
struct vinput_cfg
{
  char name[VINPUT_CFG_PAYLOAD + 1];
  char serial[VINPUT_CFG_PAYLOAD + 1];
  struct vinput_devids ids;
  int have_ids;
  /* EV_BITS bitmaps, 128 bytes = 1024 bits each: covers every code
     QEMU advertises (KEY_REPLY is 0xf1-ish, BTN codes to 0x173). */
  uint8_t ev_key[VINPUT_CFG_PAYLOAD];
  uint8_t ev_rel[VINPUT_CFG_PAYLOAD];
  uint8_t ev_abs[VINPUT_CFG_PAYLOAD];
  uint8_t ev_led[VINPUT_CFG_PAYLOAD];
  struct vinput_absinfo abs_x, abs_y;
  int have_abs_x, have_abs_y;
};

struct vinput {
  struct virtio_pci_dev pci;
  struct virtio_queue evtq;
  struct virtio_queue stsq;
  struct virtio_irq irq;

  struct vinput_cfg cfg;

  /* evt buffer pool: EVT_POOL single-event buffers in one contiguous
     DMA allocation, indexed by slot.  EVT_POSTED is consumer-private:
     only the consumer thread posts/pops (plus the initial fill
     before the thread starts), so no lock is needed. */
  struct vinput_event *evt_pool;
  uint64_t evt_pool_phys;
  uint16_t evt_head[VINPUT_EVT_POOL]; /* posted chain head per slot */
  int evt_posted[VINPUT_EVT_POOL];

  /* sts buffer: one event in flight at a time, posted synchronously
     and awaited (the LED path has no consumer thread).  STS_LOCK
     serializes concurrent posts (Phase 2 map layer posts from the
     consumer callback's thread while a teardown post may run on
     another): without it two posters interleave buffer writes and
     consume each other's completions.  Poison is read under it. */
  struct vinput_event *sts_buf;
  uint64_t sts_phys;
  pthread_mutex_t sts_lock;
  int sts_lock_init;
  /* Set when an sts wait timed out with the event still posted: the
     late completion would be consumed as the next post's reply, so
     the queue is poisoned and further posts refuse (EIO), mirroring
     gpu controlq poisoning.  The caller fails the process; the next
     claimant's bring-up reset drains the device. */
  int sts_poisoned;

  /* Consumer thread state.  STOP is written by the teardown thread
     and read by the consumer with seq-cst atomics (mirrors net's
     rx stop flag: plain volatile is not a cross-thread ordering
     guarantee); the wait_progress timeout bounds the latency
     (plan: flag + wakeup before quiesce; the 1 s poll is the
     wakeup here because the queue condvar has no driver-owned
     broadcast of its own).  CONSUMER_STARTED is exchanged at stop
     so a second stop cannot re-join a dead thread. */
  pthread_t consumer;
  int consumer_started;
  int stop;
  /* Set by the consumer on exit path taken via a wait error (not
     stop): the harness checks it after join so a dead consumer
     fails the selftest instead of reporting a clean idle window. */
  int consumer_error;

  /* Frame callback: invoked by the consumer thread with one
     assembled frame (consumer-owned storage, valid only during the
     call).  NULL means count-only.  The callback runs on the
     consumer thread (and, for the stop synthesis, on the teardown
     thread after join): it must not block indefinitely or call
     back into the queue, or it stalls consumption / join. */
  void (*on_frame) (void *ctx, const struct vinput_frame *frame);
  void *on_frame_ctx;

  /* Counters, incremented by the consumer thread (relaxed atomics:
     the harness reads them for the summary line only). */
  unsigned long events_seen;
  unsigned long frames_seen;
  unsigned long reports_dropped; /* events beyond VINPUT_FRAME_MAX */
  unsigned long bad_completions;
};

extern int vinput_verbose;
/* Take over a device another driver still owns (status != 0).  Set by
   --force; the bring-up claim check refuses without it, mirroring
   the gpu/9p single-owner rule. */
extern int vinput_force_takeover;

/* virtio-input-dev.c */
error_t vinput_dev_init (struct vinput *, const char *override);
/* Same bring-up, additionally skipping PCI slots in EXCLUDE
   ("0000:00:05.0" strings): with a keyboard and a mouse in one
   guest, a second process binds the next free input device instead
   of colliding with the first (mirrors virtio-gpu/blk). */
error_t vinput_dev_init_ex (struct vinput *, const char *override,
                            const char *const *exclude, int nexclude);
/* Claim check after probe, before reset: EBUSY when another driver
   owns the device (status != 0) and --force was not given. */
error_t vinput_dev_claim_check (struct vinput *);
/* Whether CODE is advertised in the EV_BITS bitmap BITMAP (the
   discovery walk's answer for one code).  Shared with the front
   end so class dispatch and the LED class-gate test the same
   size-bounded bitmaps the engine filled. */
int vinput_bitmap_has (const uint8_t *bitmap, unsigned code);
/* Read subselectors and EV_BITS/ABS_INFO into g->cfg.  Must be
   called after the handshake, before the consumer starts. */
error_t vinput_dev_read_config (struct vinput *);
/* Post the initial evt pool and start the consumer thread.  The
   callback receives each assembled frame. */
error_t vinput_dev_start_consumer (struct vinput *,
                                   void (*on_frame) (void *,
                                                     const struct vinput_frame *),
                                   void *ctx);
/* Stop the consumer thread (flag + join) and synthesize an
   all-released frame through the callback before returning, so
   no key/button is left pressed in the callback's state (IR8).
   Safe when the consumer never started. */
void vinput_dev_stop_consumer (struct vinput *);
/* Post one EV_LED status event and await its sts completion. */
error_t vinput_dev_post_led (struct vinput *, uint16_t code, int32_t value);
/* Uninstall IRQs only (device reset is the bring-up failure path's
   job, mirroring gpu).  The consumer must already be stopped.
   Idempotent via the transport's handler guard. */
void vinput_dev_quiesce (struct vinput *);

#endif /* VIRTIO_INPUT_H */
