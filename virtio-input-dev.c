/* virtio-input protocol engine: modern-transport bring-up, config
   discovery, evt/sts queue setup, and the asynchronous evt
   consumer thread.  See virtio-input.h for the consumption model:
   buffers are posted continuously and completed events arrive
   unsolicited, so a dedicated thread arms EVENT_IDX, waits for
   used entries, decodes/assembles frames, dispatches, and reposts
   consumed buffers (the ring depth is the buffer pool). */

#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#include "virtio-input.h"
#include "virtio-pci-modern.h"

/* ---- config access ------------------------------------------------- */

/* The config selector header is driver-written (the device notifies
   a config change on each write); the payload that follows is the
   device's answer for the selected subsel.  A zero size marks "not
   offered": QEMU zeroes the window for an unknown select/subsels,
   so a miss reads back as all-zero rather than stale data. */

static uint8_t
vinput_cfg_read8 (struct vinput *g, int off)
{
  return (uint8_t) virtio_pci_read_config (&g->pci, off);
}

static void
vinput_cfg_select (struct vinput *g, uint8_t select, uint8_t subsel)
{
  /* Only the first dword carries select/subsel/size/reserved; the
     device reads just those bytes from the write. */
  virtio_pci_write_config (&g->pci, 0,
                           (uint32_t) select | ((uint32_t) subsel << 8));
}

/* Read the payload for SELECT/SUBSEL into OUT (PAYLOAD bytes,
   zero-filled past the published size).  Returns the size byte the
   device published, -1 on an implausible window.  Only SIZE bytes
   are valid: QEMU sizes the device-config window to the largest
   entry's size + 8, so bytes past SIZE in a smaller entry's
   payload are outside the window and read back garbage, which
   must not leak into the caller's bitmaps. */
static int
vinput_cfg_read_payload (struct vinput *g, uint8_t select, uint8_t subsel,
                         uint8_t *out)
{
  uint8_t size;
  int i, n;

  memset (out, 0, VINPUT_CFG_PAYLOAD);
  vinput_cfg_select (g, select, subsel);
  size = vinput_cfg_read8 (g, 2);
  if (size > VINPUT_CFG_PAYLOAD)
    return -1;
  n = size;
  for (i = 0; i < n; i += 4)
    {
      uint32_t v = virtio_pci_read_config (&g->pci, 8 + i);
      int chunk = n - i < 4 ? n - i : 4;

      memcpy (out + i, &v, (size_t) chunk);
    }
  return size;
}

static void
vinput_cfg_read_string (struct vinput *g, uint8_t select, char *out)
{
  uint8_t buf[VINPUT_CFG_PAYLOAD];
  int size = vinput_cfg_read_payload (g, select, 0, buf);

  memset (out, 0, VINPUT_CFG_PAYLOAD + 1);
  if (size < 0)
    return;
  /* The published size bounds the string; QEMU stores the C string
     including its NUL within that many bytes.  Copy only the
     published prefix so trailing garbage in the union cannot leak
     into the name. */
  if (size > VINPUT_CFG_PAYLOAD)
    size = VINPUT_CFG_PAYLOAD;
  memcpy (out, buf, (size_t) size);
  out[VINPUT_CFG_PAYLOAD] = '\0';
}

int
vinput_bitmap_has (const uint8_t *bitmap, unsigned code)
{
  if (code / 8 >= VINPUT_CFG_PAYLOAD)
    return 0;
  return (bitmap[code / 8] >> (code % 8)) & 1;
}

error_t
vinput_dev_read_config (struct vinput *g)
{
  uint8_t buf[VINPUT_CFG_PAYLOAD];
  int size;

  memset (&g->cfg, 0, sizeof g->cfg);

  vinput_cfg_read_string (g, VIRTIO_INPUT_CFG_ID_NAME, g->cfg.name);
  vinput_cfg_read_string (g, VIRTIO_INPUT_CFG_ID_SERIAL, g->cfg.serial);

  size = vinput_cfg_read_payload (g, VIRTIO_INPUT_CFG_ID_DEVIDS, 0, buf);
  if (size >= (int) sizeof (struct vinput_devids))
    {
      struct vinput_devids ids;

      /* Little-endian on the wire, native here (x86_64). */
      memcpy (&ids, buf, sizeof ids);
      g->cfg.ids = ids;
      g->cfg.have_ids = 1;
    }

  vinput_cfg_read_payload (g, VIRTIO_INPUT_CFG_EV_BITS, EV_KEY,
                           g->cfg.ev_key);
  vinput_cfg_read_payload (g, VIRTIO_INPUT_CFG_EV_BITS, EV_REL,
                           g->cfg.ev_rel);
  vinput_cfg_read_payload (g, VIRTIO_INPUT_CFG_EV_BITS, EV_ABS,
                           g->cfg.ev_abs);
  vinput_cfg_read_payload (g, VIRTIO_INPUT_CFG_EV_BITS, EV_LED,
                           g->cfg.ev_led);

  size = vinput_cfg_read_payload (g, VIRTIO_INPUT_CFG_ABS_INFO, ABS_X, buf);
  if (size >= (int) sizeof (struct vinput_absinfo))
    {
      memcpy (&g->cfg.abs_x, buf, sizeof g->cfg.abs_x);
      g->cfg.have_abs_x = 1;
    }
  size = vinput_cfg_read_payload (g, VIRTIO_INPUT_CFG_ABS_INFO, ABS_Y, buf);
  if (size >= (int) sizeof (struct vinput_absinfo))
    {
      memcpy (&g->cfg.abs_y, buf, sizeof g->cfg.abs_y);
      g->cfg.have_abs_y = 1;
    }

  if (vinput_verbose)
    {
      fprintf (stderr,
               "virtio-input: config name=\"%s\" serial=\"%s\" "
               "ids=%04x:%04x:%04x:%04x ev_key=%d ev_rel=%d ev_abs=%d "
               "ev_led=%d abs_x=%d abs_y=%d\n",
               g->cfg.name, g->cfg.serial,
               g->cfg.ids.bustype, g->cfg.ids.vendor,
               g->cfg.ids.product, g->cfg.ids.version,
               vinput_bitmap_has (g->cfg.ev_key, 30 /* KEY_A */),
               vinput_bitmap_has (g->cfg.ev_rel, REL_X),
               vinput_bitmap_has (g->cfg.ev_abs, ABS_X),
               vinput_bitmap_has (g->cfg.ev_led, LED_NUML),
               g->cfg.have_abs_x, g->cfg.have_abs_y);
    }
  return 0;
}

/* ---- evt consumer thread ------------------------------------------- */

/* Post slot IDX's buffer (one event, device-writable). */
static error_t
vinput_post_evt_slot (struct vinput *g, int idx)
{
  struct virtio_buf buf;

  buf.addr = g->evt_pool_phys + idx * sizeof (struct vinput_event);
  buf.len = sizeof (struct vinput_event);
  buf.flags = VIRTQ_DESC_F_WRITE;
  return virtio_queue_post_head (&g->evtq, &buf, 1, &g->evt_head[idx]);
}

/* The used entry's id is the chain head we recorded per slot; map
   it back to the slot index, or -1 for a foreign/corrupt id. */
static int
vinput_slot_of_head (struct vinput *g, uint32_t head)
{
  int i;

  for (i = 0; i < VINPUT_EVT_POOL; i++)
    if (g->evt_posted[i] && g->evt_head[i] == head)
      return i;
  return -1;
}

static void
vinput_dispatch_frame (struct vinput *g, struct vinput_frame *frame)
{
  __atomic_fetch_add (&g->frames_seen, 1, __ATOMIC_RELAXED);
  if (g->on_frame)
    g->on_frame (g->on_frame_ctx, frame);
}

/* Consumer loop: arm EVENT_IDX, wait for progress, drain every
   completion, repost each consumed buffer in the same pass.
   An event joins the current frame until EV_SYN/SYN_REPORT closes
   it; other EV_SYN codes are dropped (no SYN_CONFIG handling in
   the harness).  A bad used id is counted and skipped by the
   queue pop (K1-safe there); an event with an unexpected used
   length is counted and not decoded. */
static void *
vinput_consumer_main (void *arg)
{
  struct vinput *g = arg;
  struct vinput_frame frame;

  frame.nev = 0;
  frame.dropped = 0;

  /* Atomic load: stopping is written by the teardown thread
     (stop_consumer) while this loop runs. */
  while (!__atomic_load_n (&g->stop, __ATOMIC_SEQ_CST))
    {
      struct virtio_used_elem used;
      error_t err;
      uint16_t token;

      /* Arm the used-event threshold before sleeping: with
         EVENT_IDX negotiated the device interrupts only when the
         used index passes the published threshold, and the
         threshold must follow consumption (queue.h discipline:
         arm once at init and the device goes quiet forever). */
      token = virtio_queue_enable_used_cb_prepare (&g->evtq);
      if (!virtio_queue_poll_used (&g->evtq, token))
        {
          err = virtio_queue_wait_progress (&g->evtq, token,
                                            VINPUT_POLL_SEC);
          if (err == ETIMEDOUT)
            continue; /* stop-flag poll interval */
          if (err)
            {
              fprintf (stderr, "virtio-input: evt wait failed: %s\n",
                       strerror (err));
              __atomic_fetch_add (&g->bad_completions, 1,
                                  __ATOMIC_RELAXED);
              __atomic_store_n (&g->consumer_error, 1,
                                __ATOMIC_SEQ_CST);
              break;
            }
        }

      /* Drain pending completions, batched by VINPUT_EVT_BUDGET:
         a saturated device (held key autorepeat flood, stuck
         host) must not spin this thread reposting forever and
         starve the stop-flag poll; after a full-budget pass the
         loop re-arms and rechecks (net's poll discipline). */
      int drained;
      for (drained = 0; drained < VINPUT_EVT_BUDGET; drained++)
        {
          int slot;
          struct vinput_event *ev;

          err = virtio_queue_try_pop_used (&g->evtq, &used);
          if (err == EAGAIN)
            break;
          if (err)
            {
              __atomic_fetch_add (&g->bad_completions, 1,
                                  __ATOMIC_RELAXED);
              break;
            }

          slot = vinput_slot_of_head (g, used.id);
          if (slot < 0)
            {
              __atomic_fetch_add (&g->bad_completions, 1,
                                  __ATOMIC_RELAXED);
              continue;
            }
          g->evt_posted[slot] = 0;
          ev = &g->evt_pool[slot];

          /* Repost immediately: the ring depth is the backpressure
             pool, and a consumed buffer handed straight back keeps
             the device completing while the frame is assembled.
             The event is copied out before the repost so the
             device cannot overwrite it under us. */
          struct vinput_event cur = *ev;
          uint16_t type = cur.type, code = cur.code;
          int32_t value = cur.value;

          if (vinput_post_evt_slot (g, slot) == 0)
            g->evt_posted[slot] = 1;
          else
            __atomic_fetch_add (&g->bad_completions, 1,
                                __ATOMIC_RELAXED);

          if (used.len != sizeof (struct vinput_event))
            {
              __atomic_fetch_add (&g->bad_completions, 1,
                                  __ATOMIC_RELAXED);
              continue;
            }
          __atomic_fetch_add (&g->events_seen, 1, __ATOMIC_RELAXED);

          if (type == EV_SYN && code == SYN_REPORT)
            {
              vinput_dispatch_frame (g, &frame);
              frame.nev = 0;
              frame.dropped = 0;
            }
          else if (type == EV_SYN)
            {
              /* SYN_CONFIG and other sync codes carry no event the
                 harness acts on; the frame continues. */
            }
          else if (frame.nev < VINPUT_FRAME_MAX)
            {
              frame.ev[frame.nev].type = type;
              frame.ev[frame.nev].code = code;
              frame.ev[frame.nev].value = value;
              frame.nev++;
            }
          else
            {
              frame.dropped++;
              __atomic_fetch_add (&g->reports_dropped, 1,
                                  __ATOMIC_RELAXED);
            }
        }
      if (drained == VINPUT_EVT_BUDGET)
        /* Still busy: keep the device quiet while polling so the
           budgeted pass does not miss the stop flag under flood. */
        virtio_queue_disable_used_cb (&g->evtq);
    }

  /* Terminal wait errors already set consumer_error; a stop-driven
     exit is clean.  Frames left partially assembled are dropped
     here: the all-released synthesis in stop_consumer covers the
     pressed-key state, and an unterminated frame has no consumer. */
  return NULL;
}

error_t
vinput_dev_start_consumer (struct vinput *g,
                           void (*on_frame) (void *,
                                             const struct vinput_frame *),
                           void *ctx)
{
  error_t err;

  if (__atomic_load_n (&g->consumer_started, __ATOMIC_SEQ_CST))
    return EBUSY;
  g->on_frame = on_frame;
  g->on_frame_ctx = ctx;
  __atomic_store_n (&g->stop, 0, __ATOMIC_SEQ_CST);
  __atomic_store_n (&g->consumer_error, 0, __ATOMIC_SEQ_CST);

  /* Restart after a stop: slots the dead consumer left posted are
     still device-side valid (the buffers were never unposted), so
     re-posting all of them would double-post.  Only fill the
     slots the consumer had consumed (posted==0); a slot it died
     mid-repost on (posted cleared, post failed) is refilled here.
     The queue was never reset between stop and restart, so the
     avail ring still holds the surviving posts. */
  {
    int i;
    for (i = 0; i < VINPUT_EVT_POOL; i++)
      if (!g->evt_posted[i])
        {
          err = vinput_post_evt_slot (g, i);
          if (err)
            {
              fprintf (stderr, "virtio-input: refilling evt buffer %d: %s\n",
                       i, strerror (err));
              return err;
            }
          g->evt_posted[i] = 1;
        }
  }

  /* First-start fill (the restart refill above already covered a
     stopped consumer; on a fresh device every slot is unposted so
     the refill just ran the same loop).  The fill completes before
     the thread starts, so the thread then owns the posted[]
     bookkeeping alone.  A partial fill on failure leaves the
     posted prefix device-side valid for the caller's teardown
     reset to disarm; evt_posted stays truthful for a retry. */

  err = pthread_create (&g->consumer, NULL, vinput_consumer_main, g);
  if (err)
    {
      /* The pool fill is posted device-side; without a consumer
         nothing drains it.  Clear the bookkeeping so a retry
         starts from a truthful state: the caller's teardown
         reset disarms the queue either way. */
      memset (g->evt_posted, 0, sizeof g->evt_posted);
      return err;
    }
  __atomic_store_n (&g->consumer_started, 1, __ATOMIC_SEQ_CST);
  if (vinput_verbose)
    fprintf (stderr, "virtio-input: evt consumer started (%d buffers)\n",
             VINPUT_EVT_POOL);
  return 0;
}

void
vinput_dev_stop_consumer (struct vinput *g)
{
  struct vinput_frame frame;
  int i;

  /* Exchange-guarded join (mirrors net quiesce): a second stop
     observes 0 and returns instead of joining a dead thread
     (undefined behavior). */
  if (!__atomic_exchange_n (&g->consumer_started, 0,
                            __ATOMIC_SEQ_CST))
    return;
  __atomic_store_n (&g->stop, 1, __ATOMIC_SEQ_CST);
  /* The consumer's wait_progress timeout (VINPUT_POLL_SEC) bounds
     the join latency; there is no driver-owned broadcast to send
     because the queue condvar belongs to the transport. */
  pthread_join (g->consumer, NULL);

  /* IR8: a consumer that died mid-press must not leave keys or
     buttons stuck pressed in the next owner's state.  Synthesize
     an all-released frame: every advertised EV_KEY code (keys and
     buttons share the EV_KEY bitmap) is released.  Codes beyond
     VINPUT_FRAME_MAX cannot fit one frame; the callback compresses
     by state, and the harness only needs the frame to be observed,
     so the synthesis stops at the frame bound rather than
     truncating silently mid-list without a marker: DROPPED counts
     the codes that did not fit. */
  memset (&frame, 0, sizeof frame);
  for (i = 0; i < VINPUT_CFG_PAYLOAD * 8; i++)
    {
      if (!vinput_bitmap_has (g->cfg.ev_key, (unsigned) i))
        continue;
      if (frame.nev < VINPUT_FRAME_MAX)
        {
          frame.ev[frame.nev].type = EV_KEY;
          frame.ev[frame.nev].code = (uint16_t) i;
          frame.ev[frame.nev].value = 0;
          frame.nev++;
        }
      else
        frame.dropped++;
    }
  if (g->on_frame)
    g->on_frame (g->on_frame_ctx, &frame);
}

/* ---- sts queue ----------------------------------------------------- */

error_t
vinput_dev_post_led (struct vinput *g, uint16_t code, int32_t value)
{
  struct virtio_buf buf;
  struct virtio_used_elem used;
  error_t err;

  /* Serialize posters: the buffer and its wait are one transaction.
     Lazily initialized so a caller that never posts LED pays no
     init cost and bring-up stays unchanged. */
  if (!g->sts_lock_init)
    {
      pthread_mutex_init (&g->sts_lock, NULL);
      g->sts_lock_init = 1;
    }
  pthread_mutex_lock (&g->sts_lock);

  /* A previous sts wait timed out with its event still posted: the
     late completion is still in the used ring and would be consumed
     as this post's reply.  Refuse further posts instead of
     corrupting the exchange; the caller fails the process and the
     next claimant's bring-up reset drains the device. */
  if (g->sts_poisoned)
    {
      pthread_mutex_unlock (&g->sts_lock);
      return EIO;
    }

  /* Refuse LED posts the device cannot accept: QEMU's HID status
     handler asserts (ui/input.c leds-mask KEY check) when an LED
     event reaches a handler without INPUT_EVENT_MASK_KEY, i.e.
     any device that does not advertise the LED code. */
  if (!vinput_bitmap_has (g->cfg.ev_led, code))
    {
      pthread_mutex_unlock (&g->sts_lock);
      return ENODEV;
    }

  g->sts_buf->type = EV_LED;
  g->sts_buf->code = code;
  g->sts_buf->value = value;

  buf.addr = g->sts_phys;
  buf.len = sizeof (struct vinput_event);
  buf.flags = 0;

  /* Arm before posting (EVENT_IDX discipline, same as gpu's
     synchronous commands): the threshold must be published before
     the device can complete this post. */
  virtio_queue_enable_used_cb_prepare (&g->stsq);
  err = virtio_queue_post (&g->stsq, &buf, 1);
  if (err)
    {
      pthread_mutex_unlock (&g->sts_lock);
      return err;
    }
  err = virtio_queue_wait_used (&g->stsq, VINPUT_STS_TIMEOUT, &used);
  if (err)
    {
      /* The event is still posted and its reply may still land.
         Poison the queue so no later post consumes that stale
         completion as its own reply (see the guard at entry). */
      g->sts_poisoned = 1;
      pthread_mutex_unlock (&g->sts_lock);
      return err;
    }
  pthread_mutex_unlock (&g->sts_lock);
  if (used.len != sizeof (struct vinput_event))
    return EIO;
  return 0;
}

/* ---- bring-up ------------------------------------------------------ */

static error_t
vinput_dev_bring_up (struct vinput *g, const char *override,
                     const char *const *exclude, int nexclude)
{
  struct virtio_queue *queues[2];
  uint64_t offered, accepted;
  void *pv;
  error_t err;

  g->pci.name = "virtio-input";
  g->pci.device_id = VINPUT_DEVICE_ID;
  g->pci.virtio_id = 18;
  /* virtio-input has no legacy/transitional PCI interface (QEMU
     forces virtio-1), so AUTO must not legacy-probe first: that
     probe enables I/O space on candidates and can claim a same-ID
     device at another slot before falling through.  Resolve AUTO
     to MODERN here; an explicit --transport=legacy still goes
     through the legacy probe and fails ENODEV at the modern-only
     check below. */
  g->pci.transport_mode = virtio_transport_mode_resolve (NULL);
  if (g->pci.transport_mode == VIRTIO_TRANSPORT_AUTO)
    g->pci.transport_mode = VIRTIO_TRANSPORT_MODERN;

  /* Probe + single-owner claim, skipping owned devices: a non-zero
     device status means another driver owns the device (or one died
     holding it).  Resetting there would hijack a live consumer, so
     without --force the owned slot is excluded and the next free
     virtio-input is tried (keyboard+mouse guests bind one device
     per process); EBUSY surfaces only when no free device remains,
     or immediately when --device pins one slot.  Checked after
     probe (registers mapped) and before reset (device state
     untouched on skip). */
  {
    char owned_slots[8][32];
    const char *ex[72];
    int nex = 0, attempts = 0, k;

    for (k = 0; k < nexclude && nex < 64; k++)
      ex[nex++] = exclude[k];

    for (;;)
      {
        err = virtio_pci_probe_transport_ex (&g->pci, override, ex, nex,
                                             g->pci.transport_mode);
        if (err)
          return err;
        /* virtio-input is modern-only: a legacy bind can only mean
           the forced --transport=legacy path matched a transitional
           ID that does not exist for this device.  Fail loudly
           instead of driving BAR0 I/O registers that are not
           there. */
        if (g->pci.transport != VIRTIO_TRANSPORT_KIND_MODERN)
          {
            fprintf (stderr, "virtio-input: device bound to legacy "
                     "transport; virtio-input requires modern virtio-pci\n");
            return ENODEV;
          }

        err = vinput_dev_claim_check (g);
        if (!err)
          break;
        if (err != EBUSY || vinput_force_takeover || override
            || attempts >= 7)
          return err;

        /* Owned: record the slot, drop this probe's mappings,
           retry excluding it.  Unmapping mirrors modern_claim's
           rollback (exact lengths from the probe); the owned
           device itself was never reset, so its owner is
           undisturbed. */
        snprintf (owned_slots[attempts], sizeof owned_slots[attempts],
                  "%04x:%02x:%02x.%x",
                  g->pci.dev->domain, g->pci.dev->bus, g->pci.dev->dev,
                  g->pci.dev->func);
        ex[nex++] = owned_slots[attempts];
        attempts++;
        if (g->pci.modern_device_cfg)
          pci_device_unmap_range (g->pci.dev,
                                  (void *) g->pci.modern_device_cfg,
                                  g->pci.modern_device_cfg_len);
        if (g->pci.modern_isr)
          pci_device_unmap_range (g->pci.dev,
                                  (void *) g->pci.modern_isr,
                                  g->pci.modern_isr_len);
        if (g->pci.modern_notify)
          pci_device_unmap_range (g->pci.dev,
                                  (void *) g->pci.modern_notify,
                                  g->pci.modern_notify_len);
        if (g->pci.modern_common)
          pci_device_unmap_range (g->pci.dev,
                                  (void *) g->pci.modern_common,
                                  g->pci.modern_common_len);
        g->pci.probed = 0;
        g->pci.dev = NULL;
        g->pci.modern_common = g->pci.modern_notify = NULL;
        g->pci.modern_isr = g->pci.modern_device_cfg = NULL;
        fprintf (stderr, "virtio-input: %s owned, trying next device\n",
                 owned_slots[attempts - 1]);
      }
  }

  virtio_pci_reset (&g->pci);
  virtio_pci_set_driver (&g->pci);

  offered = virtio_pci_read_host_features64 (&g->pci);
  /* VIRTIO_F_VERSION_1 (bit 32) is mandatory in modern mode and
     must be negotiated explicitly (see gpu bring-up).  Accept
     EVENT_IDX (bit 29) from the offer when present; virtio-input
     advertises no device-specific feature bits QEMU requires.
     The selector-based config read below must happen after
     FEATURES_OK: the config window is driver-state-gated. */
  if (!(offered & VIRTIO_F_VERSION_1))
    {
      fprintf (stderr, "virtio-input: VIRTIO_F_VERSION_1 not offered "
               "(host features 0x%llx)\n",
               (unsigned long long) offered);
      return ENODEV;
    }
  accepted = VIRTIO_F_VERSION_1;
  if (offered & (1ull << 29))
    accepted |= (1ull << 29);
  virtio_pci_set_guest_features64 (&g->pci, accepted);
  fprintf (stderr, "virtio-input: offered features 0x%llx, accepted 0x%llx\n",
           (unsigned long long) offered, (unsigned long long) accepted);

  err = virtio_pci_features_ok (&g->pci);
  if (err)
    return err;

  err = virtio_queue_setup (&g->pci, &g->evtq, VINPUT_VQ_EVT);
  if (err)
    return err;
  err = virtio_queue_setup (&g->pci, &g->stsq, VINPUT_VQ_STS);
  if (err)
    {
      /* evtq is programmed device-side (modern queue_enable); a
         bare return leaves it armed for a device with no consumer.
         Reset here (the init wrapper resets again on any failure,
         which is harmless) so no half-setup queue outlives the
         failed bring-up. */
      virtio_pci_reset (&g->pci);
      return err;
    }
  /* EVENT_IDX moderation on both queues when negotiated: evt is
     consumed by the consumer thread (arm-before-every-wait), sts
     posts are synchronous (arm-before-post). */
  virtio_queue_set_event_idx (&g->evtq, (accepted >> 29) & 1);
  virtio_queue_set_event_idx (&g->stsq, (accepted >> 29) & 1);

  /* DMA buffers: one contiguous evt pool plus the single sts
     event.  Never freed (see the lifetime note in the header):
     the device is quiesced before the task exits, which is what
     makes the leak-by-design safe. */
  err = virtio_dma_alloc (&g->pci,
                          VINPUT_EVT_POOL * sizeof (struct vinput_event),
                          &pv, &g->evt_pool_phys);
  if (err)
    return err;
  g->evt_pool = pv;
  memset (g->evt_pool, 0,
          VINPUT_EVT_POOL * sizeof (struct vinput_event));
  err = virtio_dma_alloc (&g->pci, sizeof (struct vinput_event),
                          &pv, &g->sts_phys);
  if (err)
    return err;
  g->sts_buf = pv;

  err = virtio_pci_driver_ok (&g->pci);
  if (err)
    return err;

  /* The handshake itself may raise interrupts; ack whatever
     arrived before installing the handler so no stale wakeup
     leaks into the first wait. */
  virtio_pci_read_isr (&g->pci);

  queues[0] = &g->evtq;
  queues[1] = &g->stsq;
  return virtio_irq_install (&g->irq, &g->pci, queues, 2);
}

error_t
vinput_dev_claim_check (struct vinput *g)
{
  uint8_t status = virtio_pci_read_status (&g->pci);

  if (status == 0)
    return 0;
  if (!vinput_force_takeover)
    {
      fprintf (stderr, "virtio-input: %04x:%02x:%02x.%x is already in use "
               "(device status 0x%x); only one driver may own a virtio "
               "device\n  (a driver that died leaves the device in this "
               "state; take it over with --force)\n",
               g->pci.dev->domain, g->pci.dev->bus, g->pci.dev->dev,
               g->pci.dev->func, status);
      return EBUSY;
    }
  fprintf (stderr, "virtio-input: taking over %04x:%02x:%02x.%x "
           "(device status 0x%x)\n",
           g->pci.dev->domain, g->pci.dev->bus, g->pci.dev->dev,
           g->pci.dev->func, status);
  return 0;
}

error_t
vinput_dev_init (struct vinput *g, const char *override)
{
  return vinput_dev_init_ex (g, override, NULL, 0);
}

error_t
vinput_dev_init_ex (struct vinput *g, const char *override,
                    const char *const *exclude, int nexclude)
{
  error_t err = vinput_dev_bring_up (g, override, exclude, nexclude);

  if (err)
    /* A failed bring-up must not leave the device configured; the
       reset disarms the queues before the DMA buffers go away with
       the dying task (same rule as gpu/blk/net). */
    virtio_pci_reset (&g->pci);
  return err;
}

void
vinput_dev_quiesce (struct vinput *g)
{
  virtio_irq_uninstall (&g->irq);
}
