/* virtio-gpu protocol engine: modern-transport bring-up, controlq
   command submission, and the 2D resource/scanout lifecycle.
   See virtio-gpu.h for the command/response discipline: strictly
   synchronous, one command in flight, response validated before use. */

#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#include "virtio-gpu.h"
#include "virtio-pci-modern.h"

/* Request buffer: the largest request is RESOURCE_ATTACH_BACKING with
   its mem entries (nr_entries=1 here, but size for the single-entry
   case with headroom).  Response buffer: the largest response is
   RESP_OK_DISPLAY_INFO with VIRTIO_GPU_MAX_SCANOUTS (16) pmodes. */
#define VGPU_REQ_BYTES 4096
#define VGPU_MAX_SCANOUTS 16
#define VGPU_RESP_BYTES (sizeof (struct virtio_gpu_ctrl_hdr) \
                         + VGPU_MAX_SCANOUTS * (4 * sizeof (uint32_t) \
                                                + 2 * sizeof (uint32_t)))

/* Wire structs for the MVP command set (virtio_gpu.h).  Built natively:
   x86_64 is little-endian and so is the wire. */
struct vgpu_req_create_2d
{
  struct virtio_gpu_ctrl_hdr hdr;
  uint32_t resource_id, format, width, height;
};

struct vgpu_req_set_scanout
{
  struct virtio_gpu_ctrl_hdr hdr;
  struct virtio_gpu_rect r;
  uint32_t scanout_id, resource_id;
};

struct vgpu_req_flush
{
  struct virtio_gpu_ctrl_hdr hdr;
  struct virtio_gpu_rect r;
  uint32_t resource_id, padding;
};

struct vgpu_req_transfer
{
  struct virtio_gpu_ctrl_hdr hdr;
  struct virtio_gpu_rect r;
  uint64_t offset;
  uint32_t resource_id, padding;
};

struct vgpu_req_attach
{
  struct virtio_gpu_ctrl_hdr hdr;
  uint32_t resource_id, nr_entries;
  struct virtio_gpu_mem_entry entries[1];
};

struct vgpu_req_id_only
{
  struct virtio_gpu_ctrl_hdr hdr;
  uint32_t resource_id, padding;
};

struct vgpu_resp_display_info
{
  struct virtio_gpu_ctrl_hdr hdr;
  struct
  {
    struct virtio_gpu_rect r;
    uint32_t enabled, flags;
  } pmodes[VGPU_MAX_SCANOUTS];
};

static const char *
vgpu_resp_err_name (uint32_t type)
{
  switch (type)
    {
    case VIRTIO_GPU_RESP_ERR_UNSPEC: return "RESP_ERR_UNSPEC";
    case VIRTIO_GPU_RESP_ERR_OUT_OF_MEMORY: return "RESP_ERR_OUT_OF_MEMORY";
    case VIRTIO_GPU_RESP_ERR_INVALID_SCANOUT_ID:
      return "RESP_ERR_INVALID_SCANOUT_ID";
    case VIRTIO_GPU_RESP_ERR_INVALID_RESOURCE_ID:
      return "RESP_ERR_INVALID_RESOURCE_ID";
    case VIRTIO_GPU_RESP_ERR_INVALID_PARAMETER:
      return "RESP_ERR_INVALID_PARAMETER";
    default: return "RESP_ERR_UNKNOWN";
    }
}

/* Submit one controlq command and await its response into G->RESP
   (which must hold at least RESP_LEN bytes).  EXPECT_TYPE is the OK
   response type for this command; RESP_OK_NODATA is also accepted for
   the no-data commands.  Validates the used length covers the response
   header before reading the type, and treats any RESP_ERR_* as a
   failure with the command named.  Synchronous: the caller owns the
   buffers until this returns. */
static error_t
vgpu_ctrl_cmd (struct vgpu *g, uint32_t cmd_type, size_t req_len,
               uint16_t expect_type, size_t resp_len)
{
  struct virtio_buf bufs[2];
  struct virtio_used_elem used;
  struct virtio_gpu_ctrl_hdr *rh = g->resp;
  error_t err;

  /* A previous wait timed out with its chain still posted: the late
     completion is still in the used ring and would be consumed as
     this command's reply.  Refuse further commands instead of
     corrupting the exchange; the caller fails the process and the
     next claimant's bring-up reset drains the device. */
  if (g->queue_poisoned)
    return EIO;

  bufs[0].addr = g->req_phys;
  bufs[0].len = (uint32_t) req_len;
  bufs[0].flags = 0;
  bufs[1].addr = g->resp_phys;
  bufs[1].len = (uint32_t) resp_len;
  bufs[1].flags = VIRTQ_DESC_F_WRITE;

  memset (g->resp, 0, resp_len);
  /* Arm the used-event threshold before posting: with EVENT_IDX
     negotiated the device interrupts only when the used index passes
     the published threshold, so a sleeper must re-arm after its own
     drain and before it sleeps (queue.h discipline).  Arming here also
     covers the first post after the init-time arm expired on the
     previous completion.  The post+kick follows in the same call, so
     the arm is published before the device can complete this command. */
  virtio_queue_enable_used_cb_prepare (&g->ctrlq);
  err = virtio_queue_post (&g->ctrlq, bufs, 2);
  if (err)
    return err;
  err = virtio_queue_wait_used (&g->ctrlq, VGPU_TIMEOUT, &used);
  if (err)
    {
      /* The chain is still posted and the reply may still land.  Mark
         the queue poisoned so no later command consumes that stale
         completion as its own reply (see the guard at entry). */
      g->queue_poisoned = 1;
      fprintf (stderr, "virtio-gpu: cmd 0x%x wait failed: %s "
               "(queue poisoned, failing closed)\n",
               cmd_type, strerror (err));
      return err;
    }
  if (used.len < sizeof (struct virtio_gpu_ctrl_hdr))
    {
      fprintf (stderr, "virtio-gpu: cmd 0x%x short response len %u\n",
               cmd_type, used.len);
      return EIO;
    }
  if (rh->type != expect_type && rh->type != VIRTIO_GPU_RESP_OK_NODATA)
    {
      fprintf (stderr, "virtio-gpu: cmd 0x%x failed: %s (0x%x)\n",
               cmd_type, vgpu_resp_err_name (rh->type), rh->type);
      return EIO;
    }
  if (vgpu_verbose)
    fprintf (stderr, "virtio-gpu: cmd 0x%x ok (resp 0x%x, len %u)\n",
             cmd_type, rh->type, used.len);
  return 0;
}

/* Zero the request header for a non-fenced MVP command.  fence_id and
   ctx_id stay 0: the device answers synchronously and we await every
   response before the next post, so there is nothing to fence. */
static void
vgpu_req_hdr (struct vgpu *g, uint32_t type)
{
  memset (g->req, 0, VGPU_REQ_BYTES);
  ((struct virtio_gpu_ctrl_hdr *) g->req)->type = type;
}

/* Read and acknowledge pending device events.  A DISPLAY event means
   the scanout mode may have changed; this MVP has no reconfiguration
   path (the backing allocation is sized once), so it logs the event
   and acknowledges it rather than silently ignoring a mode change it
   cannot honor.  Called at bring-up completion and before each
   display-info query, so a queued event is never silently dropped. */
static void
vgpu_ack_events (struct vgpu *g)
{
  uint32_t events = virtio_pci_read_config (&g->pci, VGPU_CFG_EVENTS_READ);

  if (!events)
    return;
  virtio_pci_write_config (&g->pci, VGPU_CFG_EVENTS_CLEAR, events);
  if (events & VIRTIO_GPU_EVENT_DISPLAY)
    fprintf (stderr, "virtio-gpu: display event 0x%x acknowledged "
             "(mode reconfiguration not supported in MVP)\n", events);
  else if (vgpu_verbose)
    fprintf (stderr, "virtio-gpu: event 0x%x acknowledged\n", events);
}

error_t
vgpu_dev_get_display_info (struct vgpu *g)
{
  struct vgpu_resp_display_info *dpy = g->resp;
  uint32_t i;
  error_t err;

  /* Ack any event raised since bring-up (e.g. a mode change) before
     querying, so the display info read below is the freshest state
     and the event is not left pending to mislead the next run.  The
     MVP cannot reconfigure a live backing store, so a mode change is
     logged by the ack helper and the (possibly stale) size is kept. */
  vgpu_ack_events (g);

  vgpu_req_hdr (g, VIRTIO_GPU_CMD_GET_DISPLAY_INFO);
  err = vgpu_ctrl_cmd (g, VIRTIO_GPU_CMD_GET_DISPLAY_INFO,
                       sizeof (struct virtio_gpu_ctrl_hdr),
                       VIRTIO_GPU_RESP_OK_DISPLAY_INFO,
                       sizeof (struct vgpu_resp_display_info));
  if (err)
    return err;

  g->num_scanouts = virtio_pci_read_config (&g->pci, VGPU_CFG_NUM_SCANOUTS);
  if (g->num_scanouts == 0 || g->num_scanouts > VGPU_MAX_SCANOUTS)
    {
      fprintf (stderr, "virtio-gpu: implausible num_scanouts %u\n",
               g->num_scanouts);
      return EIO;
    }

  /* First enabled non-zero scanout wins (plan 4.3).  A scanout that is
     present but disabled, or with a zero dimension, is not a target we
     can render into; with none enabled there is nothing sensible to
     guess, so fail loudly (the event path can retry later). */
  for (i = 0; i < g->num_scanouts; i++)
    {
      if (dpy->pmodes[i].enabled && dpy->pmodes[i].r.width > 0
          && dpy->pmodes[i].r.height > 0)
        {
          g->scanout_id = i;
          g->width = dpy->pmodes[i].r.width;
          g->height = dpy->pmodes[i].r.height;
          g->stride = g->width * 4;
          fprintf (stderr, "virtio-gpu: scanout %u: %ux%u enabled\n",
                   i, g->width, g->height);
          return 0;
        }
    }
  fprintf (stderr, "virtio-gpu: no enabled scanout in display info\n");
  return ENODEV;
}

static uint32_t
vgpu_bpp_bytes (uint32_t format)
{
  switch (format)
    {
    case VIRTIO_GPU_FORMAT_B8G8R8A8_UNORM:
    case VIRTIO_GPU_FORMAT_B8G8R8X8_UNORM:
    case VIRTIO_GPU_FORMAT_A8R8G8B8_UNORM:
    case VIRTIO_GPU_FORMAT_X8R8G8B8_UNORM:
      return 4;
    default:
      return 0;
    }
}

/* Create the framebuffer resource, attach the backing store, and bind
   it to the selected scanout.  Order matters (plan 4.4): the backing
   must be attached before set_scanout can succeed on a resource the
   device will scan out, and the allocation is made only once the
   display size is known so its extent is exact. */
error_t
vgpu_dev_scanout_setup (struct vgpu *g)
{
  struct vgpu_req_create_2d *c2d = g->req;
  struct vgpu_req_attach *ab = g->req;
  struct vgpu_req_set_scanout *ss = g->req;
  void *pv;
  uint64_t bytes;
  error_t err;

  /* Single-call contract: bring-up calls this once.  A second call
     would leak the first backing allocation (DMA is never freed by
     design, see virtio-gpu.h) and recreate the resource under the
     device.  Refuse loudly instead. */
  if (g->fb || g->resource_created)
    return EBUSY;

  if (vgpu_bpp_bytes (g->format) == 0)
    {
      fprintf (stderr, "virtio-gpu: unsupported format %u\n", g->format);
      return EINVAL;
    }
  g->stride = g->width * vgpu_bpp_bytes (g->format);
  bytes = (uint64_t) g->stride * g->height;
  if (bytes == 0 || bytes > VGPU_MAX_FRAME_BYTES)
    {
      fprintf (stderr, "virtio-gpu: frame size %llu implausible\n",
               (unsigned long long) bytes);
      return EINVAL;
    }
  g->fb_bytes = (size_t) bytes;

  /* Backing: one contiguous DMA region, one mem entry.  Kept allocated
     and attached for the device lifetime; pixels are written by the
     driver between transfer commands, so no detach is ever needed
     while the resource is live. */
  err = virtio_dma_alloc (&g->pci, g->fb_bytes, &pv, &g->fb_phys);
  if (err)
    return err;
  g->fb = pv;
  memset (g->fb, 0, g->fb_bytes);

  vgpu_req_hdr (g, VIRTIO_GPU_CMD_RESOURCE_CREATE_2D);
  c2d->resource_id = VGPU_RESOURCE_ID;
  c2d->format = g->format;
  c2d->width = g->width;
  c2d->height = g->height;
  err = vgpu_ctrl_cmd (g, VIRTIO_GPU_CMD_RESOURCE_CREATE_2D,
                       sizeof *c2d, VIRTIO_GPU_RESP_OK_NODATA,
                       sizeof (struct virtio_gpu_ctrl_hdr));
  if (err)
    return err;
  g->resource_created = 1;

  vgpu_req_hdr (g, VIRTIO_GPU_CMD_RESOURCE_ATTACH_BACKING);
  ab->resource_id = VGPU_RESOURCE_ID;
  ab->nr_entries = 1;
  ab->entries[0].addr = g->fb_phys;
  ab->entries[0].length = (uint32_t) g->fb_bytes;
  ab->entries[0].padding = 0;
  err = vgpu_ctrl_cmd (g, VIRTIO_GPU_CMD_RESOURCE_ATTACH_BACKING,
                       sizeof *ab, VIRTIO_GPU_RESP_OK_NODATA,
                       sizeof (struct virtio_gpu_ctrl_hdr));
  if (err)
    return err;
  g->backing_attached = 1;

  vgpu_req_hdr (g, VIRTIO_GPU_CMD_SET_SCANOUT);
  ss->r.x = 0;
  ss->r.y = 0;
  ss->r.width = g->width;
  ss->r.height = g->height;
  ss->scanout_id = g->scanout_id;
  ss->resource_id = VGPU_RESOURCE_ID;
  err = vgpu_ctrl_cmd (g, VIRTIO_GPU_CMD_SET_SCANOUT,
                       sizeof *ss, VIRTIO_GPU_RESP_OK_NODATA,
                       sizeof (struct virtio_gpu_ctrl_hdr));
  if (err)
    return err;
  g->scanout_set = 1;
  return 0;
}

/* Full-frame present (harness selftest): the conservative default.
   Copies the whole frame to the device image, then flushes. */
error_t
vgpu_dev_present (struct vgpu *g)
{
  struct virtio_gpu_rect full;

  full.x = 0;
  full.y = 0;
  full.width = g->width;
  full.height = g->height;
  return vgpu_dev_present_rect (g, &full);
}

/* Present RECT only: transfer + flush of that region.  The transfer
   offset is row*stride + col*bpp (tightly packed backing, plan 4.4);
   QEMU reads the rect rows out of the backing iov at that offset.
   Rects outside the resource are rejected before touching the device
   (QEMU would error them anyway, but a clean local EINVAL keeps a
   caller bug from looking like a device failure). */
error_t
vgpu_dev_present_rect (struct vgpu *g, const struct virtio_gpu_rect *rect)
{
  struct vgpu_req_transfer *t2d = g->req;
  struct vgpu_req_flush *rf = g->req;
  uint64_t offset;
  error_t err;

  if (!g->scanout_set)
    return EIO;
  if (rect->width == 0 || rect->height == 0
      || (uint64_t) rect->x + rect->width > g->width
      || (uint64_t) rect->y + rect->height > g->height)
    return EINVAL;
  /* Backing is tightly packed (stride == width*bpp for the MVP
     formats); the sub-rect row stride inside the transfer is the
     full resource width, which QEMU handles (per-row copy when the
     rect is narrower than the resource). */
  offset = (uint64_t) rect->y * g->stride
           + (uint64_t) rect->x * vgpu_bpp_bytes (g->format);

  vgpu_req_hdr (g, VIRTIO_GPU_CMD_TRANSFER_TO_HOST_2D);
  t2d->r = *rect;
  t2d->offset = offset;
  t2d->resource_id = VGPU_RESOURCE_ID;
  err = vgpu_ctrl_cmd (g, VIRTIO_GPU_CMD_TRANSFER_TO_HOST_2D,
                       sizeof *t2d, VIRTIO_GPU_RESP_OK_NODATA,
                       sizeof (struct virtio_gpu_ctrl_hdr));
  if (err)
    return err;

  vgpu_req_hdr (g, VIRTIO_GPU_CMD_RESOURCE_FLUSH);
  rf->r = *rect;
  rf->resource_id = VGPU_RESOURCE_ID;
  return vgpu_ctrl_cmd (g, VIRTIO_GPU_CMD_RESOURCE_FLUSH,
                        sizeof *rf, VIRTIO_GPU_RESP_OK_NODATA,
                        sizeof (struct virtio_gpu_ctrl_hdr));
}

/* Disable the scanout (resource_id 0), required before unref so the
   device never scans out a framebuffer that is about to vanish. */
error_t
vgpu_dev_clear_scanout (struct vgpu *g)
{
  struct vgpu_req_set_scanout *ss = g->req;
  error_t err;

  if (!g->scanout_set)
    return 0;
  vgpu_req_hdr (g, VIRTIO_GPU_CMD_SET_SCANOUT);
  ss->r.x = 0;
  ss->r.y = 0;
  ss->r.width = 0;
  ss->r.height = 0;
  ss->scanout_id = g->scanout_id;
  ss->resource_id = 0;
  err = vgpu_ctrl_cmd (g, VIRTIO_GPU_CMD_SET_SCANOUT,
                       sizeof *ss, VIRTIO_GPU_RESP_OK_NODATA,
                       sizeof (struct virtio_gpu_ctrl_hdr));
  if (err == 0)
    g->scanout_set = 0;
  return err;
}

/* Detach + unref the framebuffer resource, in that order and after the
   scanout is cleared.  Best effort: errors are logged, teardown resets
   the device regardless. */
void
vgpu_dev_teardown_resource (struct vgpu *g)
{
  struct vgpu_req_id_only *idreq = g->req;
  error_t err;

  /* Poisoned queue: issuing teardown commands would consume the stale
     completion as a teardown reply and misreport success.  Skip them;
     the following device reset (quiesce/uninstall or next claimant)
     clears the device state anyway. */
  if (g->queue_poisoned)
    {
      g->scanout_set = 0;
      g->backing_attached = 0;
      g->resource_created = 0;
      return;
    }

  if (g->scanout_set)
    {
      err = vgpu_dev_clear_scanout (g);
      if (err)
        fprintf (stderr, "virtio-gpu: clear scanout at teardown: %s\n",
                 strerror (err));
    }
  if (g->backing_attached)
    {
      vgpu_req_hdr (g, VIRTIO_GPU_CMD_RESOURCE_DETACH_BACKING);
      idreq->resource_id = VGPU_RESOURCE_ID;
      err = vgpu_ctrl_cmd (g, VIRTIO_GPU_CMD_RESOURCE_DETACH_BACKING,
                           sizeof *idreq, VIRTIO_GPU_RESP_OK_NODATA,
                           sizeof (struct virtio_gpu_ctrl_hdr));
      if (err)
        fprintf (stderr, "virtio-gpu: detach backing at teardown: %s\n",
                 strerror (err));
      else
        g->backing_attached = 0;
    }
  if (g->resource_created)
    {
      vgpu_req_hdr (g, VIRTIO_GPU_CMD_RESOURCE_UNREF);
      idreq->resource_id = VGPU_RESOURCE_ID;
      err = vgpu_ctrl_cmd (g, VIRTIO_GPU_CMD_RESOURCE_UNREF,
                           sizeof *idreq, VIRTIO_GPU_RESP_OK_NODATA,
                           sizeof (struct virtio_gpu_ctrl_hdr));
      if (err)
        fprintf (stderr, "virtio-gpu: unref at teardown: %s\n",
                 strerror (err));
      else
        g->resource_created = 0;
    }
}

static error_t
vgpu_dev_bring_up (struct vgpu *g, const char *override,
                   const char *const *exclude, int nexclude)
{
  struct virtio_queue *queues[1];
  uint64_t offered, accepted;
  void *pv;
  error_t err;

  g->pci.name = "virtio-gpu";
  g->pci.device_id = VGPU_DEVICE_ID;
  g->pci.virtio_id = 16;
  g->format = VIRTIO_GPU_FORMAT_B8G8R8X8_UNORM;
  /* virtio-gpu has no legacy/transitional PCI interface (QEMU forces
     virtio-1), so AUTO must not legacy-probe first: that probe enables
     I/O space on candidates and can claim a same-ID device at another
     slot before falling through.  Resolve AUTO to MODERN here; an
     explicit --transport=legacy still goes through the legacy probe
     and fails ENODEV at the modern-only check below. */
  g->pci.transport_mode = virtio_transport_mode_resolve (NULL);
  if (g->pci.transport_mode == VIRTIO_TRANSPORT_AUTO)
    g->pci.transport_mode = VIRTIO_TRANSPORT_MODERN;

  /* Probe + single-owner claim, skipping owned devices: a non-zero
     device status means another driver owns the device (or one died
     holding it).  Resetting there would hijack a live scanout owner,
     so without --force the owned slot is excluded and the next free
     virtio-gpu is tried (two-GPU guests bind one device per process);
     EBUSY surfaces only when no free device remains, or immediately
     when --device pins one slot.  Checked after probe (registers
     mapped) and before reset (device state untouched on skip). */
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
        /* virtio-gpu is modern-only: a legacy bind can only mean the
           forced --transport=legacy path matched a transitional ID
           that does not exist for this device.  Fail loudly instead
           of driving BAR0 I/O registers that are not there. */
        if (g->pci.transport != VIRTIO_TRANSPORT_KIND_MODERN)
          {
            fprintf (stderr, "virtio-gpu: device bound to legacy "
                     "transport; virtio-gpu requires modern virtio-pci\n");
            return ENODEV;
          }

        err = vgpu_dev_claim_check (g);
        if (!err)
          break;
        if (err != EBUSY || vgpu_force_takeover || override
            || attempts >= 7)
          return err;

        /* Owned: record the slot, drop this probe's mappings, retry
           excluding it.  Unmapping mirrors modern_claim's rollback
           (exact lengths from the probe); the owned device itself
           was never reset, so its owner is undisturbed. */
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
        fprintf (stderr, "virtio-gpu: %s owned, trying next device\n",
                 owned_slots[attempts - 1]);
      }
  }

  virtio_pci_reset (&g->pci);
  virtio_pci_set_driver (&g->pci);

  offered = virtio_pci_read_host_features64 (&g->pci);
  /* VIRTIO_F_VERSION_1 (bit 32) is mandatory in modern mode and must
     be negotiated explicitly: the 64-bit setter does not inject it
     (injection lives in the legacy 32-bit wrapper), and relying on
     QEMU's force-virtio-1 host-side pin would be a malformed
     negotiation a stricter device may reject at FEATURES_OK.
     Accept EVENT_IDX (bit 29) from the offer when present; the MVP
     implements none of EDID/virgl/blob/UUID/context-init, so those
     bits are never set. */
  if (!(offered & VIRTIO_F_VERSION_1))
    {
      fprintf (stderr, "virtio-gpu: VIRTIO_F_VERSION_1 not offered "
               "(host features 0x%llx)\n",
               (unsigned long long) offered);
      return ENODEV;
    }
  accepted = VIRTIO_F_VERSION_1;
  if (offered & (1ull << 29))
    accepted |= (1ull << 29);
  virtio_pci_set_guest_features64 (&g->pci, accepted);
  fprintf (stderr, "virtio-gpu: offered features 0x%llx, accepted 0x%llx\n",
           (unsigned long long) offered, (unsigned long long) accepted);

  err = virtio_pci_features_ok (&g->pci);
  if (err)
    return err;

  err = virtio_queue_setup (&g->pci, &g->ctrlq, VGPU_VQ_CONTROL);
  if (err)
    return err;
  /* cursorq (index 1) is intentionally not set up: the MVP sends no
     cursor commands, and an unconfigured queue is never touched by
     QEMU.  Enable EVENT_IDX moderation on controlq when negotiated so
     completions interrupt once instead of per command. */
  virtio_queue_set_event_idx (&g->ctrlq, (accepted >> 29) & 1);

  err = virtio_dma_alloc (&g->pci, VGPU_REQ_BYTES, &pv, &g->req_phys);
  if (err)
    return err;
  g->req = pv;
  err = virtio_dma_alloc (&g->pci, VGPU_RESP_BYTES, &pv, &g->resp_phys);
  if (err)
    return err;
  g->resp = pv;

  err = virtio_pci_driver_ok (&g->pci);
  if (err)
    return err;

  /* The handshake itself may raise interrupts; ack whatever arrived
     before installing the handler so no stale wakeup leaks into the
     first command wait.  Ack any events the handshake raised too, so
     a cold device starts with a clean event word. */
  virtio_pci_read_isr (&g->pci);
  vgpu_ack_events (g);

  queues[0] = &g->ctrlq;
  return virtio_irq_install (&g->irq, &g->pci, queues, 1);
}

error_t
vgpu_dev_claim_check (struct vgpu *g)
{
  uint8_t status = virtio_pci_read_status (&g->pci);

  if (status == 0)
    return 0;
  if (!vgpu_force_takeover)
    {
      fprintf (stderr, "virtio-gpu: %04x:%02x:%02x.%x is already in use "
               "(device status 0x%x); only one driver may own a virtio "
               "device\n  (a driver that died leaves the device in this "
               "state; take it over with --force)\n",
               g->pci.dev->domain, g->pci.dev->bus, g->pci.dev->dev,
               g->pci.dev->func, status);
      return EBUSY;
    }
  fprintf (stderr, "virtio-gpu: taking over %04x:%02x:%02x.%x "
           "(device status 0x%x)\n",
           g->pci.dev->domain, g->pci.dev->bus, g->pci.dev->dev,
           g->pci.dev->func, status);
  return 0;
}

error_t
vgpu_dev_init (struct vgpu *g, const char *override)
{
  return vgpu_dev_init_ex (g, override, NULL, 0);
}

error_t
vgpu_dev_init_ex (struct vgpu *g, const char *override,
                  const char *const *exclude, int nexclude)
{
  error_t err = vgpu_dev_bring_up (g, override, exclude, nexclude);

  if (err)
    /* A failed bring-up must not leave the device configured; the
       reset disarms the queues before the DMA buffers go away with
       the dying task (same rule as blk/net/balloon). */
    virtio_pci_reset (&g->pci);
  return err;
}

void
vgpu_dev_quiesce (struct vgpu *g)
{
  virtio_irq_uninstall (&g->irq);
}
