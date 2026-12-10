#ifndef VIRTIO_GPU_H
#define VIRTIO_GPU_H

/* virtio-gpu 2D driver for GNU/Hurd (plan stuff/virtio_gpu_plan.md).
 *
 * MVP is the plain 2D path on controlq only: GET_DISPLAY_INFO, create a
 * single resource, attach a contiguous backing store, set scanout 0,
 * transfer + flush.  No virgl/3D, blob/hostmem, EDID, cursorq commands or
 * multi-scanout: the device would negotiate none of those features here
 * even when offered, and the extra queues are deliberately left
 * unconfigured (QEMU only touches queues the driver setup enables).
 *
 * The transport is modern-only: virtio-gpu-pci forces virtio 1
 * (virtio-gpu-pci.c forces it in QEMU), so --transport=legacy fails at
 * probe with ENODEV rather than falling back.  --transport=auto binds
 * modern because no legacy interface is offered.
 *
 * Command/response: each controlq posting is a two-buffer chain, a
 * device-readable request and a device-writable response.  Requests are
 * built natively (x86_64 is little-endian, the wire is little-endian)
 * and the response header is validated (used length covers the header,
 * type is the expected OK_* or a RESP_ERR_* logged with the command)
 * before any payload field is consumed.  Commands are issued strictly
 * one at a time and each is awaited before the buffers are reused, so
 * no fence/correlation tracking is needed (plan 6.2). */

#include <stdint.h>
#include <stddef.h>
#include <pthread.h>

#include "virtio-pci.h"
#include "virtio-queue.h"

/* virtio-gpu protocol constants, from the QEMU standard header
   (include/standard-headers/linux/virtio_gpu.h in the pinned QEMU tree).
   Only the 2D MVP subset is defined; adding a 3D/blob/cursor command
   means adding its structs and a consumer, not just its opcode. */
#define VIRTIO_GPU_CMD_GET_DISPLAY_INFO         0x0100
#define VIRTIO_GPU_CMD_RESOURCE_CREATE_2D       0x0101
#define VIRTIO_GPU_CMD_RESOURCE_UNREF           0x0102
#define VIRTIO_GPU_CMD_SET_SCANOUT              0x0103
#define VIRTIO_GPU_CMD_RESOURCE_FLUSH           0x0104
#define VIRTIO_GPU_CMD_TRANSFER_TO_HOST_2D      0x0105
#define VIRTIO_GPU_CMD_RESOURCE_ATTACH_BACKING  0x0106
#define VIRTIO_GPU_CMD_RESOURCE_DETACH_BACKING  0x0107

#define VIRTIO_GPU_RESP_OK_NODATA               0x1100
#define VIRTIO_GPU_RESP_OK_DISPLAY_INFO         0x1101

#define VIRTIO_GPU_RESP_ERR_UNSPEC              0x1200
#define VIRTIO_GPU_RESP_ERR_OUT_OF_MEMORY       0x1201
#define VIRTIO_GPU_RESP_ERR_INVALID_SCANOUT_ID  0x1202
#define VIRTIO_GPU_RESP_ERR_INVALID_RESOURCE_ID 0x1203
#define VIRTIO_GPU_RESP_ERR_INVALID_PARAMETER   0x1205

/* Feature bits (virtio_gpu.h).  The MVP accepts none of them: EDID,
   virgl, blob, UUID and context-init are all out of scope (section 2). */
#define VIRTIO_GPU_F_VIRGL           0
#define VIRTIO_GPU_F_EDID            1
#define VIRTIO_GPU_F_RESOURCE_UUID   2
#define VIRTIO_GPU_F_RESOURCE_BLOB   3
#define VIRTIO_GPU_F_CONTEXT_INIT    4
#define VIRTIO_GPU_F_BLOB_ALIGNMENT  5

/* 2D formats (virtio_gpu.h).  B8G8R8X8 is the MVP default: opaque 32-bit
   pixels, stride width*4, no alpha semantics to get wrong on the host. */
#define VIRTIO_GPU_FORMAT_B8G8R8A8_UNORM 1
#define VIRTIO_GPU_FORMAT_B8G8R8X8_UNORM 2
#define VIRTIO_GPU_FORMAT_A8R8G8B8_UNORM 3
#define VIRTIO_GPU_FORMAT_X8R8G8B8_UNORM 4

#define VIRTIO_GPU_EVENT_DISPLAY (1u << 0)

/* PCI device 0x1af4:0x1050 (virtio device ID 16, modern only). */
#define VGPU_DEVICE_ID 0x1050

/* Queue roles: QEMU realizes controlq at 0 (64 entries, 256 with virgl)
   and cursorq at 1 (16 entries).  The MVP sizes/setups controlq only. */
#define VGPU_VQ_CONTROL 0

/* Resource ID for the single scanout framebuffer.  QEMU rejects ID 0. */
#define VGPU_RESOURCE_ID 1

/* Bounded completion wait; the fallback for a lost interrupt, not the
   normal path (virtio_queue_wait_used arms EVENT_IDX before sleeping). */
#define VGPU_TIMEOUT 30

/* Upper bound on the backing store the driver will allocate for one
   scanout.  QEMU's default output is 1280x1024x4 = 5 MiB; anything far
   beyond a plausible desktop mode is a device bug, not a request to
   allocate hundreds of megabytes of contiguous DMA memory. */
#define VGPU_MAX_FRAME_BYTES (256u * 1024u * 1024u)

struct virtio_gpu_ctrl_hdr
{
  uint32_t type;
  uint32_t flags;
  uint64_t fence_id;
  uint32_t ctx_id;
  uint8_t ring_idx;
  uint8_t padding[3];
};

struct virtio_gpu_rect
{
  uint32_t x, y, width, height;
};

/* One entry of a RESOURCE_ATTACH_BACKING payload.  Entries follow the
   attach request header contiguously in the same request buffer, which
   is where QEMU reads them (offset sizeof(attach_backing)). */
struct virtio_gpu_mem_entry
{
  uint64_t addr;
  uint32_t length;
  uint32_t padding;
};

/* Device config (struct virtio_gpu_config), little-endian dwords at
   VIRTIO_PCI_CONFIG + off.  events_read is read-and-returned, writing
   the same value to events_clear acknowledges the events. */
#define VGPU_CFG_EVENTS_READ   0
#define VGPU_CFG_EVENTS_CLEAR  4
#define VGPU_CFG_NUM_SCANOUTS  8
#define VGPU_CFG_NUM_CAPSETS   12

struct vgpu {
  struct virtio_pci_dev pci;
  struct virtio_queue ctrlq;
  struct virtio_irq irq;

  uint32_t num_scanouts; /* device config num_scanouts */
  uint32_t scanout_id;   /* selected scanout (first enabled, usually 0) */
  uint32_t width, height;
  uint32_t format;
  uint32_t stride;       /* bytes per row: width * 4 for the MVP formats */

  /* Scanout framebuffer: one contiguous DMA allocation, attached to
     the resource with a single mem entry.  It stays allocated and
     attached for the device lifetime; the driver owns its pixels
     between TRANSFER_TO_HOST_2D commands (synchronous, awaited).

     DMA lifetime (mirrors blk/net): fb/req/resp and the queue regions
     are allocated with virtio_dma_alloc (vm_allocate_contiguous) and
     are deliberately NEVER vm_deallocate()d by this driver.  They are
     reclaimed by the kernel at task exit, after the device has been
     reset/quiesced by fini/teardown.  Freeing them explicitly while
     the device could still DMA (e.g. in fini before quiesce) would
     let the device write into freed/reused pages; the synchronous
     command model plus teardown-before-quiesce ordering makes the
     leak-by-design safe.  Do not "fix" this by adding frees without
     preserving that ordering. */
  void *fb;
  uint64_t fb_phys;
  size_t fb_bytes;

  /* Reused controlq buffers, one command in flight at a time.  The
     request buffer is sized for the largest request (attach backing
     with its entries), the response buffer for the largest response
     (display info: 16 scanouts). */
  void *req;
  uint64_t req_phys;
  void *resp;
  uint64_t resp_phys;

  int resource_created;
  int backing_attached;
  int scanout_set;
  /* Set when a controlq wait timed out with the chain still posted:
     the late completion would be consumed as the next command's reply,
     so the queue is poisoned and no further command may be issued
     (plan robustness: fail the process, let the next claimant reset). */
  int queue_poisoned;
};

extern int vgpu_verbose;
/* Take over a device another driver still owns (status != 0).  Set by
   --force; the bring-up claim check refuses without it, mirroring the
   9p translator's single-owner rule. */
extern int vgpu_force_takeover;

/* virtio-gpu-dev.c */
error_t vgpu_dev_init (struct vgpu *, const char *override);
/* Same bring-up, additionally skipping PCI slots in EXCLUDE
   ("0000:00:05.0" strings): with two virtio-gpu devices in one guest,
   a second process/instance binds the next free device instead of
   colliding with the first (mirrors virtio-blk multi-disk attach). */
error_t vgpu_dev_init_ex (struct vgpu *, const char *override,
                          const char *const *exclude, int nexclude);
/* Claim check after probe, before reset: EBUSY when another driver
   owns the device (status != 0) and --force was not given. */
error_t vgpu_dev_claim_check (struct vgpu *);
void vgpu_dev_quiesce (struct vgpu *);
error_t vgpu_dev_get_display_info (struct vgpu *);
error_t vgpu_dev_scanout_setup (struct vgpu *);
error_t vgpu_dev_present (struct vgpu *);
/* Present a sub-rect: TRANSFER_TO_HOST_2D of RECT (backing coordinates,
   offset derived from stride) then FLUSH of the same rect.  RECT must
   lie within width/height. */
error_t vgpu_dev_present_rect (struct vgpu *,
                               const struct virtio_gpu_rect *rect);
error_t vgpu_dev_clear_scanout (struct vgpu *);
void vgpu_dev_teardown_resource (struct vgpu *);

/* virtio-gpu.c */
error_t vgpu_start_device (const char *override);
void vgpu_stop_device (void);
error_t vgpu_selftest (void);
error_t vgpu_status (const char *override);

/* virtio-gpu-fb.c (harness only): deterministic selftest pattern
   rendering into the backing store.  The console module does not use
   these; it blits its own glyphs into g->fb directly. */
void vgpu_render_test_pattern (struct vgpu *g);

#endif /* VIRTIO_GPU_H */
