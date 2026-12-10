#ifndef VIRTIO_PCI_MODERN_H
#define VIRTIO_PCI_MODERN_H

/* Modern (virtio 1.x) virtio-pci transport for GNU/Hurd userspace drivers.
   See stuff/virtio_modern_plan.md.  This transport is device-generic:
   capability discovery, MMIO common config, per-queue setup, notify/ISR
   capabilities, both interrupt modes (INTx, and single-vector MSI-X behind
   VIRTIO_MSIX_ENABLED_BUILD with INTx fallback).  It binds into
   struct virtio_pci_dev through the transport tag in virtio-pci.h; device
   code keeps calling the virtio_pci_* helpers.  */

#include "virtio-pci.h"

/* PCI vendor-capability types (virtio_pci.h in QEMU's standard headers).  */
#define VIRTIO_PCI_CAP_COMMON_CFG  1
#define VIRTIO_PCI_CAP_NOTIFY_CFG  2
#define VIRTIO_PCI_CAP_ISR_CFG     3
#define VIRTIO_PCI_CAP_DEVICE_CFG  4

/* Modern common-config byte offsets (struct virtio_pci_common_cfg).  */
#define VIRTIO_PCIRC_DEVICE_FEATURE_SELECT 0x00
#define VIRTIO_PCIRC_DEVICE_FEATURE        0x04
#define VIRTIO_PCIRC_GUEST_FEATURE_SELECT  0x08
#define VIRTIO_PCIRC_GUEST_FEATURE         0x0c
#define VIRTIO_PCIRC_MSIX_CONFIG           0x10
#define VIRTIO_PCIRC_NUM_QUEUES            0x12
#define VIRTIO_PCIRC_DEVICE_STATUS         0x14
#define VIRTIO_PCIRC_CONFIG_GENERATION     0x15
#define VIRTIO_PCIRC_QUEUE_SELECT          0x16
#define VIRTIO_PCIRC_QUEUE_SIZE            0x18
#define VIRTIO_PCIRC_QUEUE_MSIX_VECTOR     0x1a
#define VIRTIO_PCIRC_QUEUE_ENABLE          0x1c
#define VIRTIO_PCIRC_QUEUE_NOTIFY_OFF      0x1e
#define VIRTIO_PCIRC_QUEUE_DESC_LO         0x20
#define VIRTIO_PCIRC_QUEUE_DESC_HI         0x24
#define VIRTIO_PCIRC_QUEUE_AVAIL_LO        0x28
#define VIRTIO_PCIRC_QUEUE_AVAIL_HI        0x2c
#define VIRTIO_PCIRC_QUEUE_USED_LO         0x30
#define VIRTIO_PCIRC_QUEUE_USED_HI         0x34

/* Status bits beyond the legacy three (common to both transports).  */
#define VIRTIO_S_FEATURES_OK 8

/* Modern-only feature bit 63 window handling: features are negotiated as
   two 32-bit windows (select 0 = low, 1 = high).  VIRTIO_F_VERSION_1 is
   bit 32 and is mandatory in modern mode.  */
#define VIRTIO_F_VERSION_1 (1ull << 32)

/* Runtime transport selection (plan §2.6).  AUTO keeps today's behavior
   for transitional devices (legacy when offered, modern otherwise);
   FORCED modes fail loudly when the device does not offer them.  */
enum virtio_transport_mode
{
  VIRTIO_TRANSPORT_AUTO = 0,
  VIRTIO_TRANSPORT_LEGACY,
  VIRTIO_TRANSPORT_MODERN
};

/* Parse `--transport=` / VIRTIO_TRANSPORT into MODE.  Returns 0 on success.  */
error_t virtio_transport_mode_parse (const char *value,
                                     enum virtio_transport_mode *mode);

/* Resolve the effective mode for a driver invocation: explicit FLAG (may be
   NULL) wins, then $VIRTIO_TRANSPORT, then AUTO.  */
enum virtio_transport_mode virtio_transport_mode_resolve (const char *flag);
/* Record the --transport argv value process-wide (drivers call once after
   argp parsing; resolve() then consults it when FLAG is NULL).  */
void virtio_pci_set_transport_flag (const char *flag);

/* Modern probe: like virtio_pci_probe but for a modern-only (or modern-capable)
   device identified by the *virtio* device ID (e.g. 25 for sound), matching
   PCI device ID 0x1040+id.  On success v is bound to the modern transport:
   capabilities walked, MMIO regions mapped, bus mastering on, probed=1, and
   the MSI-X mirror seeded from the device (legacy-build semantics included).
   Does not touch device status (handshake is the driver's, via the common
   helpers).  */
error_t virtio_pci_modern_probe (struct virtio_pci_dev *v,
                                 const char *override);
error_t virtio_pci_modern_probe_ex (struct virtio_pci_dev *v,
                                    const char *override,
                                    const char *const *exclude, int nexclude);

/* Unified probe honoring MODE: AUTO prefers legacy when the device offers
   it (transitional ID + I/O BAR), else modern; FORCED kinds never fall back
   across transports.  VIRTIO_ID is the virtio device ID (1=net, 2=blk,
   16=gpu, 18=input, 25=sound...); legacy matching uses PCI ID 0x1000+id,
   modern uses 0x1040+id. */
error_t virtio_pci_probe_transport (struct virtio_pci_dev *v,
                                    const char *override,
                                    enum virtio_transport_mode mode);
error_t virtio_pci_probe_transport_ex (struct virtio_pci_dev *v,
                                       const char *override,
                                       const char *const *exclude, int nexclude,
                                       enum virtio_transport_mode mode);

/* Host features (64-bit relevance: callers mask to what they use; the
   legacy helpers remain 32-bit).  Modern: two-window read.  Legacy: the
   single 32-bit register zero-extended.  */
uint64_t virtio_pci_read_host_features64 (struct virtio_pci_dev *);
void virtio_pci_set_guest_features64 (struct virtio_pci_dev *, uint64_t);
error_t virtio_pci_features_ok (struct virtio_pci_dev *);

/* Queue notify (transport-dispatched): legacy I/O port write, modern MMIO
   notify-capability write.  INDEX is the virtio queue index.  */
void virtio_pci_queue_notify (struct virtio_pci_dev *, uint16_t index);
/* Setup-time helpers: read queue_notify_off (selects INDEX in common
   config) and kick by queue index.  Hot-path kicks must use the cached
   per-queue offset (virtio_queue_notify_dev in virtio-queue.c), never
   re-select: queue_select is shared device state.  */
uint32_t virtio_pci_modern_queue_notify_off (struct virtio_pci_dev *, uint16_t index);
void virtio_pci_modern_queue_notify (struct virtio_pci_dev *, uint16_t index);

/* Modern MSI-X (single vector, entry 0).  Same contract as the legacy
   transport: enable programs entry 0 masked, unmasks, sets PCI enable,
   then writes msix_config + per-queue vectors in common config with
   readback verification and full rollback; disable reverses it.  In a
   default (no-MSI-X) build enable returns ENOTSUP and disable
   performs the device-side mask+disable via cfg walks.  */
error_t virtio_pci_modern_msix_enable (struct virtio_pci_dev *, uint32_t addr_lo,
                                       uint32_t addr_hi, uint32_t data,
                                       const uint16_t *queues, size_t nqueues);
void virtio_pci_modern_msix_disable (struct virtio_pci_dev *);

/* Modern capability dump for --status/selftest diagnostics: prints walked
   capabilities, BAR assignments, num_queues, vector count.  Returns 0 when
   the device is bound to the modern transport.  */
error_t virtio_pci_modern_dump (struct virtio_pci_dev *);

#endif /* VIRTIO_PCI_MODERN_H */
