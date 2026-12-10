#ifndef VIRTIO_PCI_H
#define VIRTIO_PCI_H

/* Generic legacy virtio PCI transport for GNU/Hurd userspace drivers.

   This is the transport virtio-9p proved on the i440fx test machine, factored
   device-neutral: BAR0 in I/O space, the legacy register layout, and
   interrupts serviced through libirqhelp -- one MSI-X vector when the
   device offers MSI-X, INTx otherwise.  Nothing in here knows a virtio
   device ID, a feature bit or a queue role; those policies live in the
   per-device files.  PCI config space is reached through libpciaccess (a
   pci-arbiter client), never through ports 0xcf8/0xcfc, and the legacy
   registers with ordinary port I/O after ioperm.  */

#include <errno.h>
#include <stdint.h>
#include <stddef.h>
#include <pciaccess.h>
#include <hurd.h>

/* Legacy virtio PCI register offsets within BAR0.  The vector registers
   exist only while MSI-X is enabled, and enabling MSI-X inserts them
   before the device config region: the config base is 0x14 with MSI-X
   disabled and 0x18 with it enabled (VIRTIO_PCI_CONFIG_OFF).  Note that
   QEMU dispatches the vector registers by its own msix_enabled state, so
   a vector written before the enable lands in device config space; the
   transport must enable MSI-X first.  */
#define VIRTIO_PCI_HOST_FEATURES  0x00
#define VIRTIO_PCI_GUEST_FEATURES 0x04
#define VIRTIO_PCI_QUEUE_PFN      0x08
#define VIRTIO_PCI_QUEUE_NUM      0x0c
#define VIRTIO_PCI_QUEUE_SEL      0x0e
#define VIRTIO_PCI_QUEUE_NOTIFY   0x10
#define VIRTIO_PCI_STATUS         0x12
#define VIRTIO_PCI_ISR            0x13
#define VIRTIO_MSI_CONFIG_VECTOR  0x14
#define VIRTIO_MSI_QUEUE_VECTOR   0x16
#define VIRTIO_PCI_CONFIG_MSIX_OFF 0x18
#define VIRTIO_PCI_CONFIG_NO_MSIX_OFF 0x14
/* "No vector" sentinel for the MSI-X vector registers; QEMU stores it
   back when a driver assigns an out-of-range vector, so a readback of
   0xffff after assigning entry 0 proves the write did not take.  */
#define VIRTIO_MSI_NO_VECTOR      0xffff

/* Virtio 1.0 legacy device status bits.  */
#define VIRTIO_S_ACKNOWLEDGE 1
#define VIRTIO_S_DRIVER      2
#define VIRTIO_S_DRIVER_OK   4

/* Legacy ISR bits.  The register is read-to-clear, and QEMU reports a config
   change as 0x3, so a handler must read the ISR once per interrupt and
   dispatch every set bit before returning.  */
#define VIRTIO_PCI_ISR_USED   0x1
#define VIRTIO_PCI_ISR_CONFIG 0x2

/* Descriptor flags.  WRITE means "the device writes this buffer", so
   device-readable (driver-written) buffers never carry it.  */
#define VIRTQ_DESC_F_NEXT  1
#define VIRTQ_DESC_F_WRITE 2

#define VIRTIO_VENDOR_REDHAT_QUMRANET 0x1af4

/* Build-time interrupt policy.  MSI-X is opt-in: VIRTIO_MSIX=1 builds try
   one MSI-X vector and fall back to INTx.  The default build (no
   VIRTIO_MSIX) is INTx-only and never references the MSI-X capability
   getter or the libirqhelp MSI-X helper, so it links and runs against
   pre-MSI-X system libraries; it still recognises a device left
   MSI-X-enabled by another process so config reads use the shifted base.
   The Makefile passes -DVIRTIO_NO_MSIX=1 for the default build and
   -DVIRTIO_MSIX=1 for the opt-in build.  */
#if defined(VIRTIO_MSIX) && !defined(VIRTIO_NO_MSIX)
#define VIRTIO_MSIX_ENABLED_BUILD 1
#else
#define VIRTIO_MSIX_ENABLED_BUILD 0
#endif

/* Transport binding (modern plan MD1): 0 = legacy (default for every
   zero-initialized struct), 1 = modern/MMIO.  Set once at probe; all
   transport-dispatched helpers key off it.  */
enum virtio_transport_kind
{
  VIRTIO_TRANSPORT_KIND_LEGACY = 0,
  VIRTIO_TRANSPORT_KIND_MODERN = 1
};

struct virtio_pci_dev {
  struct pci_device *dev;
  enum virtio_transport_kind transport;
  /* Modern-transport state (meaningful only when transport == MODERN):
     MMIO mappings are kept for the device lifetime and dropped at
     teardown after quiesce.  Offsets are within their capability BARs.  */
  volatile uint8_t *modern_common;
  volatile uint8_t *modern_notify;
  volatile uint8_t *modern_isr;
  volatile uint8_t *modern_device_cfg;
  /* Mapped sizes matching the pointers above (for exact unmap).  */
  uint64_t modern_common_len, modern_notify_len;
  uint64_t modern_isr_len, modern_device_cfg_len;
  uint32_t modern_notify_base_off;
  uint32_t modern_notify_mult;
  uint16_t modern_num_queues;
  uint8_t modern_config_generation;
  /* Virtio device ID (1=net, 2=blk, 16=gpu, 18=input, 25=sound) for
     modern matching (PCI 0x1040+id); legacy matching uses device_id.  */
  uint16_t virtio_id;
  /* Runtime transport selection (plan §2.6): set by the driver front-end
     from --transport/$VIRTIO_TRANSPORT before attach; AUTO (0) keeps
     today's behavior.  Values mirror enum virtio_transport_mode in
     virtio-pci-modern.h without requiring that header here.  */
  int transport_mode;
  pciaddr_t io_base;
  pciaddr_t io_size;
  /* Set once probe finished and the registers are usable.  The
     bring-up-failure paths reset through this struct, and reset/quiesce
     must refuse to do raw port I/O before that: io_base would be
     garbage and the ioperm was never granted, so the write would fault
     instead of returning the probe error.  */
  int probed;
  /* Log prefix and the virtio PCI device ID to match, set by the driver.  */
  const char *name;
  uint16_t device_id;
  /* MSI-X state, populated from the capability at probe and consumed by
     the queue IRQ install.  msix_enabled is 1 only between a successful
     enable and its disable (reset/quiesce, install failure, uninstall)
     in an MSI-X build, or when an observer finds the device enabled by
     another process; while it is 1 the device config base has shifted
     by 4 and INTx is dead (QEMU delivers only MSI-X), so every teardown
     step checks it.  The remaining fields are compiled in all builds to
     keep the transport ABI stable, but stay zero in a legacy-only build
     because it neither parses the capability record nor maps a table. */
  int msix_enabled;
  const struct pci_msix_info *msix_info;
  volatile uint32_t *msix_table;
  pciaddr_t msix_table_size;
  /* Queue indexes whose MSI-X vector registers were assigned entry 0 at
     enable time (recorded so disable can clear them back to NO_VECTOR
     instead of leaving stale vectors in the device).  8 matches
     VIRTIO_IRQ_MAX_QUEUES in virtio-queue.h, which the transport must
     not include (install-time dependency direction).  */
  uint16_t msix_queues[8];
  size_t msix_nqueues;
};

/* Legacy register access on the I/O BAR.  */
void virtio_pci_outb (struct virtio_pci_dev *, int off, uint8_t v);
void virtio_pci_outw (struct virtio_pci_dev *, int off, uint16_t v);
void virtio_pci_outl (struct virtio_pci_dev *, int off, uint32_t v);
uint8_t virtio_pci_inb (struct virtio_pci_dev *, int off);
uint16_t virtio_pci_inw (struct virtio_pci_dev *, int off);
uint32_t virtio_pci_inl (struct virtio_pci_dev *, int off);

/* Find the device, verify the legacy I/O BAR, enable I/O and bus mastering.  */
error_t virtio_pci_probe (struct virtio_pci_dev *, const char *override);

/* Same probe, but skipping every PCI address in EXCLUDE ("0000:00:05.0"
   strings, NEXCLUDE entries): the multi-disk drivers call it once per
   disk, excluding the addresses they already own, so a later call takes
   the next matching device instead of re-claiming the first.  */
error_t virtio_pci_probe_ex (struct virtio_pci_dev *, const char *override,
                             const char *const *exclude, int nexclude);

/* Inspect a candidate device while the probe scans for one to claim.
   The callback runs with the device's I/O BAR enabled, so it may read
   the device's registers and config space; it returns non-zero to
   select that device and zero to let the scan continue with the next
   one.  ARG is the caller's context.  A candidate the callback rejects
   is left untouched: the scan neither resets nor claims it.  */
typedef int (*virtio_pci_match_fn) (struct virtio_pci_dev *v, void *arg);

/* Probe, choosing the device with the MATCH callback.  Several devices
   of the same kind can sit in one guest (one virtio-9p device per
   shared directory, for instance), and the device itself is the only
   thing that tells them apart.  */
error_t virtio_pci_probe_match (struct virtio_pci_dev *, const char *override,
                                virtio_pci_match_fn match, void *arg);

/* Handshake primitives; each device composes its own policy.  All are
   transport-dispatched (legacy port I/O or modern MMIO common config).  */
void virtio_pci_reset (struct virtio_pci_dev *);
void virtio_pci_set_driver (struct virtio_pci_dev *);
uint32_t virtio_pci_read_host_features (struct virtio_pci_dev *);
void virtio_pci_set_guest_features (struct virtio_pci_dev *, uint32_t);
error_t virtio_pci_driver_ok (struct virtio_pci_dev *);
void virtio_pci_quiesce (struct virtio_pci_dev *);
uint32_t virtio_pci_read_guest_features (struct virtio_pci_dev *);

/* Base offset of the device config region in BAR0 for the current MSI-X
   state; all direct config-space access must start here, never at a
   hard-coded 0x14.  */
static inline int
virtio_pci_config_off (const struct virtio_pci_dev *v)
{
  return v->msix_enabled ? VIRTIO_PCI_CONFIG_MSIX_OFF
                         : VIRTIO_PCI_CONFIG_NO_MSIX_OFF;
}

/* ISR (device-level ack) and legacy config access.  The config region is
   little-endian on the wire; the host is x86_64, so inl/outl are LE.  */
uint8_t virtio_pci_read_isr (struct virtio_pci_dev *);
uint8_t virtio_pci_read_status (struct virtio_pci_dev *);
uint32_t virtio_pci_read_config (struct virtio_pci_dev *, int off);
void virtio_pci_write_config (struct virtio_pci_dev *, int off, uint32_t val);
uint16_t virtio_pci_read_queue_num (struct virtio_pci_dev *);
uint32_t virtio_pci_read_queue_pfn (struct virtio_pci_dev *);

/* MSI-X transport.  virtio_pci_msix_enable programs table entry 0 with
   ADDR_LO/ADDR_HI/DATA, unmasks it, sets the PCI enable (clearing the
   function mask), and only then writes the config and per-queue vectors:
   the vector write must come after the enable or it lands in config
   space.  Entry 0 is the single-vector v1 assignment for all config and
   queue notifications.  QUEUES/NQUEUES holds the virtio queue indexes
   (q->index) whose vector registers are written.  Any failure rolls
   back to fully INTx-capable state and returns the error; the caller
   then installs the INTx handler.  virtio_pci_msix_disable reverses it:
   config and queue vectors to NO_VECTOR, function mask + disable,
   entry masked, mapping dropped.  It is a no-op when MSI-X is not
   enabled.  */
error_t virtio_pci_msix_enable (struct virtio_pci_dev *, uint32_t addr_lo,
                                uint32_t addr_hi, uint32_t data,
                                const uint16_t *queues, size_t nqueues);
void virtio_pci_msix_disable (struct virtio_pci_dev *);

/* Sync the local msix_enabled mirror (hence the config base) from the
   device's actual PCI MSI-X enable bit.  For read-only observers such
   as --status, which run in a different process from the owning
   driver: if that driver enabled MSI-X the device config lives at the
   shifted base, and reading at the INTx base returns the vector
   registers instead of config.  Read-only; never called on the owning
   driver's hot paths (its mirror is authoritative there).  */
void virtio_pci_msix_sync_observer (struct virtio_pci_dev *);

/* Whether MSI-X is usable at all: a capability exists with at least one
   vector, its table BAR is memory (not I/O) with room for entry 0, and
   VIRTIO_FORCE_INTX is not set in the environment.  The env override is
   the INTx regression switch for testing the fallback path.  A
   legacy-only build always returns 0.  */
int virtio_pci_msix_usable (struct virtio_pci_dev *);

/* Virtio wire fields are little-endian regardless of guest native
   endianness.  The host is x86_64, but the helpers keep every wire
   field write explicit; shared by the device drivers that build
   request or config structures by hand.  */
static inline void
virtio_put_le32 (void *p, uint32_t v)
{
  uint8_t *b = p;
  b[0] = v;
  b[1] = v >> 8;
  b[2] = v >> 16;
  b[3] = v >> 24;
}

static inline void
virtio_put_le64 (void *p, uint64_t v)
{
  uint8_t *b = p;
  virtio_put_le32 (b, (uint32_t) v);
  virtio_put_le32 (b + 4, (uint32_t) (v >> 32));
}

#endif /* VIRTIO_PCI_H */
