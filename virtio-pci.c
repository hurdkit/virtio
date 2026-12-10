/* Generic legacy virtio PCI transport: probe, BAR access, handshake.

   PCI config space is reached through libpciaccess, which on GNU/Hurd is a
   client of the pci-arbiter translator; drivers must not touch ports
   0xcf8/0xcfc themselves (the kernel allows a single holder of that range,
   and pci-arbiter already holds it).  The legacy register BAR is I/O space
   on the i440fx test machine, so it is reached with ordinary port I/O after
   ioperm, the way rtc/main.c and console-client do it.  */

#include <errno.h>
#include <pciaccess.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/io.h>
#include <unistd.h>

#include "virtio-pci.h"
#include "virtio-pci-modern.h"

#define PCI_REG_COMMAND 0x04
#define PCI_COMMAND_IO 0x1
#define PCI_COMMAND_MASTER 0x4

/* MSI-X capability Message Control, cap-relative offset 2.  The table
   size field (bits 10:0, vectors-1) is read-only here.  */
#define PCI_MSIX_FLAGS_REL_OFFSET 2
#define PCI_MSIX_FLAGS_MASKALL 0x4000
#define PCI_MSIX_FLAGS_ENABLE 0x8000
/* One table entry: message addr lo/hi, message data, vector control
   (bit 0 = masked).  Size 16 bytes per the MSI-X capability layout.  */
#define PCI_MSIX_ENTRY_SIZE 16
#define PCI_MSIX_ENTRY_MASKED 1u

/* glibc's outb/inb take (value, port); the off parameter is ours.  */
void
virtio_pci_outb (struct virtio_pci_dev *v, int off, uint8_t val)
{
  outb (val, v->io_base + off);
}
void
virtio_pci_outw (struct virtio_pci_dev *v, int off, uint16_t val)
{
  outw (val, v->io_base + off);
}
void
virtio_pci_outl (struct virtio_pci_dev *v, int off, uint32_t val)
{
  outl (val, v->io_base + off);
}
uint8_t
virtio_pci_inb (struct virtio_pci_dev *v, int off)
{
  return inb (v->io_base + off);
}
uint16_t
virtio_pci_inw (struct virtio_pci_dev *v, int off)
{
  return inw (v->io_base + off);
}
uint32_t
virtio_pci_inl (struct virtio_pci_dev *v, int off)
{
  return inl (v->io_base + off);
}

/* Make the BAR's port range usable, without giving the device bus
   mastering: a candidate device is only read until it is claimed, and
   nothing may DMA through it before its driver programmed a ring.  */
static error_t
virtio_pci_enable_io (struct virtio_pci_dev *v)
{
  uint16_t cmd = 0;
  error_t err;

  err = pci_device_cfg_read_u16 (v->dev, &cmd, PCI_REG_COMMAND);
  if (err)
    return err;
  cmd |= PCI_COMMAND_IO;
  err = pci_device_cfg_write_u16 (v->dev, cmd, PCI_REG_COMMAND);
  if (err)
    return err;

  if (ioperm (v->io_base, v->io_size, 1) < 0)
    return errno;
  return 0;
}

/* Make the BAR's port range usable and the device a bus master; without
   mastering the device cannot DMA, and without I/O space the legacy
   registers are dead.  QEMU does not reliably do this for a userspace
   driver.  */
static error_t
virtio_pci_enable (struct virtio_pci_dev *v)
{
  uint16_t cmd = 0;
  error_t err;

  err = virtio_pci_enable_io (v);
  if (err)
    return err;

  err = pci_device_cfg_read_u16 (v->dev, &cmd, PCI_REG_COMMAND);
  if (err)
    return err;
  cmd |= PCI_COMMAND_MASTER;
  return pci_device_cfg_write_u16 (v->dev, cmd, PCI_REG_COMMAND);
}

/* The PCI address of DEV, in the "0000:00:05.0" form --device takes.  */
static void
virtio_pci_slot_name (struct pci_device *dev, char *name, size_t cap)
{
  snprintf (name, cap, "%04x:%02x:%02x.%x",
            dev->domain, dev->bus, dev->dev, dev->func);
}

static error_t
virtio_pci_probe_scan (struct virtio_pci_dev *v, const char *override,
                        const char *const *exclude, int nexclude,
                        virtio_pci_match_fn match_fn, void *arg)
{
  struct pci_slot_match match =
    { PCI_MATCH_ANY, PCI_MATCH_ANY, PCI_MATCH_ANY, PCI_MATCH_ANY, 0 };
  struct pci_device_iterator *iter;
  struct pci_device *dev;
  error_t err = 0;
  int scanned = 0, virtio = 0;

  /* Drivers keep this struct in static storage (zero-initialized) or on
     the stack (--status paths, only name/device_id set), and
     multi-disk drivers re-probe the same struct per device.  Clear the
     MSI-X mirror unconditionally so a stack struct's garbage or a
     previous device's stale state can never leak into config-offset
     computation or the next enable.  The still-mapped check is gated
     on probed: only a struct that completed a probe can legitimately
     hold a mapping, whereas an uninitialized stack slot may contain
     any bit pattern in msix_table.  */
  if (v->probed && v->msix_table)
    return EBUSY;
  v->msix_enabled = 0;
  v->msix_info = NULL;
  v->msix_table = NULL;
  v->msix_table_size = 0;
  v->msix_nqueues = 0;
  v->probed = 0;

  /* The library does not initialize itself implicitly: the pci-arbiter
     process calls this in its own startup, and every other client of it
     (this driver included) must call it too, or the walk below stays
     empty.  */
  err = pci_system_init ();
  if (err)
    {
      fprintf (stderr, "%s: pci_system_init: %s\n", v->name, strerror (err));
      return err;
    }

  iter = pci_slot_match_iterator_create (&match);
  while ((dev = pci_device_next (iter)) != NULL)
    {
      char name[64];
      int i, taken = 0;

      scanned++;
      err = pci_device_probe (dev);
      if (err)
        {
          fprintf (stderr, "%s: probe of %04x:%02x:%02x.%x failed: %s\n",
                   v->name, dev->domain, dev->bus, dev->dev, dev->func,
                   strerror (err));
          continue;
        }
      if (dev->vendor_id != VIRTIO_VENDOR_REDHAT_QUMRANET)
        continue;
      virtio++;
      fprintf (stderr, "%s: virtio device %04x at %04x:%02x:%02x.%x\n",
               v->name, dev->device_id, dev->domain, dev->bus, dev->dev,
               dev->func);
      if (dev->device_id != v->device_id)
        continue;
      virtio_pci_slot_name (dev, name, sizeof name);
      if (override && strcmp (name, override) != 0)
        continue;
      for (i = 0; exclude && i < nexclude; i++)
        if (strcmp (name, exclude[i]) == 0)
          {
            taken = 1;
            break;
          }
      if (taken)
        continue;

      if (match_fn)
        {
          /* Hand the candidate to the caller before claiming it: the
             callback reads the device (its config space, its registers)
             to decide whether this is the one to drive, and a candidate
             it rejects must stay exactly as it was.  */
          if (dev->regions[0].is_IO == 0)
            {
              fprintf (stderr, "%s: BAR0 of %s is not an I/O region "
                       "(type %u); the legacy register layout this "
                       "driver uses is only guaranteed on a legacy PCI "
                       "bus (pc machine, disable-legacy=off)\n",
                       v->name, name, dev->regions[0].is_IO);
              continue;
            }
          v->dev = dev;
          v->io_base = dev->regions[0].base_addr;
          v->io_size = dev->regions[0].size;
          err = virtio_pci_enable_io (v);
          if (err)
            {
              fprintf (stderr, "%s: cannot use the I/O BAR of %s: %s\n",
                       v->name, name, strerror (err));
              v->dev = NULL;
              return err;
            }
          if (!match_fn (v, arg))
            {
              /* Not the device the caller wants: leave it alone. */
              v->dev = NULL;
              continue;
            }
        }

      err = 0;
      break;
    }
  pci_iterator_destroy (iter);

  if (dev == NULL || err != 0)
    {
      /* With an exclude list the caller enumerates disks and expects
         ENODEV as the normal "no more disks" end.  A matching callback
         reports what it was looking for itself.  */
      if (nexclude == 0 && !match_fn)
        fprintf (stderr,
                 "%s: no %s device found (%d PCI devices scanned, %d virtio)\n",
                 v->name, v->name, scanned, virtio);
      v->dev = NULL;
      return ENODEV;
    }

  v->dev = dev;

  if (dev->regions[0].is_IO == 0)
    {
      fprintf (stderr,
               "%s: BAR0 is not an I/O region (type %u); the legacy "
               "register layout this driver uses is only guaranteed on a\n"
               "legacy PCI bus (pc machine, disable-legacy=off)\n",
               v->name, dev->regions[0].is_IO);
      return ENODEV;
    }
  v->io_base = dev->regions[0].base_addr;
  v->io_size = dev->regions[0].size;

  err = virtio_pci_enable (v);
  if (err)
    return err;
  v->probed = 1;

  /* Seed the MSI-X mirror from the device itself, not from local
     defaults: a takeover process (or a --status observer) starts with
     the mirror clear even when a dead predecessor left MSI-X enabled
     device-side, and every later config access, reset, and quiesce
     keys off this mirror.  Syncing here, once, at probe completion
     makes all of those paths correct without per-call observer syncs;
     the owning driver's own enable/disable keep the mirror
     authoritative from here on.  */
  virtio_pci_msix_sync_observer (v);

  fprintf (stderr,
           "%s: found %04x:%04x at %04x:%02x:%02x.%x, "
           "I/O BAR at 0x%llx size 0x%llx\n",
           v->name, dev->vendor_id, dev->device_id, dev->domain, dev->bus,
           dev->dev, dev->func, (unsigned long long) v->io_base,
           (unsigned long long) v->io_size);
  return 0;
}

error_t
virtio_pci_probe_ex (struct virtio_pci_dev *v, const char *override,
                     const char *const *exclude, int nexclude)
{
  return virtio_pci_probe_scan (v, override, exclude, nexclude, NULL, NULL);
}

error_t
virtio_pci_probe_match (struct virtio_pci_dev *v, const char *override,
                        virtio_pci_match_fn match_fn, void *arg)
{
  return virtio_pci_probe_scan (v, override, NULL, 0, match_fn, arg);
}

error_t
virtio_pci_probe (struct virtio_pci_dev *v, const char *override)
{
  return virtio_pci_probe_ex (v, override, NULL, 0);
}

/* Shared reset core for virtio_pci_reset and virtio_pci_quiesce: the
   two public names differ only in intent (bring-up failure cleanup vs.
   teardown before handler removal), the device sequence is identical.
   QEMU's status-zero reset drops the device's vectors but does NOT
   clear the PCI MSI-X enable or table; that only happens on a full
   device (system) reset.  So disable MSI-X explicitly first (the
   probe-seeded mirror knows about a predecessor's enable in takeover
   processes, and this process's own enable otherwise), which also
   stops new notifications, and only then reset the device.  The
   disable clears the mirror, so the config base each side uses agrees
   again.  */
static uint8_t
virtio_pci_status_rd (struct virtio_pci_dev *v)
{
  if (v->transport == VIRTIO_TRANSPORT_KIND_MODERN)
    return *(volatile uint8_t *) (v->modern_common + VIRTIO_PCIRC_DEVICE_STATUS);
  return virtio_pci_inb (v, VIRTIO_PCI_STATUS);
}

static void
virtio_pci_status_wr (struct virtio_pci_dev *v, uint8_t val)
{
  if (v->transport == VIRTIO_TRANSPORT_KIND_MODERN)
    *(volatile uint8_t *) (v->modern_common + VIRTIO_PCIRC_DEVICE_STATUS) = val;
  else
    virtio_pci_outb (v, VIRTIO_PCI_STATUS, val);
}

static void
virtio_pci_reset_device (struct virtio_pci_dev *v)
{
  /* See struct virtio_pci_dev.probed: bring-up failure paths reset a
     struct whose probe may have failed before any register was valid.  */
  if (!v->probed)
    return;
  if (v->msix_enabled)
    virtio_pci_msix_disable (v);
  virtio_pci_status_wr (v, 0);
  if (v->transport == VIRTIO_TRANSPORT_KIND_MODERN)
    {
      /* Modern reset is a full device reset: poll until status reads 0.  */
      int i;

      for (i = 0; i < 100; i++)
        {
          if (virtio_pci_status_rd (v) == 0)
            break;
          usleep (1000);
        }
      v->msix_enabled = 0;
    }
  else
    usleep (10 * 1000);
}

/* Reset, ACKNOWLEDGE, DRIVER.  */
void
virtio_pci_reset (struct virtio_pci_dev *v)
{
  virtio_pci_reset_device (v);
}

void
virtio_pci_set_driver (struct virtio_pci_dev *v)
{
  virtio_pci_status_wr (v, VIRTIO_S_ACKNOWLEDGE);
  virtio_pci_status_wr (v, VIRTIO_S_ACKNOWLEDGE | VIRTIO_S_DRIVER);
}

error_t
virtio_pci_driver_ok (struct virtio_pci_dev *v)
{
  virtio_pci_status_wr (v, VIRTIO_S_ACKNOWLEDGE | VIRTIO_S_DRIVER
                           | VIRTIO_S_DRIVER_OK);
  /* The device does not acknowledge DRIVER_OK; the readback only proves the
     bits are writable and readable.  */
  if ((virtio_pci_status_rd (v)
       & (VIRTIO_S_ACKNOWLEDGE | VIRTIO_S_DRIVER | VIRTIO_S_DRIVER_OK))
      != (VIRTIO_S_ACKNOWLEDGE | VIRTIO_S_DRIVER | VIRTIO_S_DRIVER_OK))
    return EIO;
  return 0;
}

/* Teardown-side mirror of the handshake: writing 0 to the status register
   is the legacy-virtio device reset.  QEMU answers by clearing the ISR
   register and deasserting INTx, so no new interrupt from this device can
   be raised or delivered after this point.  This must precede IRQ handler
   removal, mirroring the reset-then-free-interrupts order of NetBSD's
   virtio_child_detach and Linux's virtio_dev_remove.  */
void
virtio_pci_quiesce (struct virtio_pci_dev *v)
{
  virtio_pci_reset_device (v);
}

uint32_t
virtio_pci_read_host_features (struct virtio_pci_dev *v)
{
  if (v->transport == VIRTIO_TRANSPORT_KIND_MODERN)
    return (uint32_t) virtio_pci_read_host_features64 (v);
  return virtio_pci_inl (v, VIRTIO_PCI_HOST_FEATURES);
}

void
virtio_pci_set_guest_features (struct virtio_pci_dev *v, uint32_t features)
{
  if (v->transport == VIRTIO_TRANSPORT_KIND_MODERN)
    /* Modern negotiation must include VIRTIO_F_VERSION_1 (bit 32); legacy
       callers passing only low features would otherwise silently produce
       an invalid modern negotiation.  Inject it here so every existing
       driver is correct in modern mode without changes.  */
    virtio_pci_set_guest_features64 (v, features | VIRTIO_F_VERSION_1);
  else
    virtio_pci_outl (v, VIRTIO_PCI_GUEST_FEATURES, features);
}

uint32_t
virtio_pci_read_guest_features (struct virtio_pci_dev *v)
{
  if (v->transport == VIRTIO_TRANSPORT_KIND_MODERN)
    {
      uint32_t lo;

      *(volatile uint32_t *) (v->modern_common + VIRTIO_PCIRC_GUEST_FEATURE_SELECT) = 0;
      lo = *(volatile uint32_t *) (v->modern_common + VIRTIO_PCIRC_GUEST_FEATURE);
      return lo;
    }
  return virtio_pci_inl (v, VIRTIO_PCI_GUEST_FEATURES);
}

uint8_t
virtio_pci_read_isr (struct virtio_pci_dev *v)
{
  if (v->transport == VIRTIO_TRANSPORT_KIND_MODERN)
    {
      /* ISR capability is a byte register; generation bump on config bits.  */
      uint8_t isr = v->modern_isr ? *(volatile uint8_t *) v->modern_isr : 0;
      uint8_t gen = *(volatile uint8_t *)
          (v->modern_common + VIRTIO_PCIRC_CONFIG_GENERATION);

      if (gen != v->modern_config_generation)
        {
          v->modern_config_generation = gen;
          isr |= VIRTIO_PCI_ISR_CONFIG;
        }
      return isr;
    }
  return virtio_pci_inb (v, VIRTIO_PCI_ISR);
}

/* The device status register: zero until a driver sets ACKNOWLEDGE, so
   a non-zero value means the device is already being driven.  */
uint8_t
virtio_pci_read_status (struct virtio_pci_dev *v)
{
  return virtio_pci_status_rd (v);
}

uint32_t
virtio_pci_read_config (struct virtio_pci_dev *v, int off)
{
  if (v->transport == VIRTIO_TRANSPORT_KIND_MODERN)
    return *(volatile uint32_t *) (v->modern_device_cfg + off);
  return virtio_pci_inl (v, virtio_pci_config_off (v) + off);
}

void
virtio_pci_write_config (struct virtio_pci_dev *v, int off, uint32_t val)
{
  if (v->transport == VIRTIO_TRANSPORT_KIND_MODERN)
    *(volatile uint32_t *) (v->modern_device_cfg + off) = val;
  else
    virtio_pci_outl (v, virtio_pci_config_off (v) + off, val);
}

uint16_t
virtio_pci_read_queue_num (struct virtio_pci_dev *v)
{
  if (v->transport == VIRTIO_TRANSPORT_KIND_MODERN)
    return *(volatile uint16_t *) (v->modern_common + VIRTIO_PCIRC_QUEUE_SIZE);
  return virtio_pci_inw (v, VIRTIO_PCI_QUEUE_NUM);
}

uint32_t
virtio_pci_read_queue_pfn (struct virtio_pci_dev *v)
{
  /* Modern has no QUEUE_PFN (explicit desc/avail/used addresses are
     programmed by queue setup); this legacy-only accessor returns 0 on a
     modern device rather than a fabricated PFN.  */
  if (v->transport == VIRTIO_TRANSPORT_KIND_MODERN)
    return 0;
  return virtio_pci_inl (v, VIRTIO_PCI_QUEUE_PFN);
}

/* Legacy-only builds deliberately do not call the MSI-X capability
   getter: the getter and its record may be absent from the system
   libpciaccess they are meant to run against.  Observer sync instead
   walks the standard capability list through the older cfg_read API,
   which is enough to find the enable bit without the new record.  */
#if !VIRTIO_MSIX_ENABLED_BUILD
#define PCI_CAP_POINTER_OFFSET 0x34
#define PCI_CAP_ID_MSIX 0x11

static int
virtio_pci_find_msix_capability (struct virtio_pci_dev *v)
{
  uint8_t cap_offset;
  int steps;

  if (!v->dev
      || pci_device_cfg_read_u8 (v->dev, &cap_offset,
                                 PCI_CAP_POINTER_OFFSET))
    return 0;
  /* Mirror libpciaccess's bound: 48 four-byte-aligned capabilities is
     the most that can fit after the 64-byte header, so more steps are
     necessarily a cycle rather than a longer legitimate list.  */
  for (steps = 0; cap_offset && steps < 48; steps++)
    {
      uint8_t cap_id;
      uint8_t next_offset;

      if (pci_device_cfg_read_u8 (v->dev, &cap_id, cap_offset)
          || pci_device_cfg_read_u8 (v->dev, &next_offset, cap_offset + 1))
        return 0;
      if (cap_id == PCI_CAP_ID_MSIX)
        return cap_offset;
      cap_offset = next_offset;
    }
  return 0;
}
#endif

#if VIRTIO_MSIX_ENABLED_BUILD
/* The --device slot strings the drivers print name the device; the
   capability itself is library state filled at pci_device_probe time
   (best-effort) and re-queried here.  A NULL answer means no MSI-X
   capability was parsed: INTx only, never an error.  */
static const struct pci_msix_info *
virtio_pci_msix_cap (struct virtio_pci_dev *v)
{
  if (!v->dev)
    return NULL;
  return pci_device_get_msix_info (v->dev);
}
#endif

int
virtio_pci_msix_usable (struct virtio_pci_dev *v)
{
#if VIRTIO_MSIX_ENABLED_BUILD
  const struct pci_msix_info *msix;
  const char *force_intx;

  /* Regression switch: VIRTIO_FORCE_INTX=1 keeps the old path testable
     now that MSI-X is the default. */
  force_intx = getenv ("VIRTIO_FORCE_INTX");
  if (force_intx && force_intx[0]
      && (force_intx[0] == '1' || force_intx[0] == 't'
          || force_intx[0] == 'T' || force_intx[0] == 'y'
          || force_intx[0] == 'Y'))
    return 0;

  /* Already enabled (probe-seeded takeover state this process has not
     reset yet): usable() must refuse so the caller does not install an
     INTx handler against a device that delivers only MSI-X.  Normal
     bring-up resets first, which clears the mirror via disable.  */
  if (v->msix_enabled)
    return 0;

  msix = virtio_pci_msix_cap (v);
  if (!msix)
    return 0;
  if (msix->table_bir >= 6 || msix->table_size < 1)
    return 0;
  if (v->dev->regions[msix->table_bir].is_IO)
    return 0;
  if (msix->table_offset + PCI_MSIX_ENTRY_SIZE
      > v->dev->regions[msix->table_bir].size)
    return 0;
  /* The Hurd backend maps via vm_map with the table offset as the
     object offset; vm_map requires page alignment.  QEMU places the
     table at BAR+0, but reject a misaligned table here (falling back
     to INTx) instead of failing the map at enable time or, worse,
     programming the wrong entry.  */
  if ((msix->table_offset & 0xfff) != 0)
    return 0;
  return 1;
#else
  (void) v;
  return 0;
#endif
}

void
virtio_pci_msix_sync_observer (struct virtio_pci_dev *v)
{
  uint16_t flags;
  int cap_offset;

  v->msix_enabled = 0;
#if VIRTIO_MSIX_ENABLED_BUILD
  {
    const struct pci_msix_info *msix = virtio_pci_msix_cap (v);

    if (!msix)
      return;
    cap_offset = (int) msix->config_offset;
  }
#else
  cap_offset = virtio_pci_find_msix_capability (v);
  if (!cap_offset)
    return;
#endif
  if (pci_device_cfg_read_u16 (v->dev, &flags,
                               cap_offset + PCI_MSIX_FLAGS_REL_OFFSET) == 0
      && (flags & PCI_MSIX_FLAGS_ENABLE))
    v->msix_enabled = 1;
}

#if VIRTIO_MSIX_ENABLED_BUILD
/* Map the single MSI-X table entry this driver programs (entry 0).
   The mapping is kept for the enabled lifetime and dropped by disable.
   usable() has already rejected a non-page-aligned table offset, and
   QEMU places the table at BAR+0, so the 16-byte range sits at the
   start of a mapped page.  */
static error_t
virtio_pci_msix_map_table (struct virtio_pci_dev *v)
{
  const struct pci_msix_info *msix = v->msix_info;
  pciaddr_t base;
  void *table = NULL;
  error_t err;

  if (v->msix_table)
    return 0;
  base = v->dev->regions[msix->table_bir].base_addr + msix->table_offset;
  err = pci_device_map_range (v->dev, base, PCI_MSIX_ENTRY_SIZE,
                              PCI_DEV_MAP_FLAG_WRITABLE, &table);
  if (err || !table)
    {
      fprintf (stderr, "%s: cannot map MSI-X table (BAR%u base 0x%llx): %s\n",
               v->name, msix->table_bir, (unsigned long long) base,
               strerror (err ? err : EIO));
      return err ? err : EIO;
    }
  v->msix_table = table;
  v->msix_table_size = PCI_MSIX_ENTRY_SIZE;
  return 0;
}

static void
virtio_pci_msix_unmap_table (struct virtio_pci_dev *v)
{
  if (!v->msix_table)
    return;
  pci_device_unmap_range (v->dev, (void *) v->msix_table,
                          v->msix_table_size);
  v->msix_table = NULL;
  v->msix_table_size = 0;
}

error_t
virtio_pci_msix_enable (struct virtio_pci_dev *v, uint32_t addr_lo,
                        uint32_t addr_hi, uint32_t data,
                        const uint16_t *queues, size_t nqueues)
{
  const struct pci_msix_info *msix;
  volatile uint32_t *entry;
  uint16_t flags;
  size_t i;
  error_t err;

  if (v->transport == VIRTIO_TRANSPORT_KIND_MODERN)
    return virtio_pci_modern_msix_enable (v, addr_lo, addr_hi, data,
                                          queues, nqueues);
  if (v->msix_enabled)
    return EBUSY;
  /* The recorded-queue array bounds what disable can clear; programming
     vectors beyond it would leave stale assignments behind.  The
     install path already bounds nqueues to VIRTIO_IRQ_MAX_QUEUES (the
     same 8), so this only fires on a direct transport caller.  */
  if (nqueues > 8)
    return EINVAL;
  msix = virtio_pci_msix_cap (v);
  if (!msix)
    return ENODEV;
  v->msix_info = msix;

  err = virtio_pci_msix_map_table (v);
  if (err)
    return err;

  /* Read the flags once: the enable write below must preserve the
     table-size field, and the disable path needs the same base.  */
  err = pci_device_cfg_read_u16 (v->dev, &flags,
                                 msix->config_offset
                                 + PCI_MSIX_FLAGS_REL_OFFSET);
  if (err)
    {
      virtio_pci_msix_unmap_table (v);
      return err;
    }

  /* Program entry 0 masked, then unmask: address/data must be stable
     before the device can raise the vector.  Writes go through the
     volatile table pointer so they reach MMIO in order on x86.  */
  entry = v->msix_table;
  entry[3] = PCI_MSIX_ENTRY_MASKED;
  entry[0] = addr_lo;
  entry[1] = addr_hi;
  entry[2] = data;
  __sync_synchronize ();
  entry[3] = 0;

  /* Enable MSI-X and clear the function mask BEFORE writing any virtio
     vector register: QEMU dispatches BAR0 offsets 20/22 as the vector
     registers only while its msix_enabled is set; earlier writes land
     in device config space and the vectors stay NO_VECTOR.  The mirror
     flag flips first so every config access from here on uses the
     shifted base.  */
  flags = (uint16_t) ((flags & ~PCI_MSIX_FLAGS_MASKALL)
                      | PCI_MSIX_FLAGS_ENABLE);
  err = pci_device_cfg_write_u16 (v->dev, flags,
                                  msix->config_offset
                                  + PCI_MSIX_FLAGS_REL_OFFSET);
  if (err)
    {
      entry[3] = PCI_MSIX_ENTRY_MASKED;
      virtio_pci_msix_unmap_table (v);
      return err;
    }
  v->msix_enabled = 1;
  /* Record the assigned queues before programming any vector: if a
     readback below fails, the rollback disable must be able to clear
     exactly the vectors this enable touched, including clearing a
     queue whose write already landed before the failing one.  The
     caller's bound is VIRTIO_IRQ_MAX_QUEUES (8), matching the array.  */
  v->msix_nqueues = nqueues;
  for (i = 0; i < v->msix_nqueues; i++)
    v->msix_queues[i] = queues[i];

  /* Config vector and every queue vector to entry 0 (single-vector v1).
     A queue not raised here keeps NO_VECTOR and simply never notifies;
     the drivers raise every queue they install.  */
  virtio_pci_outw (v, VIRTIO_MSI_CONFIG_VECTOR, 0);
  for (i = 0; i < nqueues; i++)
    {
      virtio_pci_outw (v, VIRTIO_PCI_QUEUE_SEL, queues[i]);
      virtio_pci_outw (v, VIRTIO_MSI_QUEUE_VECTOR, 0);
    }

  /* Readback proves the writes took: QEMU stores NO_VECTOR back for an
     out-of-range assignment, and a vector that never landed would mean
     silent loss of every completion notification.  On mismatch fall
     back: the disable below clears the vectors, masks the function,
     and restores the INTx-capable config base.  */
  {
    uint16_t config_vector = virtio_pci_inw (v, VIRTIO_MSI_CONFIG_VECTOR);

    if (config_vector != 0)
      {
        fprintf (stderr, "%s: MSI-X config vector readback is %u, not 0; "
                 "falling back to INTx\n",
                 v->name, config_vector);
        virtio_pci_msix_disable (v);
        return EIO;
      }
  }
  for (i = 0; i < nqueues; i++)
    {
      uint16_t queue_vector;

      virtio_pci_outw (v, VIRTIO_PCI_QUEUE_SEL, queues[i]);
      queue_vector = virtio_pci_inw (v, VIRTIO_MSI_QUEUE_VECTOR);
      if (queue_vector != 0)
        {
          fprintf (stderr, "%s: MSI-X queue %u vector readback is %u, not 0; "
                   "falling back to INTx\n",
                   v->name, queues[i], queue_vector);
          virtio_pci_msix_disable (v);
          return EIO;
        }
    }

  fprintf (stderr, "%s: MSI-X active (cap 0x%x, entry 0, addr 0x%08x data 0x%08x)\n",
           v->name, msix->config_offset, addr_lo, data);
  return 0;
}

void
virtio_pci_msix_disable (struct virtio_pci_dev *v)
{
  const struct pci_msix_info *msix = v->msix_info;
  uint16_t flags;

  if (v->transport == VIRTIO_TRANSPORT_KIND_MODERN)
    {
      virtio_pci_modern_msix_disable (v);
      return;
    }
  if (!v->msix_enabled)
    return;

  /* Vectors to NO_VECTOR first (still at the MSI-X offsets), then the
     function mask + disable: with MSI-X disabled QEMU falls back to
     delivering on the INTx line, which is exactly the state the INTx
     install below expects.  The table entry is masked last, while the
     mapping still exists.  Queue vectors recorded at enable time are
     cleared too, so a disable without a following device reset (the
     install-failure rollback) leaves no stale vectors behind.  */
  virtio_pci_outw (v, VIRTIO_MSI_CONFIG_VECTOR, VIRTIO_MSI_NO_VECTOR);
  {
    size_t i;

    for (i = 0; i < v->msix_nqueues; i++)
      {
        virtio_pci_outw (v, VIRTIO_PCI_QUEUE_SEL, v->msix_queues[i]);
        virtio_pci_outw (v, VIRTIO_MSI_QUEUE_VECTOR, VIRTIO_MSI_NO_VECTOR);
      }
  }
  if (msix)
    {
      /* The flags read preserves the read-only table-size field.  If it
         fails, still attempt the write with the mask+disable bits
         forced over a zero base: a flags word with a clobbered size
         field is recoverable (the size is read-only in hardware),
         whereas skipping the write leaves QEMU delivering MSI-X to a
         freed vector while this mirror already claims INTx -- every
         later config access then lands 4 bytes off.  Log loudly either
         way so a desync is diagnosable from the serial log.  */
      error_t rerr = pci_device_cfg_read_u16 (v->dev, &flags,
                                              msix->config_offset
                                              + PCI_MSIX_FLAGS_REL_OFFSET);
      error_t werr;

      if (rerr)
        {
          fprintf (stderr, "%s: WARNING: MSI-X flags read failed (%s) "
                   "during disable; writing mask+disable over zero base\n",
                   v->name, strerror (rerr));
          flags = 0;
        }
      flags = (uint16_t) ((flags | PCI_MSIX_FLAGS_MASKALL)
                          & ~PCI_MSIX_FLAGS_ENABLE);
      werr = pci_device_cfg_write_u16 (v->dev, flags,
                                       msix->config_offset
                                       + PCI_MSIX_FLAGS_REL_OFFSET);
      if (werr)
        fprintf (stderr, "%s: WARNING: MSI-X disable write failed (%s); "
                 "device may still deliver MSI-X to a released vector\n",
                 v->name, strerror (werr));
    }
  if (v->msix_table)
    v->msix_table[3] = PCI_MSIX_ENTRY_MASKED;
  v->msix_enabled = 0;
  v->msix_nqueues = 0;
  virtio_pci_msix_unmap_table (v);
}
#else /* !VIRTIO_MSIX_ENABLED_BUILD */
/* Keep the transport symbols and ABI in legacy-only builds, but never
   enable or assign MSI-X vectors.  Disable (below) still performs the
   device-side mask+disable for takeover cleanup, using only the older
   cfg APIs, and always clears the local mirror.  */
error_t
virtio_pci_msix_enable (struct virtio_pci_dev *v, uint32_t addr_lo,
                        uint32_t addr_hi, uint32_t data,
                        const uint16_t *queues, size_t nqueues)
{
  (void) v; (void) addr_lo; (void) addr_hi; (void) data;
  (void) queues; (void) nqueues;
  return ENOTSUP;
}

void
virtio_pci_msix_disable (struct virtio_pci_dev *v)
{
  /* Device-side disable with only pre-MSI-X cfg APIs: find the
     capability by walking the list (no getter, no table mapping),
     clear the config vector, then mask+disable.  This matters for
     takeover: reset/quiesce call disable whenever the probe-seeded
     mirror is set, including when a dead predecessor left MSI-X
     enabled.  Without the device-side write the device keeps
     delivering MSI-X (INTx dead) while this process installs an INTx
     handler and waits forever.  Per-queue vectors from the predecessor
     are not cleared (their list is unknown here); the status reset
     that follows in reset/quiesce drops the device's vectors, and
     with MSI-X disabled QEMU falls back to the INTx line.  The mirror
     clears regardless, so config reads use the INTx base again.  */
  int cap_offset = virtio_pci_find_msix_capability (v);

  if (v->msix_enabled && cap_offset)
    {
      uint16_t flags;
      error_t err;

      virtio_pci_outw (v, VIRTIO_MSI_CONFIG_VECTOR, VIRTIO_MSI_NO_VECTOR);
      err = pci_device_cfg_read_u16 (v->dev, &flags,
                                     cap_offset + PCI_MSIX_FLAGS_REL_OFFSET);
      if (err)
        {
          fprintf (stderr, "%s: WARNING: MSI-X flags read failed (%s) "
                   "during legacy disable; writing mask+disable over "
                   "zero base\n", v->name, strerror (err));
          flags = 0;
        }
      flags = (uint16_t) ((flags | PCI_MSIX_FLAGS_MASKALL)
                          & ~PCI_MSIX_FLAGS_ENABLE);
      err = pci_device_cfg_write_u16 (v->dev, flags,
                                      cap_offset + PCI_MSIX_FLAGS_REL_OFFSET);
      if (err)
        fprintf (stderr, "%s: WARNING: legacy MSI-X disable write failed "
                 "(%s); device may still deliver MSI-X\n",
                 v->name, strerror (err));
    }
  v->msix_enabled = 0;
  v->msix_nqueues = 0;
}
#endif /* VIRTIO_MSIX_ENABLED_BUILD */
