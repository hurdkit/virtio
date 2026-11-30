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
#include <string.h>
#include <sys/io.h>
#include <unistd.h>

#include "virtio-pci.h"

#define PCI_REG_COMMAND 0x04
#define PCI_COMMAND_IO 0x1
#define PCI_COMMAND_MASTER 0x4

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

/* Reset, ACKNOWLEDGE, DRIVER.  */
void
virtio_pci_reset (struct virtio_pci_dev *v)
{
  /* See struct virtio_pci_dev.probed: bring-up failure paths reset a
     struct whose probe may have failed before any register was valid.  */
  if (!v->probed)
    return;
  virtio_pci_outb (v, VIRTIO_PCI_STATUS, 0);
  usleep (10 * 1000);
}

void
virtio_pci_set_driver (struct virtio_pci_dev *v)
{
  virtio_pci_outb (v, VIRTIO_PCI_STATUS, VIRTIO_S_ACKNOWLEDGE);
  virtio_pci_outb (v, VIRTIO_PCI_STATUS,
                   VIRTIO_S_ACKNOWLEDGE | VIRTIO_S_DRIVER);
}

error_t
virtio_pci_driver_ok (struct virtio_pci_dev *v)
{
  virtio_pci_outb (v, VIRTIO_PCI_STATUS,
                   VIRTIO_S_ACKNOWLEDGE | VIRTIO_S_DRIVER | VIRTIO_S_DRIVER_OK);
  /* The device does not acknowledge DRIVER_OK; the readback only proves the
     bits are writable and readable.  */
  if ((virtio_pci_inb (v, VIRTIO_PCI_STATUS)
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
  if (!v->probed)
    return;
  virtio_pci_outb (v, VIRTIO_PCI_STATUS, 0);
  usleep (10 * 1000);
}

uint32_t
virtio_pci_read_host_features (struct virtio_pci_dev *v)
{
  return virtio_pci_inl (v, VIRTIO_PCI_HOST_FEATURES);
}

void
virtio_pci_set_guest_features (struct virtio_pci_dev *v, uint32_t features)
{
  virtio_pci_outl (v, VIRTIO_PCI_GUEST_FEATURES, features);
}

uint32_t
virtio_pci_read_guest_features (struct virtio_pci_dev *v)
{
  return virtio_pci_inl (v, VIRTIO_PCI_GUEST_FEATURES);
}

uint8_t
virtio_pci_read_isr (struct virtio_pci_dev *v)
{
  return virtio_pci_inb (v, VIRTIO_PCI_ISR);
}

/* The device status register: zero until a driver sets ACKNOWLEDGE, so
   a non-zero value means the device is already being driven.  */
uint8_t
virtio_pci_read_status (struct virtio_pci_dev *v)
{
  return virtio_pci_inb (v, VIRTIO_PCI_STATUS);
}

uint32_t
virtio_pci_read_config (struct virtio_pci_dev *v, int off)
{
  return virtio_pci_inl (v, VIRTIO_PCI_CONFIG + off);
}

void
virtio_pci_write_config (struct virtio_pci_dev *v, int off, uint32_t val)
{
  virtio_pci_outl (v, VIRTIO_PCI_CONFIG + off, val);
}

uint16_t
virtio_pci_read_queue_num (struct virtio_pci_dev *v)
{
  return virtio_pci_inw (v, VIRTIO_PCI_QUEUE_NUM);
}

uint32_t
virtio_pci_read_queue_pfn (struct virtio_pci_dev *v)
{
  return virtio_pci_inl (v, VIRTIO_PCI_QUEUE_PFN);
}
