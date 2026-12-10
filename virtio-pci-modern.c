/* Modern (virtio 1.x) virtio-pci transport: capability discovery, MMIO
   common config, queue setup/notify, ISR capability, both interrupt modes.
   See stuff/virtio_modern_plan.md.  Legacy transport code stays in
   virtio-pci.c; this file binds into struct virtio_pci_dev when the modern
   probe claims a device.  */

#include <errno.h>
#include <pciaccess.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "virtio-pci-modern.h"

/* One discovered virtio vendor capability.  */
struct modern_cap
{
  uint8_t type;
  uint8_t bar;
  uint64_t offset;
  uint64_t length;
  uint32_t notify_mult; /* NOTIFY_CFG only: read during the walk */
};

static uint16_t
modern_common_rd16 (struct virtio_pci_dev *v, int off)
{
  return *(volatile uint16_t *) (v->modern_common + off);
}

static void
modern_common_wr16 (struct virtio_pci_dev *v, int off, uint16_t val)
{
  *(volatile uint16_t *) (v->modern_common + off) = val;
}

static uint32_t
modern_common_rd32 (struct virtio_pci_dev *v, int off)
{
  return *(volatile uint32_t *) (v->modern_common + off);
}

static void
modern_common_wr32 (struct virtio_pci_dev *v, int off, uint32_t val)
{
  *(volatile uint32_t *) (v->modern_common + off) = val;
}

static uint8_t
modern_common_rd8 (struct virtio_pci_dev *v, int off)
{
  return *(volatile uint8_t *) (v->modern_common + off);
}

static void
modern_common_wr8 (struct virtio_pci_dev *v, int off, uint8_t val)
{
  *(volatile uint8_t *) (v->modern_common + off) = val;
}

/* Walk the vendor capability list (PCI_CAP_ID_VNDR 0x09 via cap pointer
   0x34), bounded at 48 steps like libpciaccess.  Fills CAPS (at most
   MAX_CAPS), returns count or a negative error.  */
#define PCI_CAP_POINTER_OFFSET 0x34
#define PCI_CAP_ID_VNDR 0x09
#define MODERN_MAX_CAPS 16

static int
modern_walk_caps (struct pci_device *dev, struct modern_cap *caps, int max)
{
  uint8_t off;
  int n = 0, steps;

  if (pci_device_cfg_read_u8 (dev, &off, PCI_CAP_POINTER_OFFSET))
    return -1;
  for (steps = 0; off && steps < 48; steps++)
    {
      uint8_t id, next, len, type, bar;
      uint32_t offset32, length32;

      if (pci_device_cfg_read_u8 (dev, &id, off) || id != PCI_CAP_ID_VNDR)
        {
          /* Non-vendor cap in the list: follow its next pointer.  */
          if (pci_device_cfg_read_u8 (dev, &next, off + 1))
            return -1;
          off = next;
          continue;
        }
      if (pci_device_cfg_read_u8 (dev, &next, off + 1)
          || pci_device_cfg_read_u8 (dev, &len, off + 2)
          || pci_device_cfg_read_u8 (dev, &type, off + 3)
          || pci_device_cfg_read_u8 (dev, &bar, off + 4)
          || pci_device_cfg_read_u32 (dev, &offset32, off + 8)
          || pci_device_cfg_read_u32 (dev, &length32, off + 12))
        return -1;
      (void) len;
      if (n < max)
        {
          caps[n].type = type;
          caps[n].bar = bar;
          caps[n].offset = offset32;
          caps[n].length = length32;
          caps[n].notify_mult = 0;
          if (type == VIRTIO_PCI_CAP_NOTIFY_CFG)
            {
              uint32_t mult = 0;

              if (!pci_device_cfg_read_u32 (dev, &mult, off + 16))
                caps[n].notify_mult = mult;
            }
          /* cap64 hi halves when cap_len covers them (len >= 24).  */
          if (len >= 24)
            {
              uint32_t oh, lh;

              if (!pci_device_cfg_read_u32 (dev, &oh, off + 16)
                  && !pci_device_cfg_read_u32 (dev, &lh, off + 20))
                {
                  caps[n].offset |= (uint64_t) oh << 32;
                  caps[n].length |= (uint64_t) lh << 32;
                }
            }
          n++;
        }
      off = next;
    }
  return n;
}

static const struct modern_cap *
modern_find_cap (const struct modern_cap *caps, int n, uint8_t type)
{
  int i;

  for (i = 0; i < n; i++)
    if (caps[i].type == type)
      return &caps[i];
  return NULL;
}

static error_t
modern_map_region (struct virtio_pci_dev *v, const struct modern_cap *cap,
                   volatile uint8_t **out, uint64_t *out_len)
{
  pciaddr_t base;
  void *map = NULL;
  uint64_t len = cap->length < 0x1000 ? 0x1000 : cap->length;
  error_t err;

  if (cap->bar >= 6)
    return ENODEV;
  if (v->dev->regions[cap->bar].is_IO)
    return ENODEV;
  base = v->dev->regions[cap->bar].base_addr + cap->offset;
  err = pci_device_map_range (v->dev, base, len,
                              PCI_DEV_MAP_FLAG_WRITABLE, &map);
  if (err || !map)
    return err ? err : EIO;
  *out = map;
  *out_len = len;
  return 0;
}

static void
modern_slot_name (struct pci_device *dev, char *name, size_t cap)
{
  snprintf (name, cap, "%04x:%02x:%02x.%x",
            dev->domain, dev->bus, dev->dev, dev->func);
}

static error_t
modern_claim (struct virtio_pci_dev *v, struct pci_device *dev,
              const struct modern_cap *caps, int ncaps,
              const char *slot)
{
  const struct modern_cap *common, *notify, *isr, *dcfg;
  error_t err;

  common = modern_find_cap (caps, ncaps, VIRTIO_PCI_CAP_COMMON_CFG);
  notify = modern_find_cap (caps, ncaps, VIRTIO_PCI_CAP_NOTIFY_CFG);
  isr = modern_find_cap (caps, ncaps, VIRTIO_PCI_CAP_ISR_CFG);
  dcfg = modern_find_cap (caps, ncaps, VIRTIO_PCI_CAP_DEVICE_CFG);
  if (!common || !notify || !dcfg)
    {
      fprintf (stderr, "%s: %s lacks modern virtio caps "
               "(common=%p notify=%p device=%p)\n",
               v->name, slot, (void *) common, (void *) notify, (void *) dcfg);
      return ENODEV;
    }

  v->dev = dev;
  err = modern_map_region (v, common, &v->modern_common, &v->modern_common_len);
  if (err)
    goto fail;
  err = modern_map_region (v, notify, &v->modern_notify, &v->modern_notify_len);
  if (err)
    goto fail;
  if (isr)
    {
      err = modern_map_region (v, isr, &v->modern_isr, &v->modern_isr_len);
      if (err)
        goto fail;
    }
  err = modern_map_region (v, dcfg, &v->modern_device_cfg, &v->modern_device_cfg_len);
  if (err)
    goto fail;

  v->modern_notify_mult = notify->notify_mult ? notify->notify_mult : 1;
  v->modern_num_queues = modern_common_rd16 (v, VIRTIO_PCIRC_NUM_QUEUES);
  /* Seed the generation cache so a predecessor's config changes do not
     synthesize a spurious first-interrupt config wakeup.  */
  v->modern_config_generation =
      modern_common_rd8 (v, VIRTIO_PCIRC_CONFIG_GENERATION);

  /* Bus mastering for DMA; I/O space unused in modern mode.  */
  {
    uint16_t cmd = 0;

    err = pci_device_cfg_read_u16 (dev, &cmd, 0x04);
    if (!err)
      {
        cmd |= 0x4; /* PCI_COMMAND_MASTER */
        err = pci_device_cfg_write_u16 (dev, cmd, 0x04);
      }
    if (err)
      goto fail;
  }

  v->transport = VIRTIO_TRANSPORT_KIND_MODERN;
  v->probed = 1;
  v->msix_enabled = 0;
  v->msix_info = NULL;
  v->msix_table = NULL;
  v->msix_table_size = 0;
  v->msix_nqueues = 0;
  virtio_pci_msix_sync_observer (v);
  return 0;

fail:
  /* Roll back partial mappings so a failed claim leaks nothing and
     leaves no dangling pointers for the next probe attempt.  */
  if (v->modern_device_cfg)
    {
      pci_device_unmap_range (v->dev, (void *) v->modern_device_cfg, v->modern_device_cfg_len);
      v->modern_device_cfg = NULL;
    }
  if (v->modern_isr)
    {
      pci_device_unmap_range (v->dev, (void *) v->modern_isr, v->modern_isr_len);
      v->modern_isr = NULL;
    }
  if (v->modern_notify)
    {
      pci_device_unmap_range (v->dev, (void *) v->modern_notify, v->modern_notify_len);
      v->modern_notify = NULL;
    }
  if (v->modern_common)
    {
      pci_device_unmap_range (v->dev, (void *) v->modern_common, v->modern_common_len);
      v->modern_common = NULL;
    }
  v->dev = NULL;
  v->probed = 0;
  return err;
}

static error_t
modern_probe_scan (struct virtio_pci_dev *v, const char *override,
                   const char *const *exclude, int nexclude, int want_modern_id)
{
  struct pci_slot_match match =
    { PCI_MATCH_ANY, PCI_MATCH_ANY, PCI_MATCH_ANY, PCI_MATCH_ANY, 0 };
  struct pci_device_iterator *iter;
  struct pci_device *dev;
  int scanned = 0, virtio = 0;
  error_t err;

  if (v->probed)
    return EBUSY;
  v->transport = VIRTIO_TRANSPORT_KIND_LEGACY;
  v->modern_common = v->modern_notify = v->modern_isr = v->modern_device_cfg = NULL;
  v->probed = 0;
  v->msix_enabled = 0;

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
      struct modern_cap caps[MODERN_MAX_CAPS];
      int ncaps, i, taken = 0;

      scanned++;
      err = pci_device_probe (dev);
      if (err)
        continue;
      if (dev->vendor_id != VIRTIO_VENDOR_REDHAT_QUMRANET)
        continue;
      virtio++;
      if (dev->device_id != (uint16_t) (want_modern_id ? 0x1040 + v->virtio_id
                                                       : 0x1000 + v->virtio_id))
        continue;
      modern_slot_name (dev, name, sizeof name);
      if (override && strcmp (name, override))
        continue;
      for (i = 0; exclude && i < nexclude; i++)
        if (!strcmp (name, exclude[i]))
          {
            taken = 1;
            break;
          }
      if (taken)
        continue;

      ncaps = modern_walk_caps (dev, caps, MODERN_MAX_CAPS);
      if (ncaps < 0)
        {
          fprintf (stderr, "%s: capability walk failed for %s\n", v->name, name);
          continue;
        }
      err = modern_claim (v, dev, caps, ncaps, name);
      if (err)
        {
          v->dev = NULL;
          v->probed = 0;
          continue;
        }
      pci_iterator_destroy (iter);
      fprintf (stderr, "%s: modern %04x:%04x at %s, %u queues, notify mult %u\n",
               v->name, dev->vendor_id, dev->device_id, name,
               v->modern_num_queues, v->modern_notify_mult);
      return 0;
    }
  pci_iterator_destroy (iter);
  if (nexclude == 0)
    fprintf (stderr, "%s: no modern %s device found (%d scanned, %d virtio)\n",
             v->name, v->name, scanned, virtio);
  v->dev = NULL;
  return ENODEV;
}

error_t
virtio_pci_modern_probe (struct virtio_pci_dev *v, const char *override)
{
  return modern_probe_scan (v, override, NULL, 0, 1);
}

error_t
virtio_pci_modern_probe_ex (struct virtio_pci_dev *v, const char *override,
                            const char *const *exclude, int nexclude)
{
  return modern_probe_scan (v, override, exclude, nexclude, 1);
}

/* ---- transport-dispatched helpers (called from virtio-pci.c) ---- */

/* Feature-window selects are shared device state: callers must not race
   negotiation against --status observers.  In practice negotiation happens
   single-threaded at bring-up before any consumer thread starts.  */
uint64_t
virtio_pci_read_host_features64 (struct virtio_pci_dev *v)
{
  if (v->transport == VIRTIO_TRANSPORT_KIND_MODERN)
    {
      uint32_t lo, hi;

      modern_common_wr32 (v, VIRTIO_PCIRC_DEVICE_FEATURE_SELECT, 0);
      lo = modern_common_rd32 (v, VIRTIO_PCIRC_DEVICE_FEATURE);
      modern_common_wr32 (v, VIRTIO_PCIRC_DEVICE_FEATURE_SELECT, 1);
      hi = modern_common_rd32 (v, VIRTIO_PCIRC_DEVICE_FEATURE);
      return ((uint64_t) hi << 32) | lo;
    }
  return virtio_pci_read_host_features (v);
}

void
virtio_pci_set_guest_features64 (struct virtio_pci_dev *v, uint64_t features)
{
  if (v->transport == VIRTIO_TRANSPORT_KIND_MODERN)
    {
      modern_common_wr32 (v, VIRTIO_PCIRC_GUEST_FEATURE_SELECT, 0);
      modern_common_wr32 (v, VIRTIO_PCIRC_GUEST_FEATURE, (uint32_t) features);
      modern_common_wr32 (v, VIRTIO_PCIRC_GUEST_FEATURE_SELECT, 1);
      modern_common_wr32 (v, VIRTIO_PCIRC_GUEST_FEATURE, (uint32_t) (features >> 32));
    }
  else
    virtio_pci_set_guest_features (v, (uint32_t) features);
}

error_t
virtio_pci_features_ok (struct virtio_pci_dev *v)
{
  uint8_t st;

  if (v->transport != VIRTIO_TRANSPORT_KIND_MODERN)
    return 0;
  st = modern_common_rd8 (v, VIRTIO_PCIRC_DEVICE_STATUS);
  st |= VIRTIO_S_FEATURES_OK;
  modern_common_wr8 (v, VIRTIO_PCIRC_DEVICE_STATUS, st);
  __sync_synchronize ();
  st = modern_common_rd8 (v, VIRTIO_PCIRC_DEVICE_STATUS);
  if (!(st & VIRTIO_S_FEATURES_OK))
    return EIO;
  return 0;
}

void
virtio_pci_queue_notify (struct virtio_pci_dev *v, uint16_t index)
{
  if (v->transport == VIRTIO_TRANSPORT_KIND_MODERN)
    {
      virtio_pci_modern_queue_notify (v, index);
    }
  else
    virtio_pci_outw (v, VIRTIO_PCI_QUEUE_NOTIFY, index);
}

/* Modern notify: write queue index to notify BAR at
   queue_notify_off * notify_off_multiplier.  queue_notify_off is read
   per queue at setup and cached in the queue struct by setup code via
   virtio_pci_modern_queue_notify_off().  */
uint32_t
virtio_pci_modern_queue_notify_off (struct virtio_pci_dev *v, uint16_t index)
{
  modern_common_wr16 (v, VIRTIO_PCIRC_QUEUE_SELECT, index);
  return modern_common_rd16 (v, VIRTIO_PCIRC_QUEUE_NOTIFY_OFF);
}

void
virtio_pci_modern_queue_notify (struct virtio_pci_dev *v, uint16_t index)
{
  uint32_t off = virtio_pci_modern_queue_notify_off (v, index)
                 * v->modern_notify_mult;

  *(volatile uint16_t *) (v->modern_notify + off) = index;
}

error_t
virtio_pci_modern_dump (struct virtio_pci_dev *v)
{
  if (v->transport != VIRTIO_TRANSPORT_KIND_MODERN)
    return ENODEV;
  fprintf (stderr, "%s: modern transport: num_queues=%u notify_mult=%u "
           "config_generation=%u host_features=0x%llx\n",
           v->name, v->modern_num_queues, v->modern_notify_mult,
           modern_common_rd8 (v, VIRTIO_PCIRC_CONFIG_GENERATION),
           (unsigned long long) virtio_pci_read_host_features64 (v));
  return 0;
}

error_t
virtio_transport_mode_parse (const char *value, enum virtio_transport_mode *mode)
{
  if (!value || !*value || !strcmp (value, "auto"))
    {
      *mode = VIRTIO_TRANSPORT_AUTO;
      return 0;
    }
  if (!strcmp (value, "legacy"))
    {
      *mode = VIRTIO_TRANSPORT_LEGACY;
      return 0;
    }
  if (!strcmp (value, "modern"))
    {
      *mode = VIRTIO_TRANSPORT_MODERN;
      return 0;
    }
  return EINVAL;
}

static const char *transport_argv_flag;

void
virtio_pci_set_transport_flag (const char *flag)
{
  transport_argv_flag = flag;
}

enum virtio_transport_mode
virtio_transport_mode_resolve (const char *flag)
{
  enum virtio_transport_mode mode;
  const char *env = getenv ("VIRTIO_TRANSPORT");

  if (flag && virtio_transport_mode_parse (flag, &mode) == 0)
    return mode;
  if (transport_argv_flag
      && virtio_transport_mode_parse (transport_argv_flag, &mode) == 0)
    return mode;
  if (env && virtio_transport_mode_parse (env, &mode) == 0)
    return mode;
  return VIRTIO_TRANSPORT_AUTO;
}

error_t
virtio_pci_probe_transport (struct virtio_pci_dev *v, const char *override,
                            enum virtio_transport_mode mode)
{
  error_t err;

  /* Keep the PCI device_id view consistent for legacy matching:
     v->device_id holds 0x1000+virtio_id for legacy drivers.  */
  if (mode == VIRTIO_TRANSPORT_MODERN)
    return virtio_pci_modern_probe (v, override);
  if (mode == VIRTIO_TRANSPORT_LEGACY)
    return virtio_pci_probe (v, override);

  /* AUTO: legacy if offered, else modern.  Legacy probe failure with
     ENODEV (no legacy device) falls through to modern; other errors
     (e.g. BAR type) also fall through so modern-only devices work.  */
  err = virtio_pci_probe (v, override);
  if (err == 0)
    return 0;
  {
    error_t merr = virtio_pci_modern_probe (v, override);

    if (merr == 0)
      return 0;
    return err;
  }
}

/* ---- modern single-vector MSI-X (entry 0) ---- */

#if VIRTIO_MSIX_ENABLED_BUILD
static error_t
modern_msix_map_table (struct virtio_pci_dev *v)
{
  const struct pci_msix_info *msix = v->msix_info;
  pciaddr_t base;
  void *table = NULL;
  error_t err;

  if (v->msix_table)
    return 0;
  base = v->dev->regions[msix->table_bir].base_addr + msix->table_offset;
  err = pci_device_map_range (v->dev, base, 16,
                              PCI_DEV_MAP_FLAG_WRITABLE, &table);
  if (err || !table)
    return err ? err : EIO;
  v->msix_table = table;
  v->msix_table_size = 16;
  return 0;
}

static void
modern_msix_unmap_table (struct virtio_pci_dev *v)
{
  if (!v->msix_table)
    return;
  pci_device_unmap_range (v->dev, (void *) v->msix_table, v->msix_table_size);
  v->msix_table = NULL;
  v->msix_table_size = 0;
}

error_t
virtio_pci_modern_msix_enable (struct virtio_pci_dev *v, uint32_t addr_lo,
                               uint32_t addr_hi, uint32_t data,
                               const uint16_t *queues, size_t nqueues)
{
  const struct pci_msix_info *msix;
  volatile uint32_t *entry;
  volatile uint8_t *cc = v->modern_common;
  uint16_t flags;
  size_t i;
  error_t err;

  if (v->msix_enabled)
    return EBUSY;
  if (nqueues > 8)
    return EINVAL;
  msix = pci_device_get_msix_info (v->dev);
  if (!msix)
    return ENODEV;
  v->msix_info = msix;

  err = modern_msix_map_table (v);
  if (err)
    return err;

  err = pci_device_cfg_read_u16 (v->dev, &flags,
                                 msix->config_offset + 2);
  if (err)
    {
      modern_msix_unmap_table (v);
      return err;
    }

  entry = v->msix_table;
  entry[3] = 1;
  entry[0] = addr_lo;
  entry[1] = addr_hi;
  entry[2] = data;
  __sync_synchronize ();
  entry[3] = 0;

  flags = (uint16_t) ((flags & ~0x4000) | 0x8000);
  err = pci_device_cfg_write_u16 (v->dev, flags,
                                  msix->config_offset + 2);
  if (err)
    {
      entry[3] = 1;
      modern_msix_unmap_table (v);
      return err;
    }
  v->msix_enabled = 1;
  v->msix_nqueues = nqueues;
  for (i = 0; i < nqueues; i++)
    v->msix_queues[i] = queues[i];

  *(volatile uint16_t *) (cc + VIRTIO_PCIRC_MSIX_CONFIG) = 0;
  for (i = 0; i < nqueues; i++)
    {
      *(volatile uint16_t *) (cc + VIRTIO_PCIRC_QUEUE_SELECT) = queues[i];
      *(volatile uint16_t *) (cc + VIRTIO_PCIRC_QUEUE_MSIX_VECTOR) = 0;
    }
  __sync_synchronize ();

  if (*(volatile uint16_t *) (cc + VIRTIO_PCIRC_MSIX_CONFIG) != 0)
    {
      virtio_pci_modern_msix_disable (v);
      return EIO;
    }
  for (i = 0; i < nqueues; i++)
    {
      uint16_t vec;

      *(volatile uint16_t *) (cc + VIRTIO_PCIRC_QUEUE_SELECT) = queues[i];
      vec = *(volatile uint16_t *) (cc + VIRTIO_PCIRC_QUEUE_MSIX_VECTOR);
      if (vec != 0)
        {
          virtio_pci_modern_msix_disable (v);
          return EIO;
        }
    }
  fprintf (stderr, "%s: modern MSI-X active (cap 0x%x, entry 0)\n",
           v->name, msix->config_offset);
  return 0;
}

void
virtio_pci_modern_msix_disable (struct virtio_pci_dev *v)
{
  const struct pci_msix_info *msix = v->msix_info;
  volatile uint8_t *cc = v->modern_common;
  uint16_t flags;
  size_t i;

  if (!v->msix_enabled)
    return;

  *(volatile uint16_t *) (cc + VIRTIO_PCIRC_MSIX_CONFIG) = 0xffff;
  for (i = 0; i < v->msix_nqueues; i++)
    {
      *(volatile uint16_t *) (cc + VIRTIO_PCIRC_QUEUE_SELECT) = v->msix_queues[i];
      *(volatile uint16_t *) (cc + VIRTIO_PCIRC_QUEUE_MSIX_VECTOR) = 0xffff;
    }
  if (msix)
    {
      error_t rerr = pci_device_cfg_read_u16 (v->dev, &flags,
                                              msix->config_offset + 2);
      error_t werr;

      if (rerr)
        {
          fprintf (stderr, "%s: WARNING: MSI-X flags read failed (%s) "
                   "during modern disable; writing mask+disable over zero base\n",
                   v->name, strerror (rerr));
          flags = 0;
        }
      flags = (uint16_t) ((flags | 0x4000) & ~0x8000);
      werr = pci_device_cfg_write_u16 (v->dev, flags,
                                       msix->config_offset + 2);
      if (werr)
        fprintf (stderr, "%s: WARNING: modern MSI-X disable write failed (%s)\n",
                 v->name, strerror (werr));
    }
  if (v->msix_table)
    v->msix_table[3] = 1;
  v->msix_enabled = 0;
  v->msix_nqueues = 0;
  modern_msix_unmap_table (v);
}
#else /* !VIRTIO_MSIX_ENABLED_BUILD */
/* Legacy-only build: never enable; disable performs the device-side
   mask+disable via the capability-walk helpers in virtio-pci.c by
   delegating to the legacy transport's disable (which in this build
   uses only pre-MSI-X cfg APIs).  The modern common-config vector
   fields are cleared first when the mirror is set.  */
error_t
virtio_pci_modern_msix_enable (struct virtio_pci_dev *v, uint32_t addr_lo,
                               uint32_t addr_hi, uint32_t data,
                               const uint16_t *queues, size_t nqueues)
{
  (void) v; (void) addr_lo; (void) addr_hi; (void) data;
  (void) queues; (void) nqueues;
  return ENOTSUP;
}

void
virtio_pci_modern_msix_disable (struct virtio_pci_dev *v)
{
  /* Legacy-only build: clear common-config vectors, then perform the
     PCI mask+disable through cfg-space walks available in this build.
     Deliberately do NOT call virtio_pci_msix_disable(): in this build it
     writes legacy BAR0 vector registers via port I/O, which is wrong on
     a modern (MMIO-only) device.  Mirrors the legacy transport's own
     takeover disable contract.  */
  if (v->msix_enabled && v->modern_common)
    {
      volatile uint8_t *cc = v->modern_common;
      size_t i;

      *(volatile uint16_t *) (cc + VIRTIO_PCIRC_MSIX_CONFIG) = 0xffff;
      for (i = 0; i < v->msix_nqueues; i++)
        {
          *(volatile uint16_t *) (cc + VIRTIO_PCIRC_QUEUE_SELECT) = v->msix_queues[i];
          *(volatile uint16_t *) (cc + VIRTIO_PCIRC_QUEUE_MSIX_VECTOR) = 0xffff;
        }
    }
  if (v->msix_enabled && v->dev)
    {
      /* Bounded standard-capability walk for MSI-X (0x11), then
         mask+disable flags at cap+2.  No getter needed.  */
      uint8_t cap_off = 0, off;
      int steps;

      if (!pci_device_cfg_read_u8 (v->dev, &off, 0x34))
        for (steps = 0; off && steps < 48; steps++)
          {
            uint8_t id, next;

            if (pci_device_cfg_read_u8 (v->dev, &id, off)
                || pci_device_cfg_read_u8 (v->dev, &next, off + 1))
              break;
            if (id == 0x11)
              {
                cap_off = off;
                break;
              }
            off = next;
          }
      if (cap_off)
        {
          uint16_t flags = 0;
          error_t err = pci_device_cfg_read_u16 (v->dev, &flags, cap_off + 2);

          if (err)
            {
              fprintf (stderr, "%s: WARNING: MSI-X flags read failed (%s) "
                       "during legacy modern disable; writing over zero base\n",
                       v->name, strerror (err));
              flags = 0;
            }
          flags = (uint16_t) ((flags | 0x4000) & ~0x8000);
          err = pci_device_cfg_write_u16 (v->dev, flags, cap_off + 2);
          if (err)
            fprintf (stderr, "%s: WARNING: legacy modern MSI-X disable "
                     "write failed (%s)\n", v->name, strerror (err));
        }
    }
  v->msix_enabled = 0;
  v->msix_nqueues = 0;
}
#endif /* VIRTIO_MSIX_ENABLED_BUILD */

/* Exclude/match variants for multi-device drivers (blk multi-disk, 9p
   tag matching).  Modern matching by tag is not applicable (9p tags are
   legacy config reads), so the match variant falls back to legacy probe
   in AUTO and fails cleanly in forced-modern mode.  Exclude list is
   honored by the scan.  */
error_t
virtio_pci_probe_transport_ex (struct virtio_pci_dev *v, const char *override,
                               const char *const *exclude, int nexclude,
                               enum virtio_transport_mode mode)
{
  if (mode == VIRTIO_TRANSPORT_MODERN)
    return virtio_pci_modern_probe_ex (v, override, exclude, nexclude);
  if (mode == VIRTIO_TRANSPORT_LEGACY)
    return virtio_pci_probe_ex (v, override, exclude, nexclude);
  {
    error_t err = virtio_pci_probe_ex (v, override, exclude, nexclude);

    if (err == 0)
      return 0;
    {
      error_t merr = virtio_pci_modern_probe_ex (v, override, exclude, nexclude);

      return merr == 0 ? 0 : err;
    }
  }
}
