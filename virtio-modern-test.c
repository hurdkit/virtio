/* Modern virtio-pci transport selftest (M0/M1 gate, plan
   stuff/virtio_modern_plan.md).  Probes a modern-only device (default
   virtio-sound, virtio ID 25; override with --device=SLOT and
   --virtio-id=N), dumps capabilities/common config, runs the modern
   handshake to DRIVER_OK, sets up queues, and (with --exchange) submits
   one harmless control exchange: for sound, a PCM_INFO query.
   Exit 0 = PASS.  Also verifies --transport selection behaves.  */

#include <argp.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "virtio-pci.h"
#include "virtio-pci-modern.h"
#include "virtio-queue.h"

static const char *opt_device_slot;
static const char *opt_transport;
static int opt_virtio_id = 25; /* sound default */
static int opt_exchange;
static int opt_verbose;

static const char argp_doc[] = "virtio modern transport selftest";
static const struct argp_option options[] = {
  { "device", 'd', "SLOT", 0, "PCI slot (0000:00:05.0) instead of first match" },
  { "transport", 't', "MODE", 0, "auto|legacy|modern (default auto)" },
  { "virtio-id", 'i', "N", 0, "virtio device ID (default 25 = sound)" },
  { "exchange", 'x', 0, 0, "submit one harmless control exchange if known" },
  { "verbose", 'v', 0, 0, "verbose diagnostics" },
  { 0 }
};

static error_t
parse_opt (int key, char *arg, struct argp_state *state)
{
  (void) state;
  switch (key)
    {
    case 'd': opt_device_slot = arg; break;
    case 't': opt_transport = arg; break;
    case 'i': opt_virtio_id = atoi (arg); break;
    case 'x': opt_exchange = 1; break;
    case 'v': opt_verbose = 1; break;
    case ARGP_KEY_INIT: break;
    default: return ARGP_ERR_UNKNOWN;
    }
  return 0;
}

static struct argp argp = { options, parse_opt, 0, argp_doc };

/* Minimal sound control exchange: PCM_INFO for stream 0.  Header layout
   per virtio_snd.h: virtio_snd_query_info {hdr code; start_id; count=1;
   size=sizeof(pcm_info)}.  Response: status hdr + pcm_info.  This is a
   read-only query — no stream state change.  */
struct snd_query
{
  uint32_t code;
  uint32_t start_id;
  uint32_t count;
  uint32_t size;
};

/* Exact wire layout (virtio_snd.h): response = virtio_snd_hdr status,
   then virtio_snd_pcm_info {virtio_snd_info hdr {stream_id, hda_fn_nid};
   features; formats; rates; direction; channels_min; channels_max;
   padding[5]}.  sizeof(pcm_info) = 8+4+8+8+3+5 = 36 (packed fields as
   in the header; formats/rates are 64-bit at offsets 12/20).  */
struct snd_pcm_info_reply
{
  uint32_t status;
  uint32_t stream_id;    /* virtio_snd_info.hdr (this QEMU header) */
  uint32_t hda_fn_nid;
  uint32_t features;
  uint64_t formats;
  uint64_t rates;
  uint8_t direction;
  uint8_t channels_min, channels_max;
  uint8_t pad[5];
};

static error_t
snd_pcm_info_exchange (struct virtio_pci_dev *v, struct virtio_queue *q)
{
  static struct snd_query *req;
  static struct snd_pcm_info_reply *rep;
  static uint64_t req_phys, rep_phys;
  struct virtio_buf bufs[2];
  struct virtio_used_elem used;
  struct virtio_queue *qs[1];
  static struct virtio_irq irq_state;
  error_t err;

  /* virtio_dma_alloc's out-param is a void**: pass &(void*) temporaries,
     never &struct (that scribbles the allocation pointer over the
     struct's first fields — the original exchange bug).  */
  {
    void *pv;

    err = virtio_dma_alloc (v, sizeof *req, &pv, &req_phys);
    if (err)
      return err;
    req = pv;
    err = virtio_dma_alloc (v, sizeof *rep, &pv, &rep_phys);
    if (err)
      return err;
    rep = pv;
  }

  memset (req, 0, sizeof *req);
  memset (rep, 0, sizeof *rep);
  req->code = 0x0100; /* VIRTIO_SND_R_PCM_INFO */
  req->start_id = 0;
  req->count = 1;
  req->size = sizeof (struct snd_pcm_info_reply) - sizeof (uint32_t);

  qs[0] = q;
  err = virtio_irq_install (&irq_state, v, qs, 1);
  if (err)
    {
      fprintf (stderr, "FAIL: irq install for exchange: %s\n",
               strerror (err));
      return err;
    }

  bufs[0].addr = req_phys; bufs[0].len = sizeof *req; bufs[0].flags = 0;
  bufs[1].addr = rep_phys; bufs[1].len = sizeof *rep; bufs[1].flags = 2; /* WRITE */
  err = virtio_queue_post (q, bufs, 2);
  if (err)
    return err;

  /* Poll used ring directly (selftest queues are not consumer-thread
     driven; IRQs may also fire but polling is authoritative here).  */
  {
    int spins;

    for (spins = 0; spins < 5000000; spins++)
      {
        uint16_t used_idx = *(volatile uint16_t *) q->used_idx;

        if (used_idx != q->last_used)
          break;
        if ((spins & 0x3fff) == 0)
          usleep (1000);
      }
    if (*(volatile uint16_t *) q->used_idx == q->last_used)
      return ETIMEDOUT;
  }
  err = virtio_queue_try_pop_used (q, &used);
  if (err)
    return err;
  virtio_irq_uninstall (&irq_state);

  fprintf (stderr, "PCM_INFO: status=%u dir=%u ch=%u-%u "
           "formats=0x%llx rates=0x%llx used_len=%u\n",
           rep->status, rep->direction,
           rep->channels_min, rep->channels_max,
           (unsigned long long) rep->formats,
           (unsigned long long) rep->rates, used.len);
  if (rep->status != 0x8000) /* VIRTIO_SND_S_OK */
    return EIO;
  return 0;
}

int
main (int argc, char **argv)
{
  static struct virtio_pci_dev v = { 0 };
  enum virtio_transport_mode mode;
  struct virtio_queue queues[8];
  uint64_t features;
  error_t err;
  int i, nq = 0;

  setvbuf (stderr, NULL, _IOLBF, 0);
  setvbuf (stdout, NULL, _IOLBF, 0);
  argp_parse (&argp, argc, argv, 0, 0, 0);

  v.name = "virtio-modern-test";
  v.virtio_id = (uint16_t) opt_virtio_id;
  v.device_id = (uint16_t) (0x1000 + opt_virtio_id);

  mode = virtio_transport_mode_resolve (opt_transport);
  fprintf (stderr, "virtio-modern-test: transport mode %d, virtio-id %d\n",
           (int) mode, opt_virtio_id);

  err = virtio_pci_probe_transport (&v, opt_device_slot, mode);
  if (err)
    {
      fprintf (stderr, "FAIL: probe: %s\n", strerror (err));
      return 1;
    }
  fprintf (stderr, "PASS: probe (transport=%d, queues=%u)\n",
           (int) v.transport, v.modern_num_queues);

  if (v.transport == VIRTIO_TRANSPORT_KIND_MODERN)
    virtio_pci_modern_dump (&v);

  /* Handshake.  */
  virtio_pci_reset (&v);
  virtio_pci_set_driver (&v);
  features = virtio_pci_read_host_features64 (&v);
  fprintf (stderr, "host features: 0x%llx\n", (unsigned long long) features);
  if (v.transport == VIRTIO_TRANSPORT_KIND_MODERN
      && !(features & VIRTIO_F_VERSION_1))
    {
      fprintf (stderr, "FAIL: VIRTIO_F_VERSION_1 not offered\n");
      return 1;
    }
  /* Transport test negotiation: VERSION_1 (mandatory) + EVENT_IDX
     (bit 29) when offered.  Full per-device selection lands with the
     device driver.  */
  {
    uint64_t sel = VIRTIO_F_VERSION_1;

    if (features & (1ull << 29))
      sel |= (1ull << 29);
    virtio_pci_set_guest_features64 (&v, sel);
  }
  err = virtio_pci_features_ok (&v);
  if (err)
    {
      fprintf (stderr, "FAIL: FEATURES_OK: %s\n", strerror (err));
      return 1;
    }

  /* Queue setup: all queues the device exposes (bounded by core limit).  */
  {
    int want = v.transport == VIRTIO_TRANSPORT_KIND_MODERN
                 ? (int) v.modern_num_queues : 0;

    if (want > 8)
      want = 8;
    for (i = 0; i < want; i++)
      {
        err = virtio_queue_setup (&v, &queues[i], (uint16_t) i);
        if (err)
          {
            fprintf (stderr, "FAIL: queue %d setup: %s\n", i, strerror (err));
            return 1;
          }
        nq++;
      }
  }
  fprintf (stderr, "PASS: %d queues set up\n", nq);

  err = virtio_pci_driver_ok (&v);
  if (err)
    {
      fprintf (stderr, "FAIL: DRIVER_OK: %s\n", strerror (err));
      return 1;
    }

  if (opt_exchange && opt_virtio_id == 25 && nq > 0)
    {
      err = snd_pcm_info_exchange (&v, &queues[0]);
      if (err)
        {
          fprintf (stderr, "FAIL: exchange: %s\n", strerror (err));
          return 1;
        }
      fprintf (stderr, "PASS: PCM_INFO exchange\n");
    }

  fprintf (stderr, "PASS: modern transport selftest\n");
  virtio_pci_reset (&v);
  return 0;
}
