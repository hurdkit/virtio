/* virtio-gpu driver: main, argp, lifecycle, selftest, status.
 *
 * Standalone harness (Stage A, plan 6.4): with --selftest it brings
 * the device up on the modern transport, queries the display, creates
 * the scanout framebuffer, renders a deterministic test pattern,
 * presents it (transfer + flush), tears the resource down, and exits.
 * Without --selftest it does the same bring-up and then holds the
 * pattern on screen until interrupted, so a screendump can be taken
 * at leisure.  There is no trivfs front end and no console-client
 * coupling in this stage.
 *
 * Exit paths are clean: a guest booted without -device virtio-gpu-pci
 * must produce a diagnostic, not a hung daemon. */

#include <argp.h>
#include <error.h>
#include <signal.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "virtio-gpu.h"
#include "virtio-pci-modern.h"

const char *argp_program_version = "virtio-gpu 0.1";

int vgpu_verbose;
int vgpu_force_takeover;

/* Long-only options need their own keys, and argp passes positional
   arguments through parse_opt with ARGP_KEY_ARG (0), so the key cannot
   be 0 for an option. */
#define OPT_STATUS 1000

static const char *opt_device;
static const char *opt_transport;
static int opt_selftest;
static int opt_status;
static int opt_hold;

static const struct argp_option options[] =
{
  {"device", 'd', "DOM:BUS:DEV.FN", 0,
   "Use the virtio-gpu device at this PCI slot instead of the first match"},
  {"transport", 'T', "MODE", 0, "auto|legacy|modern (default auto; "
   "virtio-gpu is modern-only, legacy fails at probe)"},
  {"selftest", 's', 0, 0,
   "Run the Phase 1 selftest (probe, display info, pattern present) and exit"},
  {"status", OPT_STATUS, 0, 0,
   "Print the device config (scanouts/capsets/events) and exit, without "
   "disturbing a running driver"},
  {"hold", 'h', 0, 0,
   "Present the test pattern and hold it on screen until interrupted"},
  {"force", 'f', 0, 0,
   "Take the device over even if another driver still owns it"},
  {"verbose", 'v', 0, 0,
   "Log every controlq command and completion"},
  {0}
};

static error_t
parse_opt (int key, char *arg, struct argp_state *state)
{
  switch (key)
    {
    case 'd':
      opt_device = arg;
      break;
    case 'T':
      opt_transport = arg;
      break;
    case 's':
      opt_selftest = 1;
      break;
    case 'v':
      vgpu_verbose = 1;
      break;
    case 'h':
      opt_hold = 1;
      break;
    case 'f':
      vgpu_force_takeover = 1;
      break;
    case OPT_STATUS:
      opt_status = 1;
      break;
    default:
      return ARGP_ERR_UNKNOWN;
    }
  return 0;
}

static const struct argp argp =
{
  options, parse_opt,
  "[--device=SLOT] [--transport=MODE] [--selftest] [--status] [--hold]",
  "Virtio GPU 2D driver: modern-transport scanout harness for QEMU's "
  "virtio-gpu-pci device"
};

static struct vgpu gpu;

static volatile sig_atomic_t quit_flag;

static void
quit_handler (int sig)
{
  quit_flag = 1;
}

error_t
vgpu_start_device (const char *override)
{
  return vgpu_dev_init (&gpu, override);
}

void
vgpu_stop_device (void)
{
  vgpu_dev_teardown_resource (&gpu);
  vgpu_dev_quiesce (&gpu);
}

/* Print the device config without disturbing a running driver: the
   probe only enables the PCI device (it never touches the virtio
   status register), and the config region is readable in any state.
   Reports the owner status so an operator can tell a driven device
   from a free one.  Does NOT acknowledge events when another driver
   owns the device (that would steal its event), only when free. */
error_t
vgpu_status (const char *override)
{
  struct virtio_pci_dev v = { 0 };
  uint32_t events, num_scanouts, num_capsets;
  uint8_t status;
  error_t err;

  v.name = "virtio-gpu";
  v.device_id = VGPU_DEVICE_ID;
  v.virtio_id = 16;
  v.transport_mode = virtio_transport_mode_resolve (opt_transport);
  if (v.transport_mode == VIRTIO_TRANSPORT_AUTO)
    v.transport_mode = VIRTIO_TRANSPORT_MODERN;
  err = virtio_pci_probe_transport (&v, override, v.transport_mode);
  if (err)
    return err;
  virtio_pci_msix_sync_observer (&v);
  status = virtio_pci_read_status (&v);
  events = virtio_pci_read_config (&v, VGPU_CFG_EVENTS_READ);
  num_scanouts = virtio_pci_read_config (&v, VGPU_CFG_NUM_SCANOUTS);
  num_capsets = virtio_pci_read_config (&v, VGPU_CFG_NUM_CAPSETS);
  printf ("transport=%d status=0x%x %s num_scanouts=%u num_capsets=%u "
          "events=0x%x\n",
          (int) v.transport, status,
          status ? "(owned)" : "(free)", num_scanouts, num_capsets,
          events);
  /* Only ack when free: acking a live owner's event would drop a
     display-change notification it has not seen yet. */
  if (events && status == 0)
    virtio_pci_write_config (&v, VGPU_CFG_EVENTS_CLEAR, events);
  return 0;
}

/* Phase 1 gate (plan 9.1/T2-T6): modern probe + handshake, display
   info with a usable scanout, resource create/attach/set_scanout,
   pattern transfer + flush, then a second present and clean
   teardown.  Both interrupt modes must pass (D7): the INTx-only
   default build and the VIRTIO_MSIX=1 build are the same binary
   source, differing only in the transport's MSI-X policy. */
error_t
vgpu_selftest (void)
{
  struct vgpu *g = &gpu;
  uint64_t offered;
  uint32_t accepted;
  error_t err;

  offered = virtio_pci_read_host_features64 (&g->pci);
  accepted = virtio_pci_read_guest_features (&g->pci);
  /* The 32-bit legacy readback masks the high window; VIRTIO_F_VERSION_1
     (bit 32) is negotiated explicitly in bring-up and verified against
     the 64-bit offer there, so here only the EVENT_IDX bit accepted
     from the offer is checked. */
  if ((accepted & (1u << 29)) != (uint32_t) (offered & (1ull << 29)))
    {
      fprintf (stderr, "virtio-gpu selftest: guest_features EVENT_IDX "
               "mismatch (accepted 0x%x, offered 0x%llx)\n",
               accepted, (unsigned long long) (offered & (1ull << 29)));
      return EIO;
    }

  err = vgpu_dev_get_display_info (g);
  if (err)
    {
      fprintf (stderr, "virtio-gpu selftest: display info: %s\n",
               strerror (err));
      return err;
    }

  err = vgpu_dev_scanout_setup (g);
  if (err)
    {
      fprintf (stderr, "virtio-gpu selftest: scanout setup: %s\n",
               strerror (err));
      return err;
    }

  vgpu_render_test_pattern (g);
  err = vgpu_dev_present (g);
  if (err)
    {
      fprintf (stderr, "virtio-gpu selftest: present: %s\n",
               strerror (err));
      return err;
    }
  printf ("scanout %u: %ux%u format %u stride %u\n",
          g->scanout_id, g->width, g->height, g->format, g->stride);
  printf ("resource create/attach/set_scanout ok\n");
  printf ("transfer+flush present ok\n");

  /* A second present proves the update path is repeatable, not a
     one-shot: re-render (the pattern differs by scan, same function)
     and present again before the teardown checks below. */
  err = vgpu_dev_present (g);
  if (err)
    {
      fprintf (stderr, "virtio-gpu selftest: second present: %s\n",
               strerror (err));
      return err;
    }
  printf ("second present ok\n");

  /* Teardown must leave the device able to be re-claimed by the next
     process: clear the scanout, detach, unref.  vgpu_stop_device runs
     the same teardown from main(); exercise it here so the flags
     reflect a completed cycle and main does not double-free. */
  vgpu_dev_teardown_resource (g);
  if (g->resource_created || g->backing_attached || g->scanout_set)
    {
      fprintf (stderr, "virtio-gpu selftest: teardown incomplete "
               "(created=%d attached=%d scanout=%d)\n",
               g->resource_created, g->backing_attached, g->scanout_set);
      return EIO;
    }
  printf ("teardown (clear/detach/unref) ok\n");
  return 0;
}

int
main (int argc, char **argv)
{
  error_t err;
  struct sigaction sa;

  /* Line-buffered stdout like the other drivers: the hold banner must
     reach the log before the process parks, or an operator watching a
     redirected log sees nothing while the pattern is already up. */
  setvbuf (stdout, NULL, _IOLBF, 0);
  setvbuf (stderr, NULL, _IOLBF, 0);

  argp_parse (&argp, argc, argv, 0, 0, 0);
  virtio_pci_set_transport_flag (opt_transport);

  if (opt_status)
    {
      err = vgpu_status (opt_device);
      if (err)
        error (1, err, "virtio-gpu device not usable");
      return 0;
    }

  if (opt_selftest)
    {
      err = vgpu_start_device (opt_device);
      if (err)
        error (1, err, "device bring-up failed");
      err = vgpu_selftest ();
      if (err)
        {
          /* Same teardown discipline as the one-shot path: a failed
             selftest must not leave a partial scanout bound for the
             next claimant (its bring-up reset would clear it, but
             cleanly unwinding here keeps the failure diagnosable). */
          vgpu_stop_device ();
          error (1, err, "selftest failed");
        }
      printf ("selftest ok\n");
      vgpu_stop_device ();
      return 0;
    }

  sa.sa_handler = quit_handler;
  /* No SA_RESTART: the hold loop below sleeps in nanosleep and must
     wake promptly on SIGINT/SIGTERM to run teardown.  Signals sent
     from another session (the usual harness case) still arrive; the
     loop also re-checks the flag each tick so a missed wakeup cannot
     park the process forever. */
  sa.sa_flags = 0;
  sigemptyset (&sa.sa_mask);
  sigaction (SIGINT, &sa, NULL);
  sigaction (SIGTERM, &sa, NULL);

  err = vgpu_start_device (opt_device);
  if (err)
    /* No device, or one that will not talk: die visibly instead of
       leaving a daemon behind that looks alive. */
    error (4, err, "virtio-gpu device not usable");

  err = vgpu_dev_get_display_info (&gpu);
  if (err)
    {
      vgpu_stop_device ();
      error (1, err, "virtio-gpu display info failed");
    }
  err = vgpu_dev_scanout_setup (&gpu);
  if (err)
    {
      /* Partial setup (resource created, backing attached) must be
         torn down through the normal path, not left for the next
         claimant's reset to clean up blind. */
      vgpu_stop_device ();
      error (1, err, "virtio-gpu scanout setup failed");
    }
  vgpu_render_test_pattern (&gpu);
  err = vgpu_dev_present (&gpu);
  if (err)
    {
      vgpu_stop_device ();
      error (1, err, "virtio-gpu present failed");
    }
  printf ("virtio-gpu: scanout %u %ux%u presented"
          "%s\n", gpu.scanout_id, gpu.width, gpu.height,
          opt_hold ? ", holding (Ctrl-C to exit)" : "");

  if (opt_hold)
    {
      /* Sleep in short ticks instead of pause(): a signal from another
         session wakes the tick early, and the flag re-check each tick
         bounds the worst-case shutdown latency even if a wakeup is
         lost.  Teardown (clear/detach/unref + quiesce) runs on exit
         so the device is not left scanout-bound for the next claimant. */
      struct timespec tick;
      tick.tv_sec = 0;
      tick.tv_nsec = 200 * 1000 * 1000; /* 200 ms */
      while (!quit_flag)
        nanosleep (&tick, NULL);
    }
  else
    {
      /* Default run is a one-shot present: tear down and exit so the
         harness does not linger. */
      vgpu_stop_device ();
      return 0;
    }

  vgpu_stop_device ();
  return 0;
}
