/* virtio-serial driver: main, argp, lifecycle, selftest, observer.

   Standalone harness (Phase 1): with --selftest it brings the
   device up in either transport form, dumps config, waits for the
   control handshake, logs inbound bytes per port, and (with
   --echo) writes them back.  --serve turns the same engine into
   the Mach device translator (Phase 2, settrans node; ports are
   selected by device_open name).  Without --selftest/--serve it
   starts the consumer and holds until interrupted.

   Exit paths are clean: a guest booted without a virtio-serial
   device must produce a diagnostic, not a hung daemon. */

#include <argp.h>
#include <error.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "virtio-serial.h"
#include "virtio-serial-serve.h"
#include "virtio-pci-modern.h"

const char *argp_program_version = "virtio-serial 0.1";

/* Long-only options need their own keys (argp passes positionals
   through ARGP_KEY_ARG == 0). */
#define OPT_STATUS 1000
#define OPT_WAIT 1001
#define OPT_SERVE 1002
#define OPT_ECHO 1003

static const char *opt_device;
static const char *opt_transport;
static int opt_selftest;
static int opt_status;
static int opt_hold;
static int opt_serve;
static int opt_echo;
static int opt_wait_sec = 5;

static const struct argp_option options[] =
{
  {"device", 'd', "DOM:BUS:DEV.FN", 0,
   "Use the virtio-serial device at this PCI slot instead of the first match"},
  {"transport", 'T', "MODE", 0,
   "auto|legacy|modern (default auto = legacy-if-offered, transitional "
   "default on pc; modern is explicit)"},
  {"selftest", 's', 0, 0,
   "Run the Phase 1 selftest (probe, config, handshake, timed stream "
   "log, clean teardown) and exit"},
  {"status", OPT_STATUS, 0, 0,
   "Print the device config and per-port table and exit, without "
   "disturbing a running driver"},
  {"hold", 'h', 0, 0,
   "Consume and log stream data until interrupted"},
  {"serve", OPT_SERVE, 0, 0,
   "Run as a Mach device translator (settrans): device_open names "
   "select ports (PORT_NAME / virtio-serial<N> / id / \"\" = port 0); "
   "requires the bootstrap port of a translator startup"},
  {"echo", OPT_ECHO, 0, 0,
   "With --selftest/--hold, write inbound bytes back to their port "
   "(host transcript shows the round trip)"},
  {"force", 'f', 0, 0,
   "Take the device over even if another driver still owns it"},
  {"wait", OPT_WAIT, "SEC", 0,
   "Selftest stream-log window in seconds (default 5)"},
  {"verbose", 'v', 0, 0,
   "Log bring-up, control messages, and stream completions"},
  {0}
};

static error_t
parse_opt (int key, char *arg, struct argp_state *state)
{
  (void) state;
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
    case OPT_STATUS:
      opt_status = 1;
      break;
    case OPT_SERVE:
      opt_serve = 1;
      break;
    case OPT_ECHO:
      opt_echo = 1;
      break;
    case 'v':
      vser_verbose = 1;
      break;
    case 'h':
      opt_hold = 1;
      break;
    case 'f':
      vser_force_takeover = 1;
      break;
    case OPT_WAIT:
      {
        /* Strict parse: atoi silently maps garbage ("abc", "5x")
           to 0/partial, and 0 is the refused hollow-PASS value. */
        char *end = NULL;
        long v = strtol (arg, &end, 10);

        if (!arg || *arg == '\0' || !end || *end != '\0' || v < 0
            || v > 3600)
          {
            fprintf (stderr, "virtio-serial: --wait needs a seconds "
                     "count in [0,3600], got '%s'\n", arg ? arg : "");
            return ARGP_ERR_UNKNOWN;
          }
        opt_wait_sec = (int) v;
      }
      break;
    default:
      return ARGP_ERR_UNKNOWN;
    }
  return 0;
}

static const struct argp argp =
{
  options, parse_opt,
  "[--device=SLOT] [--transport=MODE] [--selftest] [--status] "
  "[--hold] [--serve] [--echo]",
  "Virtio serial driver: control handshake + per-port byte streams "
  "for QEMU virtio-serial devices"
};

static struct vser serial_dev;

static volatile sig_atomic_t quit_flag;

static void
quit_handler (int sig)
{
  (void) sig;
  quit_flag = 1;
}

/* ---- harness stream logging ------------------------------------------ */

struct vser_log_ctx
{
  unsigned long chunks;
  unsigned long bytes;
};

/* Consumer-thread callback: log one inbound chunk.  Runs on the
   consumer thread (must not block); with --echo it writes the chunk
   back from a helper thread per chunk would race the engine, so
   echo is done by copying into the FIFO path instead: the chunk is
   already in the engine FIFO, and the echo writer below drains the
   FIFO on the main thread.  Here we only observe/count/log. */
static void
vser_log_rx (void *ctx, uint32_t port_id, const uint8_t *data, size_t len)
{
  struct vser_log_ctx *lc = ctx;
  size_t i;

  lc->chunks++;
  lc->bytes += len;
  printf ("port %u rx %zu bytes:", port_id, len);
  for (i = 0; i < len; i++)
    {
      unsigned char c = data[i];

      printf (" %02x", c);
    }
  printf ("  \"");
  for (i = 0; i < len; i++)
    {
      unsigned char c = data[i];

      putchar (c >= 32 && c < 127 ? c : '.');
    }
  printf ("\"\n");
  fflush (stdout);
}

static volatile int device_stopped;

static void
vser_stop_device (void)
{
  /* Idempotent (input shape): several error paths converge here. */
  if (device_stopped)
    return;
  device_stopped = 1;
  /* Stop the consumer before quiesce: the thread owns the queues,
     and uninstalling IRQs under a running consumer would let it
     drain a dying ring (load-bearing order). */
  vser_dev_stop (&serial_dev);
  vser_dev_quiesce (&serial_dev);
}

/* Echo pump for --hold/--selftest --echo: drains each bound port's
   FIFO on the calling thread and writes the bytes back.  Kept off
   the consumer callback so the callback never blocks (input rule:
   callbacks must not call back into the queue).  The write is
   bounded (2 s per chunk attempt) so a dead host cannot wedge the
   pump forever; failures are logged and the pump continues. */
static void
vser_echo_pump_once (struct vser *s)
{
  uint8_t buf[1024];
  int i;

  for (i = 0; i < s->bound_ports; i++)
    {
      size_t n = 0;
      error_t err = vser_dev_port_read (s, (uint32_t) i, buf, sizeof buf,
                                        0, &n);

      if (err || n == 0)
        continue;
      {
        size_t written = 0;

        err = vser_dev_port_write (s, (uint32_t) i, buf, n, 2, &written);
        if (err && vser_verbose)
          fprintf (stderr, "virtio-serial: echo port %d: %s (%zu/%zu)\n",
                   i, strerror (err), written, n);
      }
    }
}

/* ---- observer status -------------------------------------------------- */

/* Print the device config as an observer.  This process never
   writes device status, guest features, or queues (probe here is
   the shared read/config path only; ownership-changing calls --
   features_ok/driver_ok/reset -- are never made).  Caveat, printed
   with the verdict: the pci-arbiter claim from this second process
   can still perturb a live owner's observable status on modern
   devices (known shared-probe quirk), so "(free)" from an observer
   racing a running driver is a snapshot hint, not proof -- the
   owning driver's own claim read remains authoritative. */
static error_t
vser_status (const char *override)
{
  struct vser g;
  uint8_t status;
  error_t err;

  memset (&g, 0, sizeof g);
  g.pci.name = "virtio-serial";
  g.pci.device_id = VSER_DEVICE_ID;
  g.pci.virtio_id = VSER_VIRTIO_ID;
  g.pci.transport_mode = virtio_transport_mode_resolve (opt_transport);
  err = virtio_pci_probe_transport (&g.pci, override,
                                    g.pci.transport_mode);
  if (err)
    return err;
  status = virtio_pci_read_status (&g.pci);
  printf ("transport=%s status=0x%x %s\n",
          g.pci.transport == VIRTIO_TRANSPORT_KIND_MODERN
            ? "modern" : "legacy",
          status, status ? "(owned)" : "(free, observer snapshot; "
                                      "a live owner may still hold it)");
  err = vser_dev_read_config (&g);
  if (err)
    {
      fprintf (stderr, "virtio-serial: config read: %s\n",
               strerror (err));
      return err;
    }
  printf ("max_nr_ports=%u cols=%u rows=%u bound_cap=%d\n",
          g.max_nr_ports, g.cols, g.rows, VSER_MAX_BOUND_PORTS);
  printf ("host_features=0x%llx\n",
          (unsigned long long) virtio_pci_read_host_features64 (&g.pci));
  /* Per-port table is meaningful only for the owning process (the
     handshake state lives there); an observer reports only what the
     device itself publishes. */
  if (g.pci.modern_device_cfg)
    pci_device_unmap_range (g.pci.dev, (void *) g.pci.modern_device_cfg,
                            g.pci.modern_device_cfg_len);
  if (g.pci.modern_isr)
    pci_device_unmap_range (g.pci.dev, (void *) g.pci.modern_isr,
                            g.pci.modern_isr_len);
  if (g.pci.modern_notify)
    pci_device_unmap_range (g.pci.dev, (void *) g.pci.modern_notify,
                            g.pci.modern_notify_len);
  if (g.pci.modern_common)
    pci_device_unmap_range (g.pci.dev, (void *) g.pci.modern_common,
                            g.pci.modern_common_len);
  return 0;
}

/* ---- selftest ---------------------------------------------------------- */

/* Phase 1 gate (plan M1-M2): probe/handshake in the bound transport
   form, config + handshake log, timed stream window with per-port
   counters, clean teardown.  Both interrupt modes and both
   transport forms must pass (D2/D7). */
static error_t
vser_selftest (struct vser_log_ctx *lc)
{
  struct vser *s = &serial_dev;
  error_t err;
  int i;

  err = vser_dev_read_config (s);
  if (err)
    {
      fprintf (stderr, "virtio-serial selftest: config read: %s\n",
               strerror (err));
      return err;
    }
  printf ("config: max_nr_ports=%u cols=%u rows=%u bound=%d truncated=%d "
          "transport=%s multiport=%d\n",
          s->max_nr_ports, s->cols, s->rows, s->bound_ports,
          s->truncated,
          s->pci.transport == VIRTIO_TRANSPORT_KIND_MODERN
            ? "modern" : "legacy",
          s->multiport);

  err = vser_dev_start (s, vser_log_rx, lc);
  if (err)
    {
      fprintf (stderr, "virtio-serial selftest: consumer start: %s\n",
               strerror (err));
      /* start may have spawned the consumer before failing (e.g.
         DEVICE_READY): stop it so no thread outlives the error
         path draining a device main is about to abandon. */
      vser_stop_device ();
      return err;
    }

  /* Handshake first: PORT_ADDs must land before any open (the
     engine refuses opens for ports the host has not announced).
     wait_handshake settles when the control burst goes quiet. */
  err = vser_dev_wait_handshake (s, 10);
  if (err)
    {
      fprintf (stderr, "virtio-serial selftest: handshake wait: %s\n",
               strerror (err));
      vser_stop_device ();
      return err;
    }

  /* Open every bound port guest-side so host-to-guest data can flow
     (multiport PORT_OPEN(1); non-multiport is implicit).  The
     engine counts handles; the selftest closes them at teardown.
     Ports the host never announced (present==0) are skipped: with
     max_ports=3 and two child devices, slot 2 is legitimately
     absent and opening it would be a harness bug, not a failure. */
  for (i = 0; i < s->bound_ports; i++)
    {
      struct vser_port_info info;

      if (vser_dev_port_info (s, (uint32_t) i, &info) == 0
          && !info.present)
        continue;
      err = vser_dev_port_open (s, (uint32_t) i);
      if (err)
        fprintf (stderr, "virtio-serial selftest: open port %d: %s\n",
                 i, strerror (err));
    }

  /* Guest-to-host probe on the first present port: proves the out
     queue round-trips (host transcript must show this exact text).
     Written before the echo window so a host that only reads can
     still be verified.  Write-only guest opens are not needed here:
     the selftest already opened every present port above. */
  {
    static const char probe[] = "hello-from-guest\n";
    size_t written = 0;

    for (i = 0; i < s->bound_ports; i++)
      {
        struct vser_port_info info;

        if (vser_dev_port_info (s, (uint32_t) i, &info) || !info.present)
          continue;
        err = vser_dev_port_write (s, (uint32_t) i, probe,
                                   sizeof probe - 1, 5, &written);
        printf ("guest probe port %u: %s (%zu/%zu bytes)\n", i,
                err ? strerror (err) : "ok", written,
                sizeof probe - 1);
        break;
      }
  }

  /* Stream window: log inbound chunks via the callback, echo from
     the main thread when asked. */
  {
    struct timespec tick;
    int waited_ms = 0;

    tick.tv_sec = 0;
    tick.tv_nsec = VSER_TICK_MS * 1000 * 1000;
    while (!quit_flag && waited_ms < opt_wait_sec * 1000)
      {
        if (opt_echo)
          vser_echo_pump_once (s);
        nanosleep (&tick, NULL);
        waited_ms += VSER_TICK_MS;
      }
  }

  printf ("ports:\n");
  for (i = 0; i < s->bound_ports; i++)
    {
      struct vser_port_info info;

      if (vser_dev_port_info (s, (uint32_t) i, &info))
        continue;
      printf ("  port %u present=%d removed=%d console=%d host_open=%d "
              "guest_open=%d handles=%d name=\"%s\" in=%lu out=%lu "
              "discarded_closed=%lu\n",
              info.id, info.present, info.removed, info.is_console,
              info.host_connected, info.guest_connected, info.handles,
              info.name, info.bytes_in, info.bytes_out,
              info.discarded_closed);
    }
  printf ("counters: ctrl_rx=%lu ctrl_tx=%lu bad_ctrl=%lu adds=%lu "
          "adds_overflow=%lu removes=%lu bad=%lu rx_dropped=%lu "
          "in_total=%lu out_total=%lu discarded_closed_total=%lu "
          "chunks=%lu logged_bytes=%lu\n",
          __atomic_load_n (&s->ctrl_rx, __ATOMIC_RELAXED),
          __atomic_load_n (&s->ctrl_tx, __ATOMIC_RELAXED),
          __atomic_load_n (&s->bad_ctrl, __ATOMIC_RELAXED),
          __atomic_load_n (&s->port_adds_seen, __ATOMIC_RELAXED),
          __atomic_load_n (&s->port_adds_overflow, __ATOMIC_RELAXED),
          __atomic_load_n (&s->port_removes, __ATOMIC_RELAXED),
          __atomic_load_n (&s->bad_completions, __ATOMIC_RELAXED),
          __atomic_load_n (&s->rx_dropped_bytes, __ATOMIC_RELAXED),
          __atomic_load_n (&s->bytes_in_total, __ATOMIC_RELAXED),
          __atomic_load_n (&s->bytes_out_total, __ATOMIC_RELAXED),
          __atomic_load_n (&s->discarded_closed_total,
                           __ATOMIC_RELAXED),
          lc->chunks, lc->bytes);

  for (i = 0; i < s->bound_ports; i++)
    vser_dev_port_close (s, (uint32_t) i);
  vser_stop_device ();

  if (__atomic_load_n (&s->consumer_error, __ATOMIC_SEQ_CST))
    {
      fprintf (stderr, "virtio-serial selftest: consumer thread died "
               "on a wait error\n");
      return EIO;
    }
  if (__atomic_load_n (&s->bad_completions, __ATOMIC_RELAXED))
    {
      fprintf (stderr, "virtio-serial selftest: %lu bad completions\n",
               __atomic_load_n (&s->bad_completions,
                                __ATOMIC_RELAXED));
      return EIO;
    }
  if (s->multiport
      && __atomic_load_n (&s->port_adds_seen, __ATOMIC_RELAXED) == 0)
    {
      /* A multiport device that never announced a port has not
         proven the handshake (plan SR3): hard failure, not a retry
         into a hollow PASS. */
      fprintf (stderr, "virtio-serial selftest: no PORT_ADD seen in "
               "multiport mode (handshake unproven)\n");
      return EIO;
    }
  return 0;
}

int
main (int argc, char **argv)
{
  error_t err;
  struct sigaction sa;
  static struct vser_log_ctx lc;

  /* Line-buffered output like the other drivers: the hold banner
     must reach the log before the process parks. */
  setvbuf (stdout, NULL, _IOLBF, 0);
  setvbuf (stderr, NULL, _IOLBF, 0);

  argp_parse (&argp, argc, argv, 0, 0, 0);
  virtio_pci_set_transport_flag (opt_transport);

  if (opt_status)
    {
      err = vser_status (opt_device);
      if (err)
        error (1, err, "virtio-serial device not usable");
      return 0;
    }

  /* Signals before any device work (quit_flag checked after each
     bring-up step; error paths stop cleanly).  No SA_RESTART: tick
     loops must wake promptly. */
  sa.sa_handler = quit_handler;
  sa.sa_flags = 0;
  sigemptyset (&sa.sa_mask);
  sigaction (SIGINT, &sa, NULL);
  sigaction (SIGTERM, &sa, NULL);
  if (quit_flag)
    error (1, EINTR, "interrupted before bring-up");

  /* A zero event window proves nothing consumed.  Refuse before
     bring-up so the device is never claimed for a hollow PASS. */
  if (opt_selftest && opt_wait_sec == 0)
    error (1, EINVAL, "--wait must be > 0");

  err = vser_dev_init (&serial_dev, opt_device);
  if (err)
    error (4, err, "virtio-serial device not usable");

  if (opt_serve)
    {
      /* The engine's consumer thread carries the streams; the
         trivfs loop serves device_open/read/write on top of it.
         --serve never returns (exits in trivfs_goaway). */
      err = vser_dev_start (&serial_dev, NULL, NULL);
      if (err)
        {
          vser_stop_device ();
          error (1, err, "virtio-serial consumer start failed");
        }
      /* Handshake before the node becomes visible: without this,
         clients racing translator startup get D_NO_SUCH_DEVICE
         for ports the host is about to announce (the burst lands
         during the first seconds of serving).  Bounded; a device
         that never announces still serves its implicit port 0
         lookup path via the timeout expiry below. */
      err = vser_dev_wait_handshake (&serial_dev, 5);
      if (err)
        {
          fprintf (stderr, "virtio-serial: serve handshake wait: %s "
                   "(continuing; early opens may refuse)\n",
                   strerror (err));
        }
      printf ("virtio-serial: serving (transport=%s, %d ports bound)\n",
              serial_dev.pci.transport == VIRTIO_TRANSPORT_KIND_MODERN
                ? "modern" : "legacy",
              serial_dev.bound_ports);
      vser_serve (&serial_dev, NULL);
      return 0;
    }

  if (opt_selftest)
    {
      err = vser_selftest (&lc);
      if (err)
        error (1, err, "selftest failed");
      printf ("selftest ok\n");
      return 0;
    }

  err = vser_dev_start (&serial_dev, vser_log_rx, &lc);
  if (err)
    {
      vser_stop_device ();
      error (1, err, "virtio-serial consumer start failed");
    }
  printf ("virtio-serial: consuming (transport=%s, %d ports bound)%s\n",
          serial_dev.pci.transport == VIRTIO_TRANSPORT_KIND_MODERN
            ? "modern" : "legacy",
          serial_dev.bound_ports,
          opt_hold ? ", holding (Ctrl-C to exit)" : "");

  if (opt_hold)
    {
      struct timespec tick;

      tick.tv_sec = 0;
      tick.tv_nsec = VSER_TICK_MS * 1000 * 1000;
      while (!quit_flag)
        {
          if (opt_echo)
            vser_echo_pump_once (&serial_dev);
          nanosleep (&tick, NULL);
        }
    }
  else
    {
      /* One-shot default: start, prove the pipes, stop and exit. */
      vser_stop_device ();
      return 0;
    }

  vser_stop_device ();
  printf ("virtio-serial: in=%lu out=%lu discarded_closed=%lu bad=%lu\n",
          __atomic_load_n (&serial_dev.bytes_in_total,
                           __ATOMIC_RELAXED),
          __atomic_load_n (&serial_dev.bytes_out_total,
                           __ATOMIC_RELAXED),
          __atomic_load_n (&serial_dev.discarded_closed_total,
                           __ATOMIC_RELAXED),
          __atomic_load_n (&serial_dev.bad_completions,
                           __ATOMIC_RELAXED));
  if (__atomic_load_n (&serial_dev.consumer_error, __ATOMIC_SEQ_CST))
    {
      fprintf (stderr, "virtio-serial: consumer thread died on a "
               "wait error\n");
      return 1;
    }
  return 0;
}
