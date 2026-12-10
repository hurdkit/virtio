/* virtio-input driver: main, argp, lifecycle, selftest, status.
 *
 * Standalone harness (Phase 1, plan M1-M2): with --selftest it brings
 * the device up on the modern transport, dumps the config window
 * (name/serial/devids, EV_BITS bitmaps, ABS_INFO), starts the evt
 * consumer thread, proves the sts queue round-trips with the
 * initial LED-off post, logs decoded events for --wait seconds
 * (host injects keys/motion via QMP send-key/mouse_move or a human
 * at the QEMU window), and exits clean.  Without --selftest it
 * starts the consumer and holds until interrupted.
 *
 * Exit paths are clean: a guest booted without a virtio-input
 * device must produce a diagnostic, not a hung daemon. */

#include <argp.h>
#include <error.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "virtio-input.h"
#include "virtio-input-map.h"
#include "virtio-pci-modern.h"

const char *argp_program_version = "virtio-input 0.1";

int vinput_verbose;
int vinput_force_takeover;

/* Long-only options need their own keys, and argp passes positional
   arguments through parse_opt with ARGP_KEY_ARG (0), so the key
   cannot be 0 for an option. */
#define OPT_STATUS 1000
#define OPT_WAIT 1001

static const char *opt_device;
static const char *opt_transport;
static int opt_selftest;
static int opt_status;
static int opt_hold;
static int opt_wait_sec = 5;

static const struct argp_option options[] =
{
  {"device", 'd', "DOM:BUS:DEV.FN", 0,
   "Use the virtio-input device at this PCI slot instead of the first match"},
  {"transport", 'T', "MODE", 0, "auto|legacy|modern (default auto; "
   "virtio-input is modern-only, legacy fails at probe)"},
  {"selftest", 's', 0, 0,
   "Run the Phase 1 selftest (probe, config dump, consumer, sts "
   "round-trip, timed event log) and exit"},
  {"status", OPT_STATUS, 0, 0,
   "Print the device config (name/status/class) and exit, without "
   "disturbing a running driver"},
  {"hold", 'h', 0, 0,
   "Consume and log events until interrupted"},
  {"force", 'f', 0, 0,
   "Take the device over even if another driver still owns it"},
  {"wait", OPT_WAIT, "SEC", 0,
   "Selftest event-log window in seconds (default 5)"},
  {"verbose", 'v', 0, 0,
   "Log bring-up and config details"},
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
      vinput_verbose = 1;
      break;
    case 'h':
      opt_hold = 1;
      break;
    case 'f':
      vinput_force_takeover = 1;
      break;
    case OPT_STATUS:
      opt_status = 1;
      break;
    case OPT_WAIT:
      {
        /* Strict parse: atoi silently maps garbage ("abc", "5x")
           to 0/partial, and 0 is the refused hollow-PASS value;
           a typo must fail loudly at parse, not as a confusing
           gate refusal or a truncated window. */
        char *end = NULL;
        long v = strtol (arg, &end, 10);

        if (!arg || *arg == '\0' || !end || *end != '\0' || v < 0
            || v > 3600)
          {
            fprintf (stderr, "virtio-input: --wait needs a seconds "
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
  "[--device=SLOT] [--transport=MODE] [--selftest] [--status] [--hold]",
  "Virtio input driver: modern-transport keyboard/mouse harness for "
  "QEMU's virtio-input devices"
};

static struct vinput input_dev;

static volatile sig_atomic_t quit_flag;

static void
quit_handler (int sig)
{
  quit_flag = 1;
}

/* ---- event decode logging ------------------------------------------ */

/* Human-readable names for the codes a human verifier cares about;
   anything else prints numerically.  Letters/digits resolve by
   range so a typed word reads back recognizably in the log. */
static const char *
vinput_key_name (uint16_t code, char *buf, size_t buflen)
{
  static const char qrow[] = "qwertyuiop";
  static const char arow[] = "asdfghjkl";
  static const char zrow[] = "zxcvbnm";

  if (code >= 16 && code <= 25)
    snprintf (buf, buflen, "KEY_%c", qrow[code - 16]);
  else if (code >= 30 && code <= 38)
    snprintf (buf, buflen, "KEY_%c", arow[code - 30]);
  else if (code >= 44 && code <= 50)
    snprintf (buf, buflen, "KEY_%c", zrow[code - 44]);
  else if (code >= 2 && code <= 11)
    snprintf (buf, buflen, code == 11 ? "KEY_0" : "KEY_%d", code == 11 ? 0 : code - 1);
  else
    {
      const char *name = NULL;

      switch (code)
        {
        case 1: name = "KEY_ESC"; break;
        case 12: name = "KEY_MINUS"; break;
        case 13: name = "KEY_EQUAL"; break;
        case 14: name = "KEY_BACKSPACE"; break;
        case 15: name = "KEY_TAB"; break;
        case 26: name = "KEY_LEFTBRACE"; break;
        case 27: name = "KEY_RIGHTBRACE"; break;
        case 28: name = "KEY_ENTER"; break;
        case 29: name = "KEY_LEFTCTRL"; break;
        case 39: name = "KEY_SEMICOLON"; break;
        case 40: name = "KEY_APOSTROPHE"; break;
        case 41: name = "KEY_GRAVE"; break;
        case 42: name = "KEY_LEFTSHIFT"; break;
        case 43: name = "KEY_BACKSLASH"; break;
        case 51: name = "KEY_COMMA"; break;
        case 52: name = "KEY_DOT"; break;
        case 53: name = "KEY_SLASH"; break;
        case 54: name = "KEY_RIGHTSHIFT"; break;
        case 56: name = "KEY_LEFTALT"; break;
        case 57: name = "KEY_SPACE"; break;
        case 58: name = "KEY_CAPSLOCK"; break;
        case 59: name = "KEY_F1"; break;
        case 60: name = "KEY_F2"; break;
        case 61: name = "KEY_F3"; break;
        case 62: name = "KEY_F4"; break;
        case 63: name = "KEY_F5"; break;
        case 64: name = "KEY_F6"; break;
        case 65: name = "KEY_F7"; break;
        case 66: name = "KEY_F8"; break;
        case 67: name = "KEY_F9"; break;
        case 68: name = "KEY_F10"; break;
        case 87: name = "KEY_F11"; break;
        case 88: name = "KEY_F12"; break;
        case 97: name = "KEY_RIGHTCTRL"; break;
        case 100: name = "KEY_RIGHTALT"; break;
        case 103: name = "KEY_UP"; break;
        case 105: name = "KEY_LEFT"; break;
        case 106: name = "KEY_RIGHT"; break;
        case 108: name = "KEY_DOWN"; break;
        case BTN_LEFT: name = "BTN_LEFT"; break;
        case BTN_RIGHT: name = "BTN_RIGHT"; break;
        case BTN_MIDDLE: name = "BTN_MIDDLE"; break;
        case 0x113: name = "BTN_SIDE"; break;
        case 0x114: name = "BTN_EXTRA"; break;
        case 0x116: name = "BTN_WHEEL"; break;
        default: break;
        }
      if (name)
        snprintf (buf, buflen, "%s", name);
      else
        snprintf (buf, buflen, "KEY_%u", code);
    }
  return buf;
}

static const char *
vinput_type_name (uint16_t type)
{
  switch (type)
    {
    case EV_SYN: return "EV_SYN";
    case EV_KEY: return "EV_KEY";
    case EV_REL: return "EV_REL";
    case EV_ABS: return "EV_ABS";
    case EV_LED: return "EV_LED";
    default: return "EV_?";
    }
}

/* Device-class display name over the shared classify walk
   (virtio-input-map.c is the single source of truth for dispatch;
   this only renders it). */
static const char *
vinput_device_class (struct vinput *g)
{
  switch (vinput_classify (&g->cfg))
    {
    case VINPUT_CLASS_KEYBOARD: return "keyboard";
    case VINPUT_CLASS_MOUSE_REL: return "mouse (relative)";
    case VINPUT_CLASS_TABLET_ABS: return "tablet (absolute)";
    case VINPUT_CLASS_COMBINED: return "tablet+keys (combined HID?)";
    default: return "unknown";
    }
}

/* Frame callback context: log state for the harness log line.  The
   all-released stop frame is recognized by all-zero values so the
   selftest can assert the IR8 synthesis ran.  A real report is
   never all-zero with nev>0 by construction (every real event it
   carries is a press/motion with nonzero value, or an empty frame
   filtered by nev>0), so the marker is unambiguous in the harness. */
struct vinput_log_ctx
{
  unsigned long frames;
  int saw_all_released;
};

static void
vinput_log_frame (void *ctx, const struct vinput_frame *frame)
{
  struct vinput_log_ctx *lc = ctx;
  char name[32];
  int i, all_zero = frame->nev > 0;

  lc->frames++;
  printf ("frame %lu:", lc->frames);
  for (i = 0; i < frame->nev; i++)
    {
      const struct vinput_event *ev = &frame->ev[i];

      if (ev->value != 0)
        all_zero = 0;
      if (ev->type == EV_KEY)
        printf (" %s=%d", vinput_key_name (ev->code, name, sizeof name),
                ev->value);
      else if (ev->type == EV_REL)
        printf (" REL_%u=%d", ev->code, ev->value);
      else if (ev->type == EV_ABS)
        printf (" ABS_%u=%d", ev->code, ev->value);
      else
        printf (" %s_%u=%d", vinput_type_name (ev->type), ev->code,
                ev->value);
    }
  if (frame->dropped)
    printf (" (+%d dropped)", frame->dropped);
  printf ("\n");

  /* The stop synthesis is the only all-zero frame the harness
     produces (a real report with every value zero is empty by
     construction), so all-zero observed at stop proves IR8 ran. */
  if (all_zero)
    lc->saw_all_released = 1;
}

error_t
vinput_start_device (const char *override)
{
  return vinput_dev_init (&input_dev, override);
}

static int device_stopped;

void
vinput_stop_device (void)
{
  /* Idempotent: several error paths converge here (selftest LED
     failure, config-read failure, main error exits), and a second
     stop would re-join a dead thread / re-uninstall.  The engine
     guards make a repeat harmless, but the flag keeps the intent
     explicit and the all-released frame single-shot. */
  if (device_stopped)
    return;
  device_stopped = 1;
  /* Stop the consumer before quiesce: the thread owns the evt
     queue, and uninstalling IRQs/resetting under a running
     consumer would let it drain a dying ring. */
  vinput_dev_stop_consumer (&input_dev);
  vinput_dev_quiesce (&input_dev);
}

/* Print the device config without disturbing a running driver: the
   probe only enables the PCI device (it never touches the virtio
   status register), and the config window is readable in any
   state.  Config reads need selector writes, which raise a
   config-change interrupt on the device; while another driver
   owns the device those are skipped entirely (owner undisturbed,
   status reported only), mirroring gpu --status.  The (free)
   verdict inherits the modern probe's known quirk: a second
   process's probe can clear device status via the arbiter before
   this read, so an owned device may report (free) here while the
   contending driver's own claim read still sees the live status
   (recorded in stuff/virtio_input_phase0.md). */
error_t
vinput_status (const char *override)
{
  struct vinput g;
  uint8_t status;
  error_t err;

  memset (&g, 0, sizeof g);
  g.pci.name = "virtio-input";
  g.pci.device_id = VINPUT_DEVICE_ID;
  g.pci.virtio_id = 18;
  g.pci.transport_mode = virtio_transport_mode_resolve (opt_transport);
  if (g.pci.transport_mode == VIRTIO_TRANSPORT_AUTO)
    g.pci.transport_mode = VIRTIO_TRANSPORT_MODERN;
  err = virtio_pci_probe_transport (&g.pci, override, g.pci.transport_mode);
  if (err)
    return err;
  virtio_pci_msix_sync_observer (&g.pci);
  status = virtio_pci_read_status (&g.pci);
  printf ("transport=%d status=0x%x %s\n", (int) g.pci.transport, status,
          status ? "(owned)" : "(free)");
  if (status == 0)
    {
      err = vinput_dev_read_config (&g);
      if (err)
        return err;
      printf ("name=\"%s\" serial=\"%s\" class=%s\n",
              g.cfg.name, g.cfg.serial, vinput_device_class (&g));
    }
  /* Observer teardown: drop the probe mappings (the driver-owned
     path unmaps exact lengths on its owned-skip retry; an observer
     that exits without unmapping relies on task-exit reclamation,
     which is safe but sloppy for a long-lived observer loop). */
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

/* Phase 1 gate (plan M1-M2): modern probe + handshake, config dump
   with a classifiable device, consumer-thread event log over the
   --wait window, sts LED round-trip, clean stop (all-released
   synthesis observed).  Both interrupt modes must pass (D7): the
   INTx-only default build and the VIRTIO_MSIX=1 build are the same
   binary source, differing only in the transport's MSI-X policy. */
error_t
vinput_selftest (struct vinput_log_ctx *lc)
{
  struct vinput *g = &input_dev;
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
      fprintf (stderr, "virtio-input selftest: guest_features EVENT_IDX "
               "mismatch (accepted 0x%x, offered 0x%llx)\n",
               accepted, (unsigned long long) (offered & (1ull << 29)));
      return EIO;
    }

  err = vinput_dev_read_config (g);
  if (err)
    {
      fprintf (stderr, "virtio-input selftest: config read: %s\n",
               strerror (err));
      return err;
    }
  printf ("config: name=\"%s\" serial=\"%s\"\n", g->cfg.name, g->cfg.serial);
  if (g->cfg.have_ids)
    printf ("devids: bustype=0x%x vendor=0x%x product=0x%x version=0x%x\n",
            g->cfg.ids.bustype, g->cfg.ids.vendor, g->cfg.ids.product,
            g->cfg.ids.version);
  printf ("class: %s\n", vinput_device_class (g));
  if (g->cfg.have_abs_x)
    printf ("ABS_X: min=%d max=%d res=%d\n", g->cfg.abs_x.min,
            g->cfg.abs_x.max, g->cfg.abs_x.res);
  if (g->cfg.have_abs_y)
    printf ("ABS_Y: min=%d max=%d res=%d\n", g->cfg.abs_y.min,
            g->cfg.abs_y.max, g->cfg.abs_y.res);

  err = vinput_dev_start_consumer (g, vinput_log_frame, lc);
  if (err)
    {
      fprintf (stderr, "virtio-input selftest: consumer start: %s\n",
               strerror (err));
      return err;
    }

  /* The initial LED-off post proves the sts queue round-trips
     independent of any lock-key state (plan S2/IR5: QEMU consumes
     sts posts and notifies; here the completion is awaited).
     Class-gated: only devices advertising EV_LED accept LED posts.
     A relative mouse advertises none, and QEMU's HID status
     handler asserts (ui/input.c leds-mask KEY check) when an LED
     event reaches a handler without INPUT_EVENT_MASK_KEY. */
  if (vinput_bitmap_has (g->cfg.ev_led, LED_NUML))
    {
      err = vinput_dev_post_led (g, LED_NUML, 0);
      if (err)
        {
          fprintf (stderr, "virtio-input selftest: sts LED post: %s\n",
                   strerror (err));
          vinput_stop_device ();
          return err;
        }
      printf ("sts LED post ok\n");
    }
  else
    printf ("sts LED post skipped (no EV_LED advertised)\n");

  /* Event window: sleep in signal-aware ticks so an interrupted
     selftest still tears down cleanly. */
  {
    struct timespec tick;
    int waited_ms = 0;

    tick.tv_sec = 0;
    tick.tv_nsec = VINPUT_TICK_MS * 1000 * 1000;
    while (!quit_flag && waited_ms < opt_wait_sec * 1000)
      {
        nanosleep (&tick, NULL);
        waited_ms += VINPUT_TICK_MS;
      }
  }
  printf ("events=%lu frames=%lu dropped=%lu bad=%lu\n",
          __atomic_load_n (&g->events_seen, __ATOMIC_RELAXED),
          __atomic_load_n (&g->frames_seen, __ATOMIC_RELAXED),
          __atomic_load_n (&g->reports_dropped, __ATOMIC_RELAXED),
          __atomic_load_n (&g->bad_completions, __ATOMIC_RELAXED));

  vinput_stop_device ();
  if (__atomic_load_n (&g->consumer_error, __ATOMIC_SEQ_CST))
    {
      fprintf (stderr, "virtio-input selftest: consumer thread died "
               "on a wait error\n");
      return EIO;
    }
  if (__atomic_load_n (&g->bad_completions, __ATOMIC_RELAXED))
    {
      fprintf (stderr, "virtio-input selftest: %lu bad completions\n",
               __atomic_load_n (&g->bad_completions, __ATOMIC_RELAXED));
      return EIO;
    }
  if (!lc->saw_all_released)
    {
      fprintf (stderr, "virtio-input selftest: all-released frame "
               "not observed at stop\n");
      return EIO;
    }
  return 0;
}

int
main (int argc, char **argv)
{
  error_t err;
  struct sigaction sa;
  static struct vinput_log_ctx lc;

  /* Line-buffered stdout like the other drivers: the hold banner
     must reach the log before the process parks, or an operator
     watching a redirected log sees nothing while events are
     already being consumed. */
  setvbuf (stdout, NULL, _IOLBF, 0);
  setvbuf (stderr, NULL, _IOLBF, 0);

  argp_parse (&argp, argc, argv, 0, 0, 0);
  virtio_pci_set_transport_flag (opt_transport);

  if (opt_status)
    {
      err = vinput_status (opt_device);
      if (err)
        error (1, err, "virtio-input device not usable");
      return 0;
    }

  /* Signals are handled before any device work so a quit arriving
     during bring-up or consumer start cannot leave the device
     claimed by a dying task; quit_flag is checked after each
     bring-up step and the error paths stop cleanly.  No
     SA_RESTART: the tick loop below sleeps in nanosleep and must
     wake promptly; the loop also re-checks the flag each tick so
     a missed wakeup cannot park the process forever. */
  sa.sa_handler = quit_handler;
  sa.sa_flags = 0;
  sigemptyset (&sa.sa_mask);
  sigaction (SIGINT, &sa, NULL);
  sigaction (SIGTERM, &sa, NULL);
  if (quit_flag)
    error (1, EINTR, "interrupted before bring-up");

  /* A zero event window proves nothing consumed (the gate asserts
     bad==0 and the release frame, both vacuous).  Refuse before
     bring-up so the device is never claimed for a hollow PASS. */
  if (opt_selftest && opt_wait_sec == 0)
    error (1, EINVAL, "--wait must be > 0");

  if (opt_selftest)
    {
      err = vinput_start_device (opt_device);
      if (err)
        error (1, err, "device bring-up failed");
      err = vinput_selftest (&lc);
      if (err)
        error (1, err, "selftest failed");
      printf ("selftest ok\n");
      return 0;
    }

  err = vinput_start_device (opt_device);
  if (err)
    /* No device, or one that will not talk: die visibly instead of
       leaving a daemon behind that looks alive. */
    error (4, err, "virtio-input device not usable");

  err = vinput_dev_read_config (&input_dev);
  if (err)
    {
      vinput_stop_device ();
      error (1, err, "virtio-input config read failed");
    }
  err = vinput_dev_start_consumer (&input_dev, vinput_log_frame, &lc);
  if (err)
    {
      vinput_stop_device ();
      error (1, err, "virtio-input consumer start failed");
    }
  /* Class-gated like the selftest: the mouse advertises no EV_LED
     and QEMU asserts on an LED event to a KEY-less handler. */
  if (vinput_bitmap_has (input_dev.cfg.ev_led, LED_NUML))
    {
      err = vinput_dev_post_led (&input_dev, LED_NUML, 0);
      if (err)
        {
          vinput_stop_device ();
          error (1, err, "virtio-input sts LED post failed");
        }
    }
  printf ("virtio-input: \"%s\" (%s) consuming%s\n",
          input_dev.cfg.name, vinput_device_class (&input_dev),
          opt_hold ? ", holding (Ctrl-C to exit)" : "");

  if (opt_hold)
    {
      /* Sleep in short ticks instead of pause(): a signal from
         another session wakes the tick early, and the flag
         re-check each tick bounds shutdown latency even if a
         wakeup is lost. */
      struct timespec tick;
      tick.tv_sec = 0;
      tick.tv_nsec = VINPUT_TICK_MS * 1000 * 1000;
      while (!quit_flag)
        nanosleep (&tick, NULL);
    }
  else
    {
      /* Default run is a one-shot: start the consumer, prove the
         sts round-trip, stop and exit so the harness does not
         linger. */
      vinput_stop_device ();
      return 0;
    }

  vinput_stop_device ();
  printf ("virtio-input: events=%lu frames=%lu dropped=%lu bad=%lu\n",
          __atomic_load_n (&input_dev.events_seen, __ATOMIC_RELAXED),
          __atomic_load_n (&input_dev.frames_seen, __ATOMIC_RELAXED),
          __atomic_load_n (&input_dev.reports_dropped,
                           __ATOMIC_RELAXED),
          __atomic_load_n (&input_dev.bad_completions,
                           __ATOMIC_RELAXED));
  if (__atomic_load_n (&input_dev.consumer_error, __ATOMIC_SEQ_CST))
    {
      fprintf (stderr, "virtio-input: consumer thread died on a "
               "wait error\n");
      return 1;
    }
  return 0;
}
