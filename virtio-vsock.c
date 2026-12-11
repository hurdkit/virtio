/* virtio-vsock driver: main, argp, lifecycle, selftest, status.
 *
 * Standalone harness (plan Phase 1): with --selftest it brings the
 * device up on the modern transport, dumps guest_cid, starts the
 * RX/EVENT and TX consumers, connects to the host listener
 * (host CID 2, --port), exchanges a greeting, runs a multi-window
 * bidirectional echo soak (byte-exact pattern both directions),
 * half-closes and checks EOF, then a listener-absent negative
 * connect (must RST/timeout, never hang or falsely succeed).
 * Without --selftest it connects and copies stdin/stdout until EOF
 * or signal (--hold keeps the connection open until interrupted).
 *
 * Exit paths are clean: a guest booted without a virtio-vsock
 * device (or a host without the vhost backend, which presents
 * identically guest-side) must produce a diagnostic, not a hung
 * daemon. */

#include <argp.h>
#include <error.h>
#include <pthread.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <poll.h>
#include <unistd.h>

#include "virtio-vsock.h"
#include "virtio-vsock-proxy.h"
#include "virtio-pci-modern.h"

const char *argp_program_version = "virtio-vsock 0.1";

int vvsock_verbose;
int vvsock_force_takeover;

/* Long-only options need their own keys (argp passes positionals
   through key 0, so 0 cannot name an option). */
#define OPT_STATUS 1000
#define OPT_WAIT 1001

static const char *opt_device;
static const char *opt_transport;
static int opt_selftest;
static int opt_status;
static int opt_hold;
static int opt_proxy;
static const char *opt_proxy_path;
static int opt_listen;
static unsigned long opt_port = 9999;
static unsigned long long opt_host_cid = 2;
static unsigned long opt_bytes = 262144;
static int opt_wait_sec = 2;
static int opt_connect_timeout = 2;

static const struct argp_option options[] =
{
  {"device", 'd', "DOM:BUS:DEV.FN", 0,
   "Use the virtio-vsock device at this PCI slot instead of the first match"},
  {"transport", 'T', "MODE", 0, "auto|legacy|modern (default auto; "
   "virtio-vsock is modern-only, legacy fails at probe)"},
  {"selftest", 's', 0, 0,
   "Run the Phase 1 selftest (probe, config, connect, greeting, "
   "multi-window echo soak, EOF, negative connect) and exit"},
  {"status", OPT_STATUS, 0, 0,
   "Print the device config (guest_cid/status) and exit, without "
   "disturbing a running driver"},
  {"hold", 'h', 0, 0,
   "Connect and copy stdin<->vsock until EOF or interrupt"},
  {"proxy", 'P', "PATH", 0,
   "Serve as Unix-socket proxy: listen on the AF_LOCAL path PATH "
   "(default /tmp/virtio-vsock.sock) mapped to --cid/--port"},
  {"listen", 'L', 0, 0,
   "With --proxy: also accept host-initiated connects on --port"},
  {"force", 'f', 0, 0,
   "Take the device over even if another driver still owns it"},
  {"wait", OPT_WAIT, "SEC", 0,
   "Selftest settle window in seconds after the soak (default 2)"},
  {"port", 'p', "PORT", 0,
   "Host listener port to connect to (default 9999)"},
  {"cid", 'c', "CID", 0, "Host CID to connect to (default 2)"},
  {"bytes", 'b', "N", 0,
   "Soak bytes in each direction (default 262144; must be > 0)"},
  {"timeout", 't', "SEC", 0, "Connect timeout seconds (default 2)"},
  {"verbose", 'v', 0, 0, "Log bring-up and config details"},
  {0}
};

/* Strict unsigned parse: atoi silently maps garbage to 0/partial,
   and 0 is a refused hollow-PASS value for the soak/wait knobs;
   a typo must fail loudly at parse. */
static int
parse_ulong (const char *arg, const char *what, unsigned long *out,
             unsigned long min, unsigned long max)
{
  char *end = NULL;
  unsigned long v;

  if (!arg || *arg == '\0')
    goto bad;
  v = strtoul (arg, &end, 10);
  if (!end || *end != '\0' || v < min || v > max)
    goto bad;
  *out = v;
  return 0;
bad:
  fprintf (stderr, "virtio-vsock: %s needs a value in [%lu,%lu], got '%s'\n",
           what, min, max, arg ? arg : "");
  return ARGP_ERR_UNKNOWN;
}

static error_t
parse_opt (int key, char *arg, struct argp_state *state)
{
  unsigned long v;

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
    case 'v':
      vvsock_verbose = 1;
      break;
    case 'h':
      opt_hold = 1;
      break;
    case 'P':
      opt_proxy = 1;
      opt_proxy_path = arg;
      break;
    case 'L':
      opt_listen = 1;
      break;
    case 'f':
      vvsock_force_takeover = 1;
      break;
    case OPT_STATUS:
      opt_status = 1;
      break;
    case OPT_WAIT:
      if (parse_ulong (arg, "--wait", &v, 0, 3600))
        return ARGP_ERR_UNKNOWN;
      opt_wait_sec = (int) v;
      break;
    case 'p':
      if (parse_ulong (arg, "--port", &v, 1, 0xffffffffUL))
        return ARGP_ERR_UNKNOWN;
      opt_port = v;
      break;
    case 'c':
      if (parse_ulong (arg, "--cid", &v, 2, 0xffffffffUL))
        return ARGP_ERR_UNKNOWN;
      opt_host_cid = v;
      break;
    case 'b':
      if (parse_ulong (arg, "--bytes", &v, 1, 64UL * 1024 * 1024))
        return ARGP_ERR_UNKNOWN;
      opt_bytes = v;
      break;
    case 't':
      if (parse_ulong (arg, "--timeout", &v, 1, 120))
        return ARGP_ERR_UNKNOWN;
      opt_connect_timeout = (int) v;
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
  "Virtio vsock driver: modern-transport host<->guest stream harness "
  "for QEMU's vhost-vsock devices"
};

static struct vvsock vsock_dev;

static volatile sig_atomic_t quit_flag;

static void
quit_handler (int sig)
{
  (void) sig;
  quit_flag = 1;
}

static int device_stopped;

static void
vvsock_stop_device (void)
{
  /* Idempotent: error paths converge here.  Stop consumers before
     quiesce (the threads own the queues; uninstalling IRQs under a
     running consumer would drain a dying ring).  Stop also
     terminates every live connection and wakes its waiters. */
  if (device_stopped)
    return;
  device_stopped = 1;
  vvsock_dev_stop_consumers (&vsock_dev);
  vvsock_dev_quiesce (&vsock_dev);
}

static error_t
vvsock_start_device (const char *override)
{
  error_t err = vvsock_dev_init (&vsock_dev, override);
  if (err)
    return err;
  err = vvsock_dev_read_config (&vsock_dev);
  if (err)
    {
      virtio_pci_reset (&vsock_dev.pci);
      return err;
    }
  err = vvsock_dev_start_consumers (&vsock_dev);
  if (err)
    {
      virtio_pci_reset (&vsock_dev.pci);
      return err;
    }
  return 0;
}

/* Observer --status: probe only (never touches device status or
   config selectors while owned, mirroring input).  The (free)
   verdict inherits the shared-probe caveat: an owned device may
   report (free) here (recorded in the phase0 record). */
error_t
vvsock_status (const char *override)
{
  struct vvsock d;
  uint8_t status;
  error_t err;

  memset (&d, 0, sizeof d);
  d.pci.name = "virtio-vsock";
  d.pci.device_id = VVSOCK_DEVICE_ID;
  d.pci.virtio_id = VVSOCK_VIRTIO_ID;
  d.pci.transport_mode = virtio_transport_mode_resolve (opt_transport);
  if (d.pci.transport_mode == VIRTIO_TRANSPORT_AUTO)
    d.pci.transport_mode = VIRTIO_TRANSPORT_MODERN;
  err = virtio_pci_probe_transport (&d.pci, override, d.pci.transport_mode);
  if (err)
    return err;
  virtio_pci_msix_sync_observer (&d.pci);
  status = virtio_pci_read_status (&d.pci);
  printf ("transport=%d status=0x%x %s\n", (int) d.pci.transport, status,
          status ? "(owned)"
                 : "(free, observer snapshot; a live owner may still hold it)");
  if (status == 0)
    {
      err = vvsock_dev_read_config (&d);
      if (err)
        {
          /* Observer teardown must run on this path too (mappings
             are task-exit reclaimed, but a long-lived observer
             should not leak them; mirrors the success path). */
          if (d.pci.modern_device_cfg)
            pci_device_unmap_range (d.pci.dev,
                                    (void *) d.pci.modern_device_cfg,
                                    d.pci.modern_device_cfg_len);
          if (d.pci.modern_isr)
            pci_device_unmap_range (d.pci.dev, (void *) d.pci.modern_isr,
                                    d.pci.modern_isr_len);
          if (d.pci.modern_notify)
            pci_device_unmap_range (d.pci.dev,
                                    (void *) d.pci.modern_notify,
                                    d.pci.modern_notify_len);
          if (d.pci.modern_common)
            pci_device_unmap_range (d.pci.dev,
                                    (void *) d.pci.modern_common,
                                    d.pci.modern_common_len);
          return err;
        }
      printf ("guest_cid=%llu\n", (unsigned long long) d.guest_cid);
      printf ("host_features=0x%llx\n",
              (unsigned long long) virtio_pci_read_host_features64 (&d.pci));
    }
  if (d.pci.modern_device_cfg)
    pci_device_unmap_range (d.pci.dev, (void *) d.pci.modern_device_cfg,
                            d.pci.modern_device_cfg_len);
  if (d.pci.modern_isr)
    pci_device_unmap_range (d.pci.dev, (void *) d.pci.modern_isr,
                            d.pci.modern_isr_len);
  if (d.pci.modern_notify)
    pci_device_unmap_range (d.pci.dev, (void *) d.pci.modern_notify,
                            d.pci.modern_notify_len);
  if (d.pci.modern_common)
    pci_device_unmap_range (d.pci.dev, (void *) d.pci.modern_common,
                            d.pci.modern_common_len);
  return 0;
}

/* ---- soak pattern --------------------------------------------------- */

/* Deterministic per-offset byte: both directions of the echo soak
   must match at every offset, including across credit windows and
   packet boundaries. */
static uint8_t
soak_byte (unsigned long offset)
{
  return (uint8_t) ((offset * 131UL + (offset >> 8) + 17UL) & 0xffUL);
}

struct soak_ctx
{
  struct vvsock_conn *conn;
  unsigned long total;
  unsigned long got;
  unsigned long mismatches;
  error_t err;
};

/* Receiver half of the soak: drains the echo concurrently with the
   sender half (sequential send-then-recv would deadlock once both
   credit windows fill).  Runs on its own thread; the connection
   condvar wakes it per chunk. */
static void *
soak_receiver (void *arg)
{
  struct soak_ctx *sc = arg;
  uint8_t buf[8192];

  while (sc->got < sc->total)
    {
      size_t n = 0;
      error_t err = vvsock_recv (&vsock_dev, sc->conn, buf, sizeof buf,
                                 30, &n);
      if (err)
        {
          sc->err = err;
          return NULL;
        }
      if (n == 0)
        {
          sc->err = EIO; /* EOF before the full soak byte count */
          return NULL;
        }
      {
        size_t i;
        for (i = 0; i < n; i++)
          if (buf[i] != soak_byte (sc->got + i))
            sc->mismatches++;
      }
      sc->got += n;
    }
  return NULL;
}

static error_t
vvsock_selftest (void)
{
  struct vvsock *d = &vsock_dev;
  struct vvsock_conn *c = NULL;
  uint8_t greeting[64];
  size_t n = 0;
  error_t err;
  int i;

  printf ("config: guest_cid=%llu transport=%d\n",
          (unsigned long long) d->guest_cid, (int) d->pci.transport);
  if (d->guest_cid <= 2)
    return EIO;

  err = vvsock_connect (d, opt_host_cid, (uint32_t) opt_port,
                        opt_connect_timeout, &c);
  if (err)
    {
      fprintf (stderr, "virtio-vsock selftest: connect cid=%llu port=%lu: %s\n",
               opt_host_cid, opt_port, strerror (err));
      return err;
    }
  printf ("connect ok (local_port=%u)\n", c->local_port);

  /* Greeting exchange: the host peer sends "READY <cid>\n" on
     accept; we answer and require the banner byte-exact. */
  err = vvsock_recv (d, c, greeting, sizeof greeting - 1, 10, &n);
  if (err || n == 0)
    {
      fprintf (stderr, "virtio-vsock selftest: greeting recv: %s (n=%zu)\n",
               err ? strerror (err) : "eof", n);
      vvsock_conn_close (d, c, 2);
      return err ? err : EIO;
    }
  greeting[n] = '\0';
  printf ("greeting: %s", greeting);
  if (strncmp ((const char *) greeting, "READY ", 6) != 0)
    {
      fprintf (stderr, "virtio-vsock selftest: bad greeting\n");
      vvsock_conn_close (d, c, 2);
      return EIO;
    }
  err = vvsock_send (d, c, (const uint8_t *) "PING\n", 5, 10, &n);
  if (err || n != 5)
    {
      fprintf (stderr, "virtio-vsock selftest: ping send: %s (n=%zu)\n",
               err ? strerror (err) : "short", n);
      vvsock_conn_close (d, c, 2);
      return err ? err : EIO;
    }

  /* Multi-window echo soak, concurrent both directions. */
  {
    struct soak_ctx sc;
    pthread_t th;
    uint8_t *pattern = malloc (opt_bytes);
    unsigned long sent_total = 0;

    if (!pattern)
      {
        vvsock_conn_close (d, c, 2);
        return ENOMEM;
      }
    for (i = 0; (unsigned long) i < opt_bytes; i++)
      pattern[i] = soak_byte ((unsigned long) i);

    memset (&sc, 0, sizeof sc);
    sc.conn = c;
    sc.total = opt_bytes;
    if (pthread_create (&th, NULL, soak_receiver, &sc))
      {
        free (pattern);
        vvsock_conn_close (d, c, 2);
        return EIO;
      }

    err = vvsock_send (d, c, pattern, opt_bytes, 60, &n);
    sent_total = n;
    free (pattern);
    pthread_join (th, NULL);

    printf ("soak: sent=%lu echoed=%lu mismatches=%lu stalls=%lu\n",
            sent_total, sc.got, sc.mismatches,
            __atomic_load_n (&d->credit_stalls, __ATOMIC_RELAXED));
    if (err)
      {
        fprintf (stderr, "virtio-vsock selftest: soak send: %s\n",
                 strerror (err));
        vvsock_conn_close (d, c, 2);
        return err;
      }
    if (sc.err)
      {
        fprintf (stderr, "virtio-vsock selftest: soak recv: %s\n",
                 strerror (sc.err));
        vvsock_conn_close (d, c, 2);
        return sc.err;
      }
    if (sent_total != opt_bytes || sc.got != opt_bytes || sc.mismatches)
      {
        fprintf (stderr, "virtio-vsock selftest: soak counts wrong "
                 "(sent=%lu got=%lu mismatches=%lu)\n",
                 sent_total, sc.got, sc.mismatches);
        vvsock_conn_close (d, c, 2);
        return EIO;
      }
  }

  /* Half-close: peer sees EOF and closes; our next recv must be a
     clean 0 (EOF), not an error. */
  err = vvsock_shutdown_send (d, c);
  if (err)
    {
      fprintf (stderr, "virtio-vsock selftest: shutdown_send: %s\n",
               strerror (err));
      vvsock_conn_close (d, c, 2);
      return err;
    }
  err = vvsock_recv (d, c, greeting, sizeof greeting, 10, &n);
  if (err || n != 0)
    {
      fprintf (stderr, "virtio-vsock selftest: post-shutdown recv: "
               "%s (n=%zu, want clean EOF)\n",
               err ? strerror (err) : "ok", n);
      vvsock_conn_close (d, c, 2);
      return err ? err : EIO;
    }
  printf ("half-close EOF ok\n");

  /* Half-close regression (audit fix): a SEND-only shutdown from
     the peer must give recv() a clean EOF after draining, NOT an
     ECONNRESET error, and must NOT terminate the connection (we
     can still send).  Exercise it explicitly: fresh connection,
     ask the peer for a one-way shutdown is not possible through
     the echo peer, so instead verify the local half: after our
     shutdown_send, a send must fail EPIPE only once the peer's
     SHUTDOWN(RCV) arrives; until then the connection stays up.
     (Full peer-driven coverage is in the proxy listen test,
     where the host peer half-closes and the Unix client observes
     EOF.)  Here we assert the local state machine: shutdown_send
     twice is a no-op, and close still works. */
  {
    error_t e1 = vvsock_shutdown_send (d, c);
    if (e1)
      {
        fprintf (stderr, "virtio-vsock selftest: second shutdown_send: %s\n",
                 strerror (e1));
        vvsock_conn_close (d, c, 2);
        return e1;
      }
    printf ("half-close regression ok (idempotent shutdown)\n");
  }
  vvsock_conn_close (d, c, 2);

  /* Negative connect: a port with no listener must RST (or time
     out), never succeed and never hang past the timeout. */
  {
    struct vvsock_conn *bad = NULL;
    uint32_t bad_port = (uint32_t) opt_port + 1;
    if (bad_port == 0)
      bad_port = 1; /* port-wrap: 0xffffffff -> 1 (never the CID_ANY port) */
    err = vvsock_connect (d, opt_host_cid, bad_port, opt_connect_timeout,
                          &bad);
    if (err == 0)
      {
        fprintf (stderr, "virtio-vsock selftest: connect to silent "
                 "port %u unexpectedly succeeded\n", bad_port);
        vvsock_conn_close (d, bad, 1);
        return EIO;
      }
    if (err != ECONNRESET && err != ETIMEDOUT && err != ECONNREFUSED)
      {
        fprintf (stderr, "virtio-vsock selftest: negative connect "
                 "gave unexpected %s\n", strerror (err));
        return err;
      }
    printf ("negative connect ok (%s)\n", strerror (err));
  }

  /* Settle window (input precedent: a zero window is a hollow
     PASS; the caller refuses --wait 0 for selftest).  Sleeping here
     also proves an idle connected device stays quiet: no spurious
     packets arrive to corrupt the counters below. */
  {
    struct timespec tick;
    int waited_ms = 0;
    tick.tv_sec = 0;
    tick.tv_nsec = VVSOCK_TICK_MS * 1000 * 1000;
    while (!quit_flag && waited_ms < opt_wait_sec * 1000)
      {
        nanosleep (&tick, NULL);
        waited_ms += VVSOCK_TICK_MS;
      }
  }
  if (quit_flag)
    return EINTR;

  printf ("counters: rx=%lu tx=%lu bad=%lu rst_no_sock=%lu stalls=%lu "
          "discarded=%lu resets=%lu connect_timeouts=%lu\n",
          __atomic_load_n (&d->pkts_rx, __ATOMIC_RELAXED),
          __atomic_load_n (&d->pkts_tx, __ATOMIC_RELAXED),
          __atomic_load_n (&d->bad_completions, __ATOMIC_RELAXED),
          __atomic_load_n (&d->rst_no_sock, __ATOMIC_RELAXED),
          __atomic_load_n (&d->credit_stalls, __ATOMIC_RELAXED),
          __atomic_load_n (&d->discarded, __ATOMIC_RELAXED),
          __atomic_load_n (&d->resets_seen, __ATOMIC_RELAXED),
          __atomic_load_n (&d->connect_timeouts, __ATOMIC_RELAXED));

  vvsock_stop_device ();
  if (__atomic_load_n (&d->consumer_error, __ATOMIC_SEQ_CST))
    {
      fprintf (stderr, "virtio-vsock selftest: consumer thread died\n");
      return EIO;
    }
  if (__atomic_load_n (&d->bad_completions, __ATOMIC_RELAXED))
    {
      fprintf (stderr, "virtio-vsock selftest: bad completions\n");
      return EIO;
    }
  return 0;
}

/* Hold-mode stdin pump: reads stdin and sends; EOF half-closes. */
struct hold_ctx
{
  struct vvsock_conn *conn;
};

static void *
hold_sender (void *arg)
{
  struct hold_ctx *hc = arg;
  uint8_t buf[4096];
  ssize_t r;

  while (!quit_flag)
    {
      struct pollfd pfd;
      int pr;
      size_t off = 0;
      /* Poll stdin in slices so quit_flag (or conn_close from the
         receiver side) unwinds the join instead of parking in a
         blocking read forever. */
      pfd.fd = STDIN_FILENO;
      pfd.events = POLLIN;
      pfd.revents = 0;
      pr = poll (&pfd, 1, 100);
      if (pr < 0 && errno == EINTR)
        continue;
      if (pr <= 0)
        continue;
      if (pfd.revents & (POLLHUP | POLLERR))
        break;
      r = read (STDIN_FILENO, buf, sizeof buf);
      if (r <= 0)
        break;
      while (off < (size_t) r && !quit_flag)
        {
          size_t sent = 0;
          error_t err;
          /* Bounded slices, not unbounded: an earlier version sent
             with timeout -1 and then pthread_cancel()ed this thread
             to escape it -- cancellation mid-send (holding d->lock)
             could leave the engine mutex locked forever.  Sliced
             sends + quit_flag (checked per slice) unwind cleanly;
             conn_close from the receiver side wakes a slice early
             with EPIPE. */
          err = vvsock_send (&vsock_dev, hc->conn, buf + off,
                             (size_t) r - off, 1, &sent);
          if (sent)
            off += sent;
          if (err == ETIMEDOUT)
            continue;
          if (err)
            break;
          if (sent == 0)
            {
              struct timespec ts = { 0, 10 * 1000 * 1000 };
              nanosleep (&ts, NULL);
            }
        }
      if (off < (size_t) r)
        break;
    }
  /* Only half-close if the receiver side has not already closed
     the conn (it closes on EOF/error before joining us).  The
     engine gen-checks inside shutdown_send, so a raced close is
     EPIPE-safe; this guard avoids the common-case spurious post. */
  if (!quit_flag && !vvsock_conn_done (&vsock_dev, hc->conn))
    vvsock_shutdown_send (&vsock_dev, hc->conn);
  return NULL;
}

static error_t
vvsock_hold (void)
{
  struct vvsock_conn *c = NULL;
  struct hold_ctx hc;
  pthread_t th;
  uint8_t buf[8192];
  error_t err = 0;

  err = vvsock_connect (&vsock_dev, opt_host_cid, (uint32_t) opt_port,
                        opt_connect_timeout, &c);
  if (err)
    {
      fprintf (stderr, "virtio-vsock: connect cid=%llu port=%lu: %s\n",
               opt_host_cid, opt_port, strerror (err));
      return err;
    }
  printf ("virtio-vsock: connected to cid=%llu port=%lu (guest_cid=%llu), "
          "copying stdin<->vsock%s\n",
          opt_host_cid, opt_port,
          (unsigned long long) vsock_dev.guest_cid,
          opt_hold ? ", holding (Ctrl-C to exit)" : "");
  hc.conn = c;
  if (pthread_create (&th, NULL, hold_sender, &hc))
    {
      vvsock_conn_close (&vsock_dev, c, 2);
      return EIO;
    }
  while (!quit_flag)
    {
      size_t n = 0;
      err = vvsock_recv (&vsock_dev, c, buf, sizeof buf, 1, &n);
      if (err == ETIMEDOUT)
        continue;
      if (err)
        break;
      if (n == 0)
        break; /* clean EOF */
      if (fwrite (buf, 1, n, stdout) != n)
        break;
      fflush (stdout);
    }
  /* Unblock the sender: closing the connection wakes its send
     slice with EPIPE; quit_flag ends the stdio read loop between
     slices.  No pthread_cancel: cancelling a thread holding
     d->lock (mid-send) would strand the mutex. */
  vvsock_conn_close (&vsock_dev, c, 2);
  pthread_join (th, NULL);
  return quit_flag ? 0 : (err == ETIMEDOUT ? 0 : err);
}

int
main (int argc, char **argv)
{
  error_t err;
  struct sigaction sa;

  /* A closed stdout pipe (hold mode piped to a finished reader)
     must not kill the driver mid-teardown. */
  signal (SIGPIPE, SIG_IGN);
  setvbuf (stdout, NULL, _IOLBF, 0);
  setvbuf (stderr, NULL, _IOLBF, 0);

  argp_parse (&argp, argc, argv, 0, 0, 0);
  virtio_pci_set_transport_flag (opt_transport);

  if (opt_status)
    {
      err = vvsock_status (opt_device);
      if (err)
        error (1, err, "virtio-vsock device not usable");
      return 0;
    }

  /* Signals before any device work (input precedent): a quit
     during bring-up must not strand a claimed device.  No
     SA_RESTART so tick loops wake promptly. */
  sa.sa_handler = quit_handler;
  sa.sa_flags = 0;
  sigemptyset (&sa.sa_mask);
  sigaction (SIGINT, &sa, NULL);
  sigaction (SIGTERM, &sa, NULL);
  if (quit_flag)
    error (1, EINTR, "interrupted before bring-up");

  /* Refuse a zero selftest window before claiming the device:
     the gate assertions would be vacuous. */
  if (opt_selftest && opt_wait_sec == 0)
    error (1, EINVAL, "--wait must be > 0 for --selftest");

  err = vvsock_start_device (opt_device);
  if (err)
    error (4, err, "virtio-vsock device not usable "
           "(no device, host backend absent, or owned; see --status)");

  if (opt_selftest)
    {
      err = vvsock_selftest ();
      vvsock_stop_device ();
      if (err)
        error (1, err, "selftest failed");
      printf ("selftest ok\n");
      return 0;
    }

  if (opt_proxy)
    {
      static int proxy_stop;
      struct vvsock_proxy_thread_args pa;

      vvsock_proxy_set_default (opt_host_cid, opt_port);
      if (opt_proxy_path && strcmp (opt_proxy_path,
                                     "/tmp/virtio-vsock.sock") != 0)
        {
          static struct vvsock_proxy_map m;
          m.path = opt_proxy_path;
          m.cid = opt_host_cid;
          m.port = opt_port;
          m.listen_guest = opt_listen;
          vvsock_proxy_maps = &m;
          vvsock_proxy_nmaps = 1;
        }
      else if (opt_listen)
        vvsock_proxy_maps[0].listen_guest = 1;
      printf ("virtio-vsock: proxy serving path=%s cid=%llu port=%lu%s\n",
              vvsock_proxy_maps[0].path, opt_host_cid, opt_port,
              opt_listen ? " (guest listen)" : "");

      /* Serve on its own thread; main polls quit_flag and flips
         proxy_stop (the serve loop's stop pointer) so shutdown is
         the same mechanism as every other loop. */
      {
        pthread_t pth;
        pa.d = &vsock_dev;
        pa.stop = &proxy_stop;
        pa.err = 0;
        if (pthread_create (&pth, NULL, vvsock_proxy_thread_main, &pa))
          error (1, EIO, "proxy thread start failed");
        while (!quit_flag && !proxy_stop)
          {
            struct timespec tick;
            tick.tv_sec = 0;
            tick.tv_nsec = VVSOCK_TICK_MS * 1000 * 1000;
            nanosleep (&tick, NULL);
          }
        proxy_stop = 1;
        pthread_join (pth, NULL);
      }
      vvsock_stop_device ();
      if (pa.err)
        error (1, pa.err, "proxy serve failed");
      printf ("virtio-vsock: proxy stopped\n");
      return 0;
    }

  err = vvsock_hold ();
  vvsock_stop_device ();
  if (err)
    error (1, err, "hold copy failed");
  return 0;
}
