/* vvsock-client: deterministic AF_UNIX test client for the
   virtio-vsock proxy endpoint (plan Phase 2 evidence).  Stock
   socat is not assumed on the target (absent at plan time), so
   the shipped client is the portable evidence path: it connects
   to the proxy path, runs the greeting exchange, optionally runs
   the multi-window echo soak in both directions, half-closes and
   verifies a clean EOF, and exits nonzero on any mismatch.

   Modes:
     (default)   connect, greeting+PING, --bytes soak, EOF check
     --echo N    after the greeting, echo N bytes back verbatim
                 (host-driven mode: the host sends N bytes, we
                 echo them; used by the guest-listen validation)

   Every socket operation is bounded (timeouts + poll slices) so
   a wedged proxy fails loudly instead of hanging the harness. */

#include <argp.h>
#include <stdint.h>
#include <errno.h>
#include <error.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

const char *argp_program_version = "vvsock-client 0.1";

#define OPT_ECHO 1000

static const char *opt_path = "/tmp/virtio-vsock.sock";
static unsigned long opt_bytes = 262144;
static int opt_echo = -1; /* -1: greeting+soak mode; >=0: echo N bytes */
static int opt_timeout = 10;

static const struct argp_option options[] =
{
  {"path", 'p', "PATH", 0, "Proxy Unix-socket path (default /tmp/virtio-vsock.sock)"},
  {"bytes", 'b', "N", 0, "Soak bytes each direction in default mode (default 262144)"},
  {"echo", OPT_ECHO, "N", 0,
   "Echo mode: greeting, then echo exactly N bytes (host-driven)"},
  {"timeout", 't', "SEC", 0, "Per-phase timeout seconds (default 10)"},
  {"verbose", 'v', 0, 0, "Verbose progress"},
  {0}
};

static int opt_verbose;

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
  fprintf (stderr, "vvsock-client: %s needs [%lu,%lu], got '%s'\n",
           what, min, max, arg ? arg : "");
  return 1;
}

static error_t
parse_opt (int key, char *arg, struct argp_state *state)
{
  unsigned long v;
  (void) state;
  switch (key)
    {
    case 'p':
      opt_path = arg;
      break;
    case 'b':
      if (parse_ulong (arg, "--bytes", &v, 1, 64UL * 1024 * 1024))
        return ARGP_ERR_UNKNOWN;
      opt_bytes = v;
      break;
    case OPT_ECHO:
      if (parse_ulong (arg, "--echo", &v, 0, 64UL * 1024 * 1024))
        return ARGP_ERR_UNKNOWN;
      opt_echo = (int) v;
      break;
    case 't':
      if (parse_ulong (arg, "--timeout", &v, 1, 300))
        return ARGP_ERR_UNKNOWN;
      opt_timeout = (int) v;
      break;
    case 'v':
      opt_verbose = 1;
      break;
    default:
      return ARGP_ERR_UNKNOWN;
    }
  return 0;
}

static const struct argp argp =
{
  options, parse_opt, "[--path=PATH] [--bytes=N] [--echo=N]",
  "AF_UNIX test client for the virtio-vsock proxy"
};

static volatile sig_atomic_t quit_flag;
static void
quit_handler (int sig)
{
  (void) sig;
  quit_flag = 1;
}

/* Read exactly LEN bytes or fail (EOF/timeout/interrupt).  Poll
   slices bound each wait by the overall deadline. */
static int
read_exact (int fd, uint8_t *buf, size_t len, int timeout_sec)
{
  size_t got = 0;
  time_t deadline = time (NULL) + timeout_sec;

  while (got < len)
    {
      struct pollfd pfd;
      int pr;
      ssize_t r;

      if (quit_flag)
        return EINTR;
      pfd.fd = fd;
      pfd.events = POLLIN;
      pfd.revents = 0;
      pr = poll (&pfd, 1, 200);
      if (pr < 0 && errno == EINTR)
        continue;
      if (pr < 0)
        return errno;
      if (pr == 0)
        {
          if (time (NULL) >= deadline)
            return ETIMEDOUT;
          continue;
        }
      if (pfd.revents & (POLLHUP | POLLERR) && !(pfd.revents & POLLIN))
        return EIO;
      r = read (fd, buf + got, len - got);
      if (r == 0)
        return EIO; /* EOF before LEN */
      if (r < 0)
        {
          if (errno == EINTR || errno == EAGAIN)
            continue;
          return errno;
        }
      got += (size_t) r;
    }
  return 0;
}

static int
write_all (int fd, const uint8_t *buf, size_t len, int timeout_sec)
{
  size_t sent = 0;
  time_t deadline = time (NULL) + timeout_sec;

  while (sent < len)
    {
      struct pollfd pfd;
      int pr;
      ssize_t w;

      if (quit_flag)
        return EINTR;
      pfd.fd = fd;
      pfd.events = POLLOUT;
      pfd.revents = 0;
      pr = poll (&pfd, 1, 200);
      if (pr < 0 && errno == EINTR)
        continue;
      if (pr < 0)
        return errno;
      if (pr == 0)
        {
          if (time (NULL) >= deadline)
            return ETIMEDOUT;
          continue;
        }
      w = write (fd, buf + sent, len - sent);
      if (w < 0)
        {
          if (errno == EINTR || errno == EAGAIN)
            continue;
          return errno;
        }
      sent += (size_t) w;
    }
  return 0;
}

static uint8_t
soak_byte (unsigned long offset)
{
  return (uint8_t) ((offset * 131UL + (offset >> 8) + 17UL) & 0xffUL);
}

int
main (int argc, char **argv)
{
  struct sockaddr_un addr;
  struct sigaction sa;
  int fd, err;
  uint8_t greeting[64];
  size_t glen = 0;
  int i;

  signal (SIGPIPE, SIG_IGN);
  setvbuf (stdout, NULL, _IOLBF, 0);
  setvbuf (stderr, NULL, _IOLBF, 0);
  argp_parse (&argp, argc, argv, 0, 0, 0);

  sa.sa_handler = quit_handler;
  sa.sa_flags = 0;
  sigemptyset (&sa.sa_mask);
  sigaction (SIGINT, &sa, NULL);
  sigaction (SIGTERM, &sa, NULL);

  fd = socket (AF_UNIX, SOCK_STREAM, 0);
  if (fd < 0)
    error (1, errno, "socket(AF_UNIX)");
  memset (&addr, 0, sizeof addr);
  addr.sun_family = AF_UNIX;
  if (strlen (opt_path) >= sizeof addr.sun_path)
    error (1, ENAMETOOLONG, "path too long");
  strcpy (addr.sun_path, opt_path);
  if (connect (fd, (struct sockaddr *) &addr, sizeof addr) < 0)
    error (1, errno, "connect %s (is the proxy running?)", opt_path);

  /* Greeting (default mode only): the host listener sends
     "READY <cid>\n" on accept.  Echo mode is host-driven: the
     host peer connects INTO the guest and sends pattern bytes
     directly, so there is no greeting to consume -- requiring
     one would eat 8 pattern bytes and fail (the guest-listen
     validation proved this the hard way). */
  if (opt_echo < 0)
    {
      uint8_t ch;
      while (glen < sizeof greeting - 1)
        {
          err = read_exact (fd, &ch, 1, opt_timeout);
          if (err)
            error (1, err, "greeting read");
          greeting[glen++] = ch;
          if (ch == '\n')
            break;
        }
      greeting[glen] = '\0';
      if (opt_verbose)
        printf ("greeting: %s", greeting);
      if (strncmp ((const char *) greeting, "READY ", 6) != 0)
        error (1, EIO, "bad greeting: %s", greeting);
      err = write_all (fd, (const uint8_t *) "PING\n", 5, opt_timeout);
      if (err)
        error (1, err, "ping write");
    }
  else if (opt_verbose)
    printf ("echo mode: no greeting expected (host-initiated)\n");

  if (opt_echo >= 0)
    {
      /* Echo mode: receive exactly N bytes, verify pattern
         (offset-based, same as the soak), send them back. */
      uint8_t *buf = malloc ((size_t) opt_echo ? (size_t) opt_echo : 1);
      unsigned long mism = 0;
      if (!buf)
        error (1, ENOMEM, "malloc");
      err = read_exact (fd, buf, (size_t) opt_echo, opt_timeout);
      if (err)
        error (1, err, "echo read");
      for (i = 0; i < opt_echo; i++)
        if (buf[i] != soak_byte ((unsigned long) i))
          mism++;
      err = write_all (fd, buf, (size_t) opt_echo, opt_timeout);
      free (buf);
      if (err)
        error (1, err, "echo write");
      if (mism)
        error (1, EIO, "echo pattern mismatches=%lu", mism);
      printf ("echo ok (%d bytes)\n", opt_echo);
      close (fd);
      return 0;
    }

  /* Default mode: send the soak pattern, verify the echo.  The
     sends are chunked so a full proxy window cannot deadlock
     against the unread echo (the host peer echoes concurrently,
     but the proxy buffers are bounded). */
  {
    uint8_t *pattern = malloc (opt_bytes);
    uint8_t *echo = malloc (opt_bytes);
    unsigned long sent = 0, got = 0, mism = 0;

    if (!pattern || !echo)
      error (1, ENOMEM, "malloc");
    for (i = 0; (unsigned long) i < opt_bytes; i++)
      pattern[i] = soak_byte ((unsigned long) i);

    /* Interleave 8 KiB sends with echo reads: read whatever is
       available (bounded poll), keep sending until done, then
       drain. */
    while (sent < opt_bytes || got < opt_bytes)
      {
        if (sent < opt_bytes)
          {
            unsigned long chunk = opt_bytes - sent > 8192 ? 8192
                                                          : opt_bytes - sent;
            err = write_all (fd, pattern + sent, chunk, opt_timeout);
            if (err)
              error (1, err, "soak write at %lu", sent);
            sent += chunk;
          }
        if (got < opt_bytes)
          {
            struct pollfd pfd;
            int pr;
            pfd.fd = fd;
            pfd.events = POLLIN;
            pfd.revents = 0;
            pr = poll (&pfd, 1, 200);
            if (pr < 0 && errno == EINTR)
              continue;
            if (pr < 0)
              error (1, errno, "soak poll");
            if (pr > 0 && (pfd.revents & POLLIN))
              {
                unsigned long want = opt_bytes - got > 8192
                                           ? 8192
                                           : opt_bytes - got;
                ssize_t r = read (fd, echo + got, want);
                if (r == 0)
                  error (1, EIO, "soak EOF at %lu/%lu", got, opt_bytes);
                if (r < 0)
                  {
                    if (errno == EINTR || errno == EAGAIN)
                      continue;
                    error (1, errno, "soak read");
                  }
                got += (unsigned long) r;
              }
            else if (pr > 0 && (pfd.revents & (POLLHUP | POLLERR)))
              error (1, EIO, "soak hangup at %lu/%lu", got, opt_bytes);
          }
        if (quit_flag)
          error (1, EINTR, "interrupted");
      }
    for (i = 0; (unsigned long) i < opt_bytes; i++)
      if (echo[i] != pattern[i])
        mism++;
    free (pattern);
    free (echo);
    printf ("soak ok: %lu bytes, mismatches=%lu\n", opt_bytes, mism);
    if (mism)
      error (1, EIO, "soak mismatches");
  }

  /* Half-close and require a clean EOF. */
  if (shutdown (fd, SHUT_WR) < 0)
    error (1, errno, "shutdown(SHUT_WR)");
  {
    uint8_t b;
    struct pollfd pfd;
    int pr;
    time_t deadline = time (NULL) + opt_timeout;

    pfd.fd = fd;
    pfd.events = POLLIN;
    pfd.revents = 0;
    /* Poll in slices: a single huge poll timeout overflows int
       for large --timeout values and trusts one wakeup.  Slices
       re-check quit_flag and the overall deadline. */
    pr = 0;
    while (pr == 0 && !quit_flag && time (NULL) < deadline)
      {
        int slice_ms = 200;
        long remain = (long) (deadline - time (NULL)) * 1000;
        if (remain < slice_ms)
          slice_ms = remain > 0 ? (int) remain : 0;
        pr = poll (&pfd, 1, slice_ms);
        if (pr < 0 && errno == EINTR)
          pr = 0;
      }
    if (pr <= 0 || !(pfd.revents & POLLIN))
      error (1, ETIMEDOUT, "EOF wait");
    if (read (fd, &b, 1) != 0)
      error (1, EIO, "expected clean EOF after half-close");
    (void) deadline;
  }
  printf ("eof ok\ncheck ok\n");
  close (fd);
  return 0;
}
