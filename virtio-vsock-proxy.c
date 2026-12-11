/* virtio-vsock Unix-socket proxy (see virtio-vsock-proxy.h).

   One accept thread per mapping listens on the AF_LOCAL path and
   spawns a copy-thread pair per accepted Unix connection.  The
   copy loop is poll-driven over {Unix fd, vsock connection}:

     - fd readable  -> read chunk -> vvsock_send (credit-gated,
       short slices so a stuck peer cannot wedge the thread:
       sends use a 1 s timeout and retry until done/EOF).
     - conn readable -> vvsock_recv (1 s slices) -> write to fd,
       honoring O_NONBLOCK by polling fd writability first and
       staging at most one window of bytes (4 KiB).
     - fd writable + staged bytes -> flush.

   Staging buffers are one packet (4 KiB) per direction: bounded,
   so a slow peer on either side cannot grow memory, and the
   credit window (256 KiB buf_alloc) is never overrun because the
   engine's send path blocks on credit instead of the proxy
   pre-staging unboundedly.

   Host-initiated direction (listen_guest mappings): a thread
   blocks in vvsock_accept() on the guest listener port; each
   accepted connection is handed to the next Unix client that
   connects to the mapped path (the accept thread for that path
   checks the pending inbound slot before initiating its own
   vsock connect).  At most one inbound connection is held per
   path: a second host connect while one is pending/being served
   has nowhere to go (the engine accept queue would hold it, but
   the proxy accepts one at a time; see the acceptor loop -- it
   accepts eagerly into the pending slot, so the engine queue
   depth is the real bound and the slot is a handoff, not a queue).

   Stop: *STOP is polled by every loop at <=100 ms slices (accept
   threads use a self-pipe-free poll on the listen fd; copy threads
   use 1 s engine timeouts and check stop between slices).  On
   stop, listen sockets close, in-flight connections close (which
   wakes their copy threads with EPIPE/EOF), and threads join. */

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#include "virtio-vsock.h"
#include "virtio-vsock-proxy.h"

/* Default mapping: one path, host CID 2, harness --port.  The
   harness may extend this later; Phase 2 ships the single-agent
   shape (one well-known control channel), mirroring serial's one
   rendezvous node. */
static struct vvsock_proxy_map default_map[1] =
{
  { "/tmp/virtio-vsock.sock", 2, 9999, 0 },
};

struct vvsock_proxy_map *vvsock_proxy_maps = default_map;
int vvsock_proxy_nmaps = 1;

void
vvsock_proxy_set_default (unsigned long long cid, unsigned long port)
{
  default_map[0].cid = cid;
  default_map[0].port = port;
  vvsock_proxy_maps = default_map;
  vvsock_proxy_nmaps = 1;
}

/* Per-mapping runtime state. */
struct proxy_rt
{
  struct vvsock *d;
  struct vvsock_proxy_map *map;
  int listen_fd;
  struct vvsock_listener *vsock_lst; /* guest listen (listen_guest) */
  struct vvsock_conn *pending_in;    /* host-initiated, awaiting Unix client */
  pthread_mutex_t lock;
  pthread_cond_t pending_cv;
  int *stop;
  pthread_t accept_thr;
  int accept_started;
  pthread_t guest_thr;
  int guest_started;
};

/* Live copy sessions, tracked so stop can close them. */
struct proxy_session
{
  int ufd;
  struct vvsock_conn *conn;
  int closing; /* set under sessions_lock before close(ufd) */
  struct proxy_session *next;
};

static pthread_mutex_t sessions_lock = PTHREAD_MUTEX_INITIALIZER;
static struct proxy_session *sessions;

/* Detached session-thread registry (defined with session threads
   below; declared here so the reap helper can see it). */
struct session_thr;
static pthread_mutex_t sess_thr_lock_fwd = PTHREAD_MUTEX_INITIALIZER;
static struct session_thr *sess_thrs_fwd;

static struct proxy_session *
session_add (int ufd, struct vvsock_conn *conn)
{
  struct proxy_session *s = malloc (sizeof *s);
  if (!s)
    return NULL;
  s->ufd = ufd;
  s->conn = conn;
  s->closing = 0;
  pthread_mutex_lock (&sessions_lock);
  s->next = sessions;
  sessions = s;
  pthread_mutex_unlock (&sessions_lock);
  return s;
}

static void
session_remove (int ufd)
{
  struct proxy_session **pp;
  pthread_mutex_lock (&sessions_lock);
  pp = &sessions;
  while (*pp)
    {
      if ((*pp)->ufd == ufd)
        {
          struct proxy_session *dead = *pp;
          *pp = dead->next;
          free (dead);
          break;
        }
      pp = &(*pp)->next;
    }
  pthread_mutex_unlock (&sessions_lock);
}

/* Wake every live session's copy threads by closing its Unix fd
   (poll/read/write then fail or EOF, threads exit, serve_pair --
   the sole owner -- closes the vsock conn).  Never close conns
   here: serve_pair owns conn lifetime, and a second closer racing
   it would free a slot another thread may already have reused
   (the engine `closed` guard covers the pointer alias only when
   the slot was not yet reallocated). */
/* Wait until every detached session thread has finished (polls
   the shared session list emptiness: serve_pair removes itself
   via session_remove before closing).  Bounded by session drain:
   copy threads exit on fd close / conn done within ~1 s slices. */
/* Reap waits for session threads to unlink themselves.  A thread
   unlinks at exit, after serve_pair's close returns, so reap
   returning implies closes are done.  (Bounded: 10 s ceiling is a
   wedged-copy-thread fuse, after which teardown proceeds and the
   engine `closed` guard keeps any late close a no-op.) */
static void
sessions_reap_all (int *stop)
{
  struct timespec ts = { 0, 20 * 1000 * 1000 };
  int waited_ms = 0;
  (void) stop;
  for (;;)
    {
      struct proxy_session *s;
      struct session_thr *st;
      pthread_mutex_lock (&sessions_lock);
      s = sessions;
      pthread_mutex_unlock (&sessions_lock);
      pthread_mutex_lock (&sess_thr_lock_fwd);
      st = sess_thrs_fwd;
      pthread_mutex_unlock (&sess_thr_lock_fwd);
      if ((!s && !st) || waited_ms > 10000)
        break;
      nanosleep (&ts, NULL);
      waited_ms += 20;
    }
}

static void
sessions_close_all (struct vvsock *d)
{
  struct proxy_session *s;
  (void) d;
  pthread_mutex_lock (&sessions_lock);
  for (s = sessions; s; s = s->next)
    {
      s->closing = 1;
      /* shutdown(), never close(): the fd number stays owned by
         its copy threads until session_remove, so a concurrent
         accept() cannot reuse it under a live poll/read. */
      shutdown (s->ufd, SHUT_RDWR);
    }
  pthread_mutex_unlock (&sessions_lock);
}

/* ---- copy loops ----------------------------------------------------- */

struct copy_ctx
{
  struct proxy_rt *rt;
  int ufd;
  struct vvsock_conn *conn;
  struct proxy_session *session;
  int fd_to_conn_done;
  int conn_to_fd_done;
};

static int
session_closing (struct copy_ctx *cx)
{
  int r;
  if (!cx->session)
    return 0;
  pthread_mutex_lock (&sessions_lock);
  r = cx->session->closing;
  pthread_mutex_unlock (&sessions_lock);
  return r;
}

static int
wait_stop_slice (int *stop, int ms)
{
  struct timespec ts;
  (void) stop;
  ts.tv_sec = ms / 1000;
  ts.tv_nsec = (ms % 1000) * 1000 * 1000;
  nanosleep (&ts, NULL);
  return *stop != 0;
}

/* Unix fd -> vsock: poll fd readable, read a packet chunk, send it
   credit-gated in slices. */
static void *
fd_to_conn_main (void *arg)
{
  struct copy_ctx *cx = arg;
  uint8_t buf[4096];

  while (!*cx->rt->stop && !cx->conn_to_fd_done)
    {
      struct pollfd pfd;
      int pr;

      if (session_closing (cx))
        break;
      pfd.fd = cx->ufd;
      pfd.events = POLLIN;
      pfd.revents = 0;
      pr = poll (&pfd, 1, 100);
      if (pr < 0 && errno == EINTR)
        continue;
      if (pr < 0)
        break;
      if (pr == 0)
        continue; /* stop-flag slice */
      if (pfd.revents & (POLLHUP | POLLERR))
        break;
      if (!(pfd.revents & POLLIN))
        continue;

      {
        ssize_t r = read (cx->ufd, buf, sizeof buf);
        size_t off = 0;
        if (r == 0)
          break; /* Unix EOF */
        if (r < 0)
          {
            if (errno == EINTR || errno == EAGAIN)
              continue;
            break;
          }
        while (off < (size_t) r && !*cx->rt->stop && !cx->conn_to_fd_done)
          {
            size_t sent = 0;
            error_t err = vvsock_send (cx->rt->d, cx->conn, buf + off,
                                       (size_t) r - off, 1, &sent);
            if (sent)
              off += sent;
            if (err == ETIMEDOUT)
              continue; /* credit stall: retry next slice */
            if (err)
              break;
            if (sent == 0)
              wait_stop_slice (cx->rt->stop, 10);
          }
        if (off < (size_t) r)
          break;
      }
    }

  /* EOF direction: half-close so the peer sees EOF after draining.
     Runs before serve_pair's join completes, so CONN is still ours;
     after join, serve_pair alone closes (engine `closed` guard
     covers the failure-path double close). */
  (void) vvsock_shutdown_send (cx->rt->d, cx->conn);
  cx->fd_to_conn_done = 1;
  return NULL;
}

/* Vsock -> Unix fd: recv slices, write with poll for O_NONBLOCK.
   The proxy never sets O_NONBLOCK on accepted fds: poll-before-
   write makes blocking-mode writes safe (single writer per fd),
   and a client-set O_NONBLOCK is honored by the same poll. */
static void *
conn_to_fd_main (void *arg)
{
  struct copy_ctx *cx = arg;
  uint8_t buf[4096];

  while (!*cx->rt->stop)
    {
      size_t got = 0;
      error_t err = vvsock_recv (cx->rt->d, cx->conn, buf, sizeof buf,
                                   1, &got);
      size_t off = 0;

      if (err == ETIMEDOUT)
        continue; /* stop slice */
      if (err)
        break;
      if (got == 0)
        break; /* clean vsock EOF */

      while (off < got && !*cx->rt->stop && !session_closing (cx))
        {
          struct pollfd pfd;
          int pr;
          ssize_t w;

          pfd.fd = cx->ufd;
          pfd.events = POLLOUT;
          pfd.revents = 0;
          pr = poll (&pfd, 1, 100);
          if (pr < 0 && errno == EINTR)
            continue;
          if (pr <= 0)
            continue;
          w = write (cx->ufd, buf + off, got - off);
          if (w > 0)
            {
              off += (size_t) w;
              continue;
            }
          if (w < 0 && (errno == EINTR || errno == EAGAIN
                        || errno == EWOULDBLOCK))
            continue;
          /* EPIPE etc.: guest client gone.  Exit now (not via
             the off<got resync below -- the fd is dead). */
          off = got;
          break;
        }
      if (off < got)
        break;
    }
  cx->conn_to_fd_done = 1;
  return NULL;
}

/* Detached session threads (one per Unix client).  The accept
   loop must never block in serve_pair: a long-lived client would
   starve every later client behind it (accept queues but does not
   serve).  Sessions are tracked in the shared list; stop closes
   their fds (sessions_close_all) and joins via reap. */
static void serve_pair (struct proxy_rt *rt, int ufd,
                          struct vvsock_conn *conn);

struct session_thr
{
  struct proxy_rt *rt;
  int ufd;
  struct vvsock_conn *conn;
  pthread_t thr;
  int started;
  struct session_thr *next;
};

/* registry storage is the _fwd pair above */

static void *
session_thread_main (void *arg)
{
  struct session_thr *st = arg;
  serve_pair (st->rt, st->ufd, st->conn);
  pthread_mutex_lock (&sess_thr_lock_fwd);
  {
    struct session_thr **pp = &sess_thrs_fwd;
    while (*pp && *pp != st)
      pp = &(*pp)->next;
    if (*pp == st)
      *pp = st->next;
  }
  pthread_mutex_unlock (&sess_thr_lock_fwd);
  free (st);
  return NULL;
}

/* Serve one proxied pair until both directions finish or stop. */
static void
serve_pair (struct proxy_rt *rt, int ufd, struct vvsock_conn *conn)
{
  struct copy_ctx cx;
  pthread_t t1, t2;
  int have1 = 0, have2 = 0;

  memset (&cx, 0, sizeof cx);
  cx.rt = rt;
  cx.ufd = ufd;
  cx.conn = conn;
  cx.session = session_add (ufd, conn);

  if (pthread_create (&t1, NULL, fd_to_conn_main, &cx) == 0)
    have1 = 1;
  if (pthread_create (&t2, NULL, conn_to_fd_main, &cx) == 0)
    have2 = 1;
  if (!have1 || !have2)
    {
      /* Half a pair cannot copy: shut the fd so the started
         thread (if any) sees EOF and joins promptly.  Do NOT
         close the conn here -- serve_pair's single close below
         owns it (the old code closed twice; the engine `closed`
         guard made it a no-op, but the second close's linger
         wait was dead time and the pattern invited reuse bugs). */
      shutdown (ufd, SHUT_RDWR);
    }

  if (have1)
    pthread_join (t1, NULL);
  if (have2)
    pthread_join (t2, NULL);

  session_remove (ufd);
  /* Full close per policy (SHUTDOWN both + linger + RST).  If the
     threads ended because *stop flipped, the linger is short. */
  vvsock_conn_close (rt->d, conn, *rt->stop ? 1 : 8);
  close (ufd);
}

/* ---- accept threads ------------------------------------------------- */

/* Guest-listen acceptor: blocks in vvsock_accept (2 s slices so
   stop stays responsive) and parks each accepted connection in
   the pending slot for the next Unix client. */
static void *
guest_accept_main (void *arg)
{
  struct proxy_rt *rt = arg;

  while (!*rt->stop)
    {
      struct vvsock_conn *c = NULL;
      error_t err = vvsock_accept (rt->d, rt->vsock_lst, 2, &c);
      if (err == ETIMEDOUT)
        continue;
      if (err)
        break;
      pthread_mutex_lock (&rt->lock);
      if (rt->pending_in && !*rt->stop)
        {
          /* Slot busy: nobody is coming for this one yet.  Close
             it (the host peer gets RST) rather than queueing
             unboundedly; the next Unix client gets a fresh
             guest-initiated connection instead. */
          struct vvsock_conn *extra = c;
          struct vvsock_conn *keep = rt->pending_in;
          (void) keep;
          pthread_mutex_unlock (&rt->lock);
          vvsock_conn_close (rt->d, extra, 1);
          continue;
        }
      rt->pending_in = c;
      pthread_cond_broadcast (&rt->pending_cv);
      pthread_mutex_unlock (&rt->lock);
    }
  return NULL;
}

/* Unix accept loop for one mapping. */
static void *
unix_accept_main (void *arg)
{
  struct proxy_rt *rt = arg;

  while (!*rt->stop)
    {
      struct pollfd pfd;
      int pr;
      int ufd;

      pfd.fd = rt->listen_fd;
      pfd.events = POLLIN;
      pfd.revents = 0;
      pr = poll (&pfd, 1, 100);
      if (pr < 0 && errno == EINTR)
        continue;
      if (pr <= 0)
        continue; /* stop slice */
      ufd = accept (rt->listen_fd, NULL, NULL);
      if (ufd < 0)
        {
          if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)
            continue;
          break;
        }

      /* Prefer a pending host-initiated connection, else initiate
         a guest->host connect to the mapped tuple. */
      {
        struct vvsock_conn *conn = NULL;
        pthread_mutex_lock (&rt->lock);
        if (rt->pending_in)
          {
            conn = rt->pending_in;
            rt->pending_in = NULL;
          }
        pthread_mutex_unlock (&rt->lock);

        if (!conn)
          {
            error_t err = vvsock_connect (rt->d, rt->map->cid,
                                          (uint32_t) rt->map->port, 5,
                                          &conn);
            if (err)
              {
                fprintf (stderr,
                         "virtio-vsock-proxy: connect cid=%llu port=%lu: %s\n",
                         rt->map->cid, rt->map->port, strerror (err));
                close (ufd);
                continue;
              }
          }
        {
          struct session_thr *st = calloc (1, sizeof *st);
          if (!st)
            {
              vvsock_conn_close (rt->d, conn, 1);
              close (ufd);
              continue;
            }
          st->rt = rt;
          st->ufd = ufd;
          st->conn = conn;
          /* Prepend BEFORE create: reap polls list emptiness and
             must never observe empty while a session is starting. */
          pthread_mutex_lock (&sess_thr_lock_fwd);
          st->next = sess_thrs_fwd;
          sess_thrs_fwd = st;
          pthread_mutex_unlock (&sess_thr_lock_fwd);
          if (pthread_create (&st->thr, NULL, session_thread_main, st) == 0)
            {
              st->started = 1;
              pthread_detach (st->thr);
            }
          else
            {
              pthread_mutex_lock (&sess_thr_lock_fwd);
              {
                struct session_thr **pp = &sess_thrs_fwd;
                while (*pp && *pp != st)
                  pp = &(*pp)->next;
                if (*pp == st)
                  *pp = st->next;
              }
              pthread_mutex_unlock (&sess_thr_lock_fwd);
              serve_pair (rt, ufd, conn);
              free (st);
            }
        }
      }
    }
  return NULL;
}

/* Lockfile fds held for proxy lifetime, one per mapping (the
   flock is released only at process exit; a second in-process
   proxy start on the same path correctly fails EADDRINUSE).
   Bounded by mapping count (1 in the harness). */
static int proxy_lock_fds[16];
static int proxy_lock_nfds;

static error_t
make_listen_socket (const char *path, int *out_fd)
{
  struct sockaddr_un addr;
  int fd;
  size_t len;

  fd = socket (AF_UNIX, SOCK_STREAM, 0);
  if (fd < 0)
    return errno;
  memset (&addr, 0, sizeof addr);
  addr.sun_family = AF_UNIX;
  len = strlen (path);
  if (len >= sizeof addr.sun_path)
    {
      close (fd);
      return ENAMETOOLONG;
    }
  memcpy (addr.sun_path, path, len + 1);
  /* Lockfile guards concurrent proxy starts on the same path
     (the liveness probe below proves listenership but a bare
     probe-connect also lands a phantom session in the live
     proxy's backlog).  The lockfile is created O_EXCL; a stale
     one (dead pid) is reclaimed via the probe result. */
  {
    /* flock() lockfile: the lock is held for the proxy's lifetime
       (fd kept in *out_fd's companion -- see below), so a stale
       file is reclaimed by acquiring the lock, and a live owner
       is detected by LOCK_NB failure.  This closes the hole where
       a dead owner's leftover lockfile blocked restarts forever
       (the probe below also distinguishes, but flock is the
       authority and needs no probe session). */
    char lockpath[sizeof addr.sun_path + 8];
    int lfd;
    snprintf (lockpath, sizeof lockpath, "%s.lock", path);
    lfd = open (lockpath, O_CREAT | O_RDWR, 0644);
    if (lfd < 0)
      {
        error_t e = errno;
        close (fd);
        return e;
      }
    if (flock (lfd, LOCK_EX | LOCK_NB) < 0)
      {
        close (lfd);
        close (fd);
        return EADDRINUSE;
      }
    if (proxy_lock_nfds >= 16)
      {
        /* Cap check BEFORE flock would be ideal, but flock is
           already taken; close releases it.  Crucially do NOT
           unlink the lockfile here: another live proxy may hold
           a NEW lockfile inode after our predecessor unlinked. */
        close (lfd);
        close (fd);
        return EMFILE;
      }
    proxy_lock_fds[proxy_lock_nfds++] = lfd;
  }
  /* Stale-socket handling: flock above is authoritative for
     lockfile-era proxies.  The probe below covers pre-lockfile
     leftovers: connect success = live proxy (fail EADDRINUSE,
     never unlink its path); refused = dead file (safe unlink).
     Note the probe lands a phantom session in a live proxy's
     backlog (accepted, reads EOF, closes) -- harmless, and only
     reachable when flock was acquired (stale/no lockfile era). */
  {
    int probe = socket (AF_UNIX, SOCK_STREAM, 0);
    if (probe >= 0)
      {
        if (connect (probe, (struct sockaddr *) &addr, sizeof addr) == 0)
          {
            close (probe);
            close (fd);
            return EADDRINUSE;
          }
        close (probe);
      }
  }
  unlink (path);
  if (bind (fd, (struct sockaddr *) &addr, sizeof addr) < 0)
    {
      error_t e = errno;
      close (fd);
      {
        char lockpath[sizeof addr.sun_path + 8];
        snprintf (lockpath, sizeof lockpath, "%s.lock", path);
        /* Safe: we hold the flock on this inode. */
        unlink (lockpath);
      }
      return e;
    }
  if (listen (fd, 8) < 0)
    {
      error_t e = errno;
      close (fd);
      unlink (path);
      {
        char lockpath[sizeof addr.sun_path + 8];
        snprintf (lockpath, sizeof lockpath, "%s.lock", path);
        unlink (lockpath);
      }
      return e;
    }
  *out_fd = fd;
  return 0;
}

void *
vvsock_proxy_thread_main (void *arg)
{
  struct vvsock_proxy_thread_args *a = arg;
  a->err = vvsock_proxy_serve (a->d, a->stop);
  return NULL;
}

error_t
vvsock_proxy_serve (struct vvsock *d, int *stop)
{
  /* A guest client that vanishes mid-write must surface as EPIPE
     from write(), never kill the proxy process (serve_pair runs
     on accept threads; the old code died silently on the first
     abrupt client disconnect -- observed in validation when the
     echo client errored out). */
  signal (SIGPIPE, SIG_IGN);
  {
  struct proxy_rt *rts = NULL;
  int n = vvsock_proxy_nmaps;
  int i;
  error_t err = 0;

  if (n <= 0 || !vvsock_proxy_maps)
    return EINVAL;

  rts = calloc ((size_t) n, sizeof *rts);
  if (!rts)
    return ENOMEM;

  /* Bring up listen sockets + guest listeners first; on any
     failure, tear down what came up and return the error.  `upto`
     bounds teardown to initialized slots (destroying a never-
     initialized mutex is UB even if all-zero in practice). */
  int upto = 0;
  for (i = 0; i < n; i++)
    {
      pthread_mutex_init (&rts[i].lock, NULL);
      pthread_cond_init (&rts[i].pending_cv, NULL);
      rts[i].d = d;
      rts[i].map = &vvsock_proxy_maps[i];
      rts[i].listen_fd = -1;
      rts[i].stop = stop;
      err = make_listen_socket (rts[i].map->path, &rts[i].listen_fd);
      if (err)
        {
          fprintf (stderr, "virtio-vsock-proxy: listen %s: %s\n",
                   rts[i].map->path, strerror (err));
          break;
        }
      if (rts[i].map->listen_guest)
        {
          err = vvsock_listen (d, (uint32_t) rts[i].map->port,
                               &rts[i].vsock_lst);
          if (err)
            {
              fprintf (stderr, "virtio-vsock-proxy: guest listen "
                       "port %lu: %s\n", rts[i].map->port, strerror (err));
              break;
            }
        }
      printf ("virtio-vsock-proxy: %s -> cid=%llu port=%lu%s\n",
              rts[i].map->path, rts[i].map->cid, rts[i].map->port,
              rts[i].map->listen_guest ? " (guest listen)" : "");
      upto = i + 1;
    }

  if (!err)
    {
      for (i = 0; i < n; i++)
        {
          if (pthread_create (&rts[i].accept_thr, NULL, unix_accept_main,
                              &rts[i]) == 0)
            rts[i].accept_started = 1;
          else
            err = EIO;
          if (rts[i].vsock_lst
              && pthread_create (&rts[i].guest_thr, NULL, guest_accept_main,
                                 &rts[i]) == 0)
            rts[i].guest_started = 1;
        }
    }

  if (!err)
    {
      /* Park until stop flips (100 ms slices). */
      while (!*stop)
        wait_stop_slice (stop, 100);
    }

  *stop = 1; /* ensure every helper loop observes termination
                (also tells main's poll loop we are done) */
  sessions_close_all (d);
  for (i = 0; i < n; i++)
    {
      if (rts[i].accept_started)
        pthread_join (rts[i].accept_thr, NULL);
      if (rts[i].guest_started)
        pthread_join (rts[i].guest_thr, NULL);
    }
  /* Sessions joined via their accept threads (serve_pair returns
     when both copy threads finish).  Close any stragglers the
     accept threads could not have served (still in sessions list
     because stop raced an accept). */
  sessions_close_all (d);
  sessions_reap_all (stop);

  for (i = 0; i < upto; i++)
    {
      if (rts[i].listen_fd >= 0)
        {
          char lockpath[sizeof ((struct sockaddr_un *) 0)->sun_path + 8];
          close (rts[i].listen_fd);
          unlink (rts[i].map->path);
          snprintf (lockpath, sizeof lockpath, "%s.lock",
                    rts[i].map->path);
          unlink (lockpath);
        }
      pthread_mutex_lock (&rts[i].lock);
      if (rts[i].pending_in)
        {
          struct vvsock_conn *c = rts[i].pending_in;
          rts[i].pending_in = NULL;
          pthread_mutex_unlock (&rts[i].lock);
          vvsock_conn_close (d, c, 1);
          pthread_mutex_lock (&rts[i].lock);
        }
      pthread_mutex_unlock (&rts[i].lock);
      /* Mutex/cond intentionally not destroyed (see free note). */
    }
  /* rts deliberately leaked (process-lifetime, like DMA pools):
     detached session threads may still dereference rt after the
     reap fuse expires; freeing would UAF them.  One serve() per
     process in the harness bounds the leak to one allocation. */
  (void) rts;
  return err;
  }
}
