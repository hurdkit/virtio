/* virtio-vsock Unix-socket proxy endpoint (plan Phase 2, section
   5.3 Option B): the driver engine is exposed to guest processes
   as AF_LOCAL (Unix) stream sockets.  Each configured listen path
   maps to one (dst CID, dst port) tuple; an accepted Unix
   connection is proxied to a guest-initiated vsock connection
   (the Phase 1 client shape).  Guest-initiated listeners (guest
   ports accepting host-initiated connects) are proxied the other
   way: a host connection to a listening guest port is handed to
   the Unix client that connected to the mapped path (listen
   direction, plan section 1 committed scope).

   This is deliberately NOT an AF_VSOCK socket family: Hurd has no
   PF_VSOCK domain number (PF_MAX=27 in the glibc Hurd headers),
   and the native family server at /servers/socket/<n> is the
   downstream M4 project.  The proxy needs zero new Hurd/glibc
   surface: stock pflocal serves AF_LOCAL, and guest clients use
   ordinary socket(AF_UNIX)/connect().  Never describe the proxy
   as AF_VSOCK support (serial/term lesson: protocol-correct is
   not the same as reachable by stock clients under their native
   API).

   Copy-loop semantics (plan section 6.4): the vsock side is
   credit-paced (TX blocks when the peer window is exhausted =>
   not writable, Linux notify_poll_out has_space>0); the Unix fd
   side honors O_NONBLOCK (a nonblocking guest client gets polling
   backpressure, never a blocking copy thread stuck in the driver).
   Copy threads therefore poll over {Unix fd, connection readable/
   writable} with per-direction staging buffers bounded by the
   credit window, so neither side's blocking wedges the other.
   Disconnect mapping: Unix EOF <- vsock RST/SHUTDOWN(clean EOF);
   fd close -> vsock close policy (SHUTDOWN both, bounded drain,
   RST on timeout).  EINTR propagates as EOF-equivalent close. */

#ifndef VIRTIO_VSOCK_PROXY_H
#define VIRTIO_VSOCK_PROXY_H

#include <stddef.h>

struct vvsock;
struct vvsock_conn;

/* Run the proxy serve loop until *STOP (an int flag the caller
   owns; the loop polls it at 100 ms slices) flips nonzero or a
   fatal accept error occurs.  Brings listeners up on entry: for
   each mapping, creates an AF_LOCAL listen socket at PATH (unlinking
   any stale socket file first) mapped to (CID, PORT).  Mappings
   with LISTEN set additionally register a guest vsock listener on
   PORT: host-initiated connects arriving there are queued for the
   next Unix client that connects to PATH (one outstanding inbound
   connection per path; further host connects to a busy path are
   RST by the engine when no accept is pending -- the accept queue
   holds the one).

   Caller contract: consumers are already started (engine bring-up
   done).  Returns 0 on clean stop, an errno on fatal error.
   Connections in flight at stop are closed (fd + conn). */
error_t vvsock_proxy_serve (struct vvsock *d, int *stop);

/* One proxy mapping.  PATH_LIVE is set by the serve loop while the
   listen socket node exists (tests poll it instead of guessing). */
struct vvsock_proxy_map
{
  const char *path;   /* AF_LOCAL listen path */
  unsigned long long cid; /* dst CID (guest-initiated direction) */
  unsigned long port;     /* dst/listen vsock port */
  int listen_guest;       /* also accept host-initiated on PORT */
};

extern struct vvsock_proxy_map *vvsock_proxy_maps;
extern int vvsock_proxy_nmaps;

/* Build the default mapping set from the harness --port/--cid.
   Called once by virtio-vsock.c before serving. */
void vvsock_proxy_set_default (unsigned long long cid,
                               unsigned long port);

/* Thread trampoline for the serve loop (harness runs it on its
   own thread so main can translate signals into *STOP). */
struct vvsock_proxy_thread_args
{
  struct vvsock *d;
  int *stop;
  error_t err;
};
void *vvsock_proxy_thread_main (void *arg);

#endif /* VIRTIO_VSOCK_PROXY_H */
