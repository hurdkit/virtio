/* virtio-serial Hurd integration: the Mach device semantics layer.
   See virtio-serial-serve.c for publication.  One handle per
   device_open; the handle binds a bound port id and forwards
   device_read/write to the engine FIFO and out pool.

   Open-mode policy deliberately diverges from blk/net (plan §5.3):
   a serial port is a symmetric stream, so write-only opens are
   legitimate consumers (a logger) and are accepted alongside
   read-only and read-write; D_NOWAIT is the only other bit allowed.
   Only the first guest open sends PORT_OPEN(1) (engine accounting);
   guest_connected therefore tracks handle count, not identities.

   Blocking semantics: device_read with no D_NOWAIT blocks on the
   engine FIFO (EOF when the port is removed or the driver stops);
   D_NOWAIT reads return D_WOULD_BLOCK with no data.  device_write
   blocks on out-pool slots (D_NOWAIT gives D_WOULD_BLOCK when the
   pool is full before the first chunk).  The serve translator sets
   multithread=1, so a blocked RPC thread does not stall other
   ports' RPCs.

   TTY flavors (for term -T device, plan §6.4): get/set TTY_MODEM
   reports carrier from host_connected (the closest truthful
   mapping: no host peer means no carrier), set_status accepts and
   ignores the term line state (there is no modem to drive), TTY_FLUSH
   drops the FIFO read side, TTY_START/STOP accept-and-ignore,
   break flavors accept-and-ignore.  Unknown flavors refuse. */

#include <errno.h>
#include <stdio.h>
#include <string.h>

#include <device/tty_status.h>

#include "virtio-serial.h"
#include "virtio-serial-hurd.h"

static int
vser_hurd_mode_ok (int mode)
{
  int rw = mode & (D_READ | D_WRITE);

  if (mode & ~(D_READ | D_WRITE | D_NOWAIT))
    return 0;
  return rw != 0;
}

error_t
vser_hurd_init (struct vser_hurd *h, struct vser *d, uint32_t port_id)
{
  memset (h, 0, sizeof *h);
  pthread_mutex_init (&h->lock, NULL);
  h->dev = d;
  h->port_id = port_id;
  return 0;
}

error_t
vser_hurd_open (struct vser_hurd *h, int mode)
{
  error_t err;

  pthread_mutex_lock (&h->lock);
  if (h->opened)
    {
      pthread_mutex_unlock (&h->lock);
      return D_ALREADY_OPEN;
    }
  pthread_mutex_unlock (&h->lock);
  if (!vser_hurd_mode_ok (mode))
    {
      fprintf (stderr, "virtio-serial: open: unsupported mode 0x%x\n",
               mode);
      return D_INVALID_OPERATION;
    }
  err = vser_dev_port_open (h->dev, h->port_id);
  if (err)
    return err == ENODEV ? D_NO_SUCH_DEVICE : D_INVALID_OPERATION;
  pthread_mutex_lock (&h->lock);
  h->opened = 1;
  h->mode = mode & (D_READ | D_WRITE);
  h->nowait = (mode & D_NOWAIT) != 0;
  pthread_mutex_unlock (&h->lock);
  return 0;
}

error_t
vser_hurd_close (struct vser_hurd *h)
{
  /* Idempotent, so a close after a failed open is not an error.
     Snapshot-and-clear under lock: concurrent RPCs snapshot the
     same fields under h->lock, so a close racing a blocked read
     cannot tear them (the read keeps its snapshot and finishes
     against the engine, which handles removal/stop). */
  int was_open;

  pthread_mutex_lock (&h->lock);
  was_open = h->opened;
  h->opened = 0;
  h->mode = 0;
  h->nowait = 0;
  pthread_mutex_unlock (&h->lock);
  if (was_open)
    vser_dev_port_close (h->dev, h->port_id);
  return 0;
}

error_t
vser_hurd_read (struct vser_hurd *h, int mode, recnum_t recnum, void *data,
                int bytes_wanted, int *bytes_read)
{
  size_t nread = 0;
  error_t err;

  int opened, hmode, hnowait;

  (void) recnum; /* streams have no record position */
  *bytes_read = 0;
  pthread_mutex_lock (&h->lock);
  opened = h->opened;
  hmode = h->mode;
  hnowait = h->nowait;
  pthread_mutex_unlock (&h->lock);
  if (!opened)
    return D_INVALID_OPERATION;
  if (!(hmode & D_READ))
    return D_INVALID_OPERATION;
  if (mode & ~D_NOWAIT)
    {
      fprintf (stderr, "virtio-serial: read: unsupported mode 0x%x\n",
               mode);
      return D_INVALID_OPERATION;
    }
  if (bytes_wanted < 0)
    return D_INVALID_SIZE;
  if (bytes_wanted == 0)
    return 0;

  /* Timeout: poll (0) iff NOWAIT was set at OPEN (h->nowait) or
     on this call.  The kernel queues both sync and async NOWAIT
     I/O and never surfaces D_WOULD_BLOCK from a queued char
     read (chario blocks); term deserts DTR on D_WOULD_BLOCK
     (devio.c device_read_reply_inband), so request handlers
     strip NOWAIT (vser_request_mode) to block to completion.
     The handle flag preserves the vser-client bounded-read
     poll, which opens NOWAIT and polls per call: with both
     bits honored, either alone polls and neither blocks. */
  err = vser_dev_port_read (h->dev, h->port_id, data, bytes_wanted,
                            (hnowait || (mode & D_NOWAIT)) ? 0 : -1,
                            &nread);
  *bytes_read = (int) nread;
  if (err == EAGAIN)
    return D_WOULD_BLOCK;
  if (err)
    return D_IO_ERROR;
  /* nread==0 here is the engine's EOF (removed/stopping, drained):
     Mach device_read has no EOF code, an empty return is the
     closest honest answer and term/devio treats it via the
     carrier-off path (TTY_MODEM below). */
  return 0;
}

error_t
vser_hurd_write (struct vser_hurd *h, int mode, recnum_t recnum,
                 const void *data, int bytes, int *bytes_written)
{
  size_t written = 0;
  error_t err;

  int opened, hmode, hnowait;

  (void) recnum;
  *bytes_written = 0;
  pthread_mutex_lock (&h->lock);
  opened = h->opened;
  hmode = h->mode;
  hnowait = h->nowait;
  pthread_mutex_unlock (&h->lock);
  if (!opened)
    return D_INVALID_OPERATION;
  if (!(hmode & D_WRITE))
    return D_READ_ONLY;
  if (mode & ~D_NOWAIT)
    {
      fprintf (stderr, "virtio-serial: write: unsupported mode 0x%x\n",
               mode);
      return D_INVALID_OPERATION;
    }
  if (bytes < 0)
    return D_INVALID_SIZE;
  if (bytes == 0)
    return 0;

  /* Same poll rule as read: handle NOWAIT (open) or per-call
     NOWAIT polls (pool-full -> D_WOULD_BLOCK); request handlers
     strip NOWAIT so term writes block to completion. */
  err = vser_dev_port_write (h->dev, h->port_id, data, bytes,
                             (hnowait || (mode & D_NOWAIT)) ? 0 : -1,
                             &written);
  *bytes_written = (int) written;
  if (err == EAGAIN)
    return written ? D_IO_ERROR : D_WOULD_BLOCK;
  if (err == ETIMEDOUT)
    return D_IO_ERROR;
  if (err)
    return D_IO_ERROR;
  if (written < (size_t) bytes)
    return D_IO_ERROR;
  return 0;
}

static int
vser_hurd_carrier (struct vser_hurd *h)
{
  struct vser_port_info info;

  if (vser_dev_port_info (h->dev, h->port_id, &info))
    return 0;
  return info.host_connected && !info.removed;
}

error_t
vser_hurd_get_status (struct vser_hurd *h, dev_flavor_t flavor,
                      int *status, mach_msg_type_number_t *count)
{
  if (*count < 1)
    {
      *count = 0;
      return D_INVALID_OPERATION;
    }

  switch (flavor)
    {
    case TTY_MODEM:
      /* Carrier tracks the host peer: a closed chardev means no
         carrier, the term devio carrier-off condition.  DTR/RTS
         bits are echoed back set when carrier is on because term
         asserts them at open (devio_assert_dtr); there is no real
         modem line to report. */
      status[0] = vser_hurd_carrier (h)
                    ? (TM_LE | TM_DTR | TM_RTS | TM_CAR | TM_DSR | TM_CTS)
                    : 0;
      *count = TTY_MODEM_COUNT;
      return 0;
    case TTY_STATUS:
      {
        struct tty_status *tt = (struct tty_status *) status;

        if (*count < TTY_STATUS_COUNT)
          {
            *count = 0;
            return D_INVALID_OPERATION;
          }
        memset (tt, 0, sizeof *tt);
        tt->tt_ispeed = tt->tt_ospeed = B9600;
        tt->tt_breakc = 0;
        tt->tt_flags = TF_ANYP | TF_LITOUT | TF_NOHANG | TF_HUPCLS;
        *count = TTY_STATUS_COUNT;
        return 0;
      }
    case DEV_GET_SIZE:
    case DEV_GET_RECORDS:
      /* Mandatory Mach device flavors: a stream has no size, which
         the ABI spells as {0, 1} (size unknown, record size 1 =
         sequential).  Answering correctly here matters beyond term:
         libstore probes these on open, and refusing read as a
         broken device to some consumers. */
      if (*count < 2)
        {
          *count = 0;
          return D_INVALID_OPERATION;
        }
      status[DEV_GET_SIZE_DEVICE_SIZE] = 0;
      status[DEV_GET_SIZE_RECORD_SIZE] = 1;
      *count = DEV_GET_SIZE_COUNT;
      return 0;
    default:
      fprintf (stderr, "virtio-serial: get_status: unknown flavor %u\n",
               flavor);
      *count = 0;
      return D_INVALID_OPERATION;
    }
}

error_t
vser_hurd_set_status (struct vser_hurd *h, dev_flavor_t flavor,
                      const int *status, mach_msg_type_number_t count)
{
  int opened;

  (void) status;
  (void) count;
  pthread_mutex_lock (&h->lock);
  opened = h->opened;
  pthread_mutex_unlock (&h->lock);
  if (!opened)
    return D_INVALID_OPERATION;

  switch (flavor)
    {
    case TTY_MODEM:
      /* No modem lines exist to drive; accept so term's DTR assert
         at open does not fail (devio_assert_desert paths ignore the
         return, but a refused set_status would log noise). */
      return 0;
    case TTY_STATUS:
      /* term pushes its termios-shaped state here (devio_set_bits);
         speeds/flags are term's own model, the stream has no line
         discipline to apply them to.  Accept and ignore. */
      return 0;
    case TTY_FLUSH:
      /* status[0] is D_READ/D_WRITE direction bits (devio passes
         D_WRITE); the read side is the only queue with state to
         drop in the harness model.  Dropping read data matches the
         abandon-output intent closely enough (queued output has
         already been posted to the device and cannot be recalled). */
      vser_dev_port_flush_rx (h->dev, h->port_id);
      return 0;
    case TTY_START:
    case TTY_STOP:
    case TTY_SET_BREAK:
    case TTY_CLEAR_BREAK:
      /* No output gating or break line exists on a virtio stream;
         accept so term does not hang (devio_suspend_output). */
      return 0;
    default:
      fprintf (stderr, "virtio-serial: set_status: unknown flavor %u\n",
               flavor);
      return D_INVALID_OPERATION;
    }
}

/* Inband paths (IO_INBAND_MAX 128 bytes): term devio's wire format
   (device_read/write_request_inband + replies).  Both directions
   ride the same engine FIFO/out pool as the out-of-line forms; the
   only difference is the 128-byte inline cap, enforced here so
   callers get D_INVALID_SIZE rather than silent truncation. */
error_t
vser_hurd_read_inband (struct vser_hurd *h, int mode, recnum_t recnum,
                       int bytes_wanted, io_buf_ptr_inband_t data,
                       int *bytes_read)
{
  *bytes_read = 0;
  if (bytes_wanted < 0)
    return D_INVALID_SIZE;
  /* term devio re-arms one outstanding inband read and processes
     the reply character by character; input_character() returns
     flush=1 on a line discipline break (VINTR/VQUIT/VSUSP/queue
     full), and devio STOPS consuming the rest of that reply buffer
     (the `if (flush) break;` in device_read_reply_inband) -- bytes
     past the break are discarded.  A multi-byte reply containing
     a break loses its tail.  Kernel serial drivers avoid this by
     replying one character at a time (chario single-step reads).
     Mirror that here: never return more than one byte per inband
     read, so a flush break can only discard the byte that caused
     it.  Throughput cost is term's problem (it re-arms per byte by
     design); the out-of-line paths keep full-size reads. */
  if (bytes_wanted > 1)
    bytes_wanted = 1;
  return vser_hurd_read (h, mode, recnum, data, bytes_wanted, bytes_read);
}

error_t
vser_hurd_write_inband (struct vser_hurd *h, int mode, recnum_t recnum,
                        const io_buf_ptr_inband_t data, int bytes,
                        int *bytes_written)
{
  if (bytes < 0 || bytes > IO_INBAND_MAX)
    {
      *bytes_written = 0;
      return D_INVALID_SIZE;
    }
  return vser_hurd_write (h, mode, recnum, data, bytes, bytes_written);
}

error_t
vser_hurd_map (struct vser_hurd *h, vm_prot_t prot, vm_offset_t offset,
               vm_size_t size, memory_object_t *pager, int unmap)
{
  (void) h;
  (void) prot;
  (void) offset;
  (void) size;
  (void) pager;
  (void) unmap;
  return D_INVALID_OPERATION;
}
