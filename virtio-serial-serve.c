/*
 * virtio-serial-serve.c - MIG device handlers and vtable for the
 * virtio-serial driver.
 *
 * The translator scaffold (trivfs node, demuxer, notify plumbing,
 * port lifetime, goaway) lives in the shared virtio-serve.c; this
 * file supplies the serial-specific vtable and ds_device_*
 * handlers whose signatures carry the driver's own port type:
 *
 *   - ds_device_open scaffolding is shared; handle_open here
 *     resolves the device_open name to a port (PORT_NAME, synthetic
 *     virtio-serial<N>, decimal id, or "" for port 0) and builds
 *     the per-open handle through virtio-serial-hurd.c.  One
 *     translator process owns one PCI function (claim is
 *     per-function, so per-port processes cannot bind); the open
 *     name is the port selector, passed with serving_name NULL so
 *     the scaffold's --name restriction is skipped (plan §6.4);
 *   - subsequent ds_device_read/write/get_status/set_status calls
 *     resolve that port back to the handle via the DEVICE_* MIG
 *     mutations in vser-mutate.h, and run stream semantics through
 *     virtio-serial-hurd.c (blocking FIFO reads, out-pool writes,
 *     TTY_MODEM carrier from host-open state).
 *
 * MIG stubs are generated from the cross prefix's
 * include/device/device.defs (subsystem 2800) and mach/notify.defs
 * by the Makefile, with vser-mutate.h wired in through -imacros
 * and -DMACH_PAYLOAD_TO_PORT=ports_payload_get_name, matching the
 * blk/net precedent; the serial outputs carry vser-prefixed names.
 */

#include <mach.h>
#include <mach_error.h>
#include <stdio.h>
#include <stddef.h>
#include <string.h>

#include <device/device.h>
#include <hurd/ports.h>

#include "virtio-serial-serve.h"
#include "virtio-serve.h"

/* The device_open name tail is written at port_size, so it must be
   the flexible array's offset exactly (virtio_serve.c's
   port-creation arithmetic depends on it). */
_Static_assert (offsetof (struct vser_port_handle, name)
                == sizeof (struct vser_port_handle),
                "vser_port_handle name tail must start at the struct size");

/* The MIG-generated server routines (vserDeviceServer.c from
   include/device/device.defs, vserNotifyServer.c from mach/notify.defs)
   dispatch into the ds_device_* handlers below. */
#include "vser-device_S.h"
#include "vser-device-request_S.h"
#include "vser-device-reply_S.h"
#include "vser-notify_S.h"

/* The one device this translator owns (brought up before serving). */
static struct vser *serving_dev;

static const char *
vser_port_name (void *port)
{
  return ((struct vser_port_handle *) port)->name;
}

/* Per-device open: resolve the name to a port, build the handle,
   apply mode policy.  Unknown names refuse here (D_NO_SUCH_DEVICE)
   rather than falling through to a default port: a typo must not
   silently land on port 0's stream. */
static error_t
vser_handle_open (void *port, dev_mode_t mode)
{
  struct vser_port_handle *p = port;
  int port_id;
  error_t err;

  port_id = vser_dev_lookup (serving_dev, p->name);
  if (port_id < 0)
    {
      fprintf (stderr, "virtio-serial-serve: open '%s': no such port\n",
               p->name);
      return D_NO_SUCH_DEVICE;
    }

  err = vser_hurd_init (&p->hurd, serving_dev, (uint32_t) port_id);
  if (err)
    {
      if (vser_verbose)
        fprintf (stderr, "virtio-serial-serve: open '%s': init failed %d\n",
                 p->name, err);
      return D_NO_MEMORY;
    }

  err = vser_hurd_open (&p->hurd, mode);
  if (err)
    {
      if (vser_verbose)
        fprintf (stderr, "virtio-serial-serve: open '%s': failed %d\n",
                 p->name, err);
      return err;
    }
  if (vser_verbose)
    fprintf (stderr, "virtio-serial-serve: open '%s' -> port %d\n",
             p->name, port_id);
  return 0;
}

/* Idempotent: also runs from the class clean hook after an explicit
   device_close.  The last handle close sends PORT_OPEN(0). */
static void
vser_handle_close (void *port)
{
  vser_hurd_close (&((struct vser_port_handle *) port)->hurd);
}

/* The generated stubs' dispatch: device_server_routine then
   notify_server_routine. */
/* Request dispatch: stash the ureplyport thread-locally, invoke
   the generated request stub (which calls the ds_device_*_request
   handler; the handler sends its device_reply and returns 0), then
   clear.  Returns TRUE when handled (including replied): the
   scaffold demuxer then sends nothing more, suppressing the
   generated RetCode reply for simpleroutines -- correct, because
   the caller polls its reply port for device_reply messages, not
   for a mig ack at id+100.  Returns FALSE only when no request
   routine matched (fall through to device/notify/trivfs). */
static int
vser_server_dispatch (mach_msg_header_t *inp, mach_msg_header_t *outp)
{
  mig_routine_t routine;

  (void) inp;
  /* Kernel model: ds_device_* always reply via the device_reply
     user stubs and suppress the mig ack (MIG_NO_REPLY); sync and
     async clients send indistinguishable requests (ids overlap,
     bodies identical, both place dest in msgh_remote_port
     COPY_SEND and reply port in msgh_local_port MAKE_SEND_ONCE).
     Route every request-table id to the request handlers, which
     reply via device_reply; the sync stubs then only serve ids
     with no request variant (close, map, status, filter, intr).
     sync error replies are 48-byte mig headers there; the
     kernel's device_reply success bodies (64B) satisfy sync
     clients, whose error path would MIG_TYPE_ERROR on the
     kernel too for queued completions -- the kernel queues and
     always replies via device_reply (ds_routines.c device_read/
     device_write return MIG_NO_REPLY after ds_*_done). */
  if ((routine = device_request_server_routine (inp)))
    {
      /* Reply port/type extraction must mirror the generated
         server stubs (vserDeviceRequestServer.c defines:
         msgh_reply_port=msgh_remote_port, REPLY bits=REMOTE).
         Libports rewrites msgh_local_port to a protected
         payload (the destination port_info) before demux, so
         the reply name survives only in msgh_remote_port --
         reading local here would stash a payload pointer as a
         port name and the reply would vanish (client hangs).
         The kernel's equivalent is reply_port_type =
         MACH_MSGH_BITS_REPLY(bits) in its defines. */
      int consumed;

      vser_stash_reply_port (inp->msgh_remote_port,
                             MACH_MSGH_BITS_REMOTE (inp->msgh_bits));
      (*routine) (inp, outp);
      /* A handler that ran consumed the stash via take(); a
         type-check failure (BAD_ARGUMENTS) returns before the
         handler, leaving it pending with no device_reply sent.
         Suppress the scaffold mig ack only when consumed
         (mach_msg_server sends iff outp remote != NULL and
         RetCode != MIG_NO_REPLY; a second ack after
         device_reply would corrupt sync clients' receive as a
         stale id+100 message).  Unconsumed: keep the ack. */
      consumed = !vser_reply_pending () && !vser_reply_failed ();
      if (consumed)
        outp->msgh_remote_port = MACH_PORT_NULL;
      else
        vser_stash_reply_port (MACH_PORT_NULL, 0);
      return TRUE;
    }
  if ((routine = device_server_routine (inp)))
    {
      (*routine) (inp, outp);
      return TRUE;
    }
  if ((routine = notify_server_routine (inp)))
    {
      (*routine) (inp, outp);
      return TRUE;
    }
  /* MACH_MSGH_BITS_REMOTE check above is the primary discriminator;
     the fallthrough request call covers clients that send a
     request with a nonstandard reply type (none known). */
  (void) routine;
  return FALSE;
}

static const struct virtio_serve_ops vser_serve_ops =
{
  .prefix = "virtio-serial-serve",
  .translator = "/hurd/virtio-serial",
  .verbose = &vser_verbose,
  .port_size = sizeof (struct vser_port_handle),
  .port_name = vser_port_name,
  .server_routine = NULL,
  .server_dispatch = vser_server_dispatch,
  .handle_open = vser_handle_open,
  .handle_close = vser_handle_close,
  /* Quiesce stops the consumer thread before uninstalling IRQs
     (vser_dev_quiesce), so the goaway path never races the ring
     drains against process exit. */
  .quiesce = (void (*) (void *)) vser_dev_quiesce,
  .dead_name = NULL,
  /* Multithread manager: device_read blocks on the engine FIFO and
     device_write on out-pool slots; on the single-threaded loop
     either would stall every other port's RPCs (plan §5.3).  The
     engine is mutex+condvar serialized (port table under dev_lock,
     stream queues under per-port locks, control posts under
     ctrl_out_lock), and the consumer thread owns queue pops, so
     concurrent RPC threads only contend on those locks. */
  .multithread = 1,
};

/* --- device interface ------------------------------------------------  */

kern_return_t
ds_device_close (struct vser_port_handle *device)
{
  if (vser_verbose)
    fprintf (stderr, "virtio-serial-serve: close %p name %s\n",
             device, device ? device->name : "(null)");
  if (device == NULL)
    return D_NO_SUCH_DEVICE;

  vser_handle_close (device);
  ports_destroy_right (device);
  return 0;
}

kern_return_t
ds_device_get_status (vser_port_t device, dev_flavor_t flavor,
                      dev_status_t status,
                      mach_msg_type_number_t *statuslen)
{
  if (device == NULL)
    return D_NO_SUCH_DEVICE;

  return vser_hurd_get_status (&device->hurd, flavor, status, statuslen);
}

kern_return_t
ds_device_set_status (vser_port_t device, dev_flavor_t flavor,
                      dev_status_t status,
                      mach_msg_type_number_t statuslen)
{
  if (device == NULL)
    return D_NO_SUCH_DEVICE;

  return vser_hurd_set_status (&device->hurd, flavor, status, statuslen);
}

/* Sync read/write (+inband) handlers are refusal stubs only:
   dispatch routes ids 2800-2806 to the request handlers below,
   which cover both client kinds (kernel model).  These exist
   solely to satisfy the generated sync server stubs at link
   time (no MIG_EOPNOTSUPP weak defaults in this build); they
   are unreachable via vser_server_dispatch. */
kern_return_t
ds_device_write (vser_port_t device, mach_port_t reply_port,
                 mach_msg_type_name_t reply_type, dev_mode_t mode,
                 recnum_t recnum, io_buf_ptr_t data,
                 mach_msg_type_number_t datalen, int *bytes_written)
{
  (void) device; (void) reply_port; (void) reply_type; (void) mode;
  (void) recnum; (void) data; (void) datalen; (void) bytes_written;
  return D_INVALID_OPERATION;
}

kern_return_t
ds_device_read (vser_port_t device, mach_port_t reply_port,
                mach_msg_type_name_t reply_type, dev_mode_t mode,
                recnum_t recnum, int bytes_wanted,
                io_buf_ptr_t *data, mach_msg_type_number_t *datalen)
{
  (void) device; (void) reply_port; (void) reply_type; (void) mode;
  (void) recnum; (void) bytes_wanted; (void) data; (void) datalen;
  return D_INVALID_OPERATION;
}

kern_return_t
ds_device_write_inband (vser_port_t device, mach_port_t reply_port,
                        mach_msg_type_name_t reply_type, dev_mode_t mode,
                        recnum_t recnum, const io_buf_ptr_inband_t data,
                        mach_msg_type_number_t datalen, int *bytes_written)
{
  (void) device; (void) reply_port; (void) reply_type; (void) mode;
  (void) recnum; (void) data; (void) datalen; (void) bytes_written;
  return D_INVALID_OPERATION;
}

kern_return_t
ds_device_read_inband (vser_port_t device, mach_port_t reply_port,
                       mach_msg_type_name_t reply_type, dev_mode_t mode,
                       recnum_t recnum, int bytes_wanted,
                       io_buf_ptr_inband_t data,
                       mach_msg_type_number_t *datalen)
{
  (void) device; (void) reply_port; (void) reply_type; (void) mode;
  (void) recnum; (void) bytes_wanted; (void) data;
  if (datalen)
    *datalen = 0;
  return D_INVALID_OPERATION;
}

kern_return_t
ds_device_map (vser_port_t device, vm_prot_t prot, vm_offset_t offset,
               vm_size_t size, memory_object_t *pager, int unmap)
{
  if (device == NULL)
    return D_NO_SUCH_DEVICE;
  return vser_hurd_map (&device->hurd, prot, offset, size, pager, unmap);
}

kern_return_t
ds_device_set_filter (vser_port_t device, mach_port_t receive_port,
                      int priority, filter_array_t filter,
                      mach_msg_type_number_t filterlen)
{
  (void) device;
  (void) receive_port;
  (void) priority;
  (void) filter;
  (void) filterlen;
  return D_INVALID_OPERATION;
}

kern_return_t
ds_device_intr_register (vser_port_t device, int id, int flags,
                         mach_port_t receive_port)
{
  (void) device;
  (void) id;
  (void) flags;
  (void) receive_port;
  return D_INVALID_OPERATION;
}

kern_return_t
ds_device_intr_ack (vser_port_t device, mach_port_t receive_port)
{
  (void) device;
  (void) receive_port;
  return D_INVALID_OPERATION;
}

#if VIRTIO_MSIX_ENABLED_BUILD
/* The device subsystem gained MSI alloc/release RPCs with the kernel
   MSI-X support; this translator has no MSI-X emulation to offer, so
   the stubs refuse like register/ack above.  Without them the MIG
   server stubs (generated from the new device.defs) fail to link.  A
   legacy-only build generates a server without these routines, so it
   needs no stubs. */
kern_return_t
ds_device_intr_alloc_msi (vser_port_t device, int *vector,
                          uint32_t *msi_addr_lo, uint32_t *msi_addr_hi,
                          uint32_t *msi_data)
{
  (void) device;
  (void) vector;
  (void) msi_addr_lo;
  (void) msi_addr_hi;
  (void) msi_data;
  return D_INVALID_OPERATION;
}

kern_return_t
ds_device_intr_release_msi (vser_port_t device, int vector)
{
  (void) device;
  (void) vector;
  return D_INVALID_OPERATION;
}
#endif /* VIRTIO_MSIX_ENABLED_BUILD */

/* --- async request interface (term devio) ---------------------------- */

/* The generated request stubs do not pass the reply port to the
   handler (it is a ureplyport: MIG keeps it in the header).  The
   kernel solves this by queuing the I/O and replying later from
   its completion path; in userspace the equivalent is to recover
   the reply port from the in-flight message.  libports multithread
   dispatch does not expose the current message to handlers, so
   instead each handler here runs the operation to completion on
   its RPC thread and then sends the reply -- but it needs the
   port.  Dispatch stashes port+type thread-locally around the
   generated stub call (vser_server_dispatch above); handlers
   take them with vser_take_reply_port(). */

static __thread mach_port_t vser_pending_reply_port;
static __thread mach_msg_type_name_t vser_pending_reply_type;
/* Set by VSER_REPLY when a device_reply send fails during the
   current dispatch; dispatch then keeps the scaffold mig ack so
   sync clients get an error instead of hanging forever. */
static __thread int vser_reply_send_failed;

void
vser_stash_reply_port (mach_port_t reply_port,
                       mach_msg_type_name_t reply_type)
{
  vser_pending_reply_port = reply_port;
  vser_pending_reply_type = reply_type;
  vser_reply_send_failed = 0;
}

int
vser_reply_failed (void)
{
  return vser_reply_send_failed;
}

int
vser_take_reply_port (mach_port_t *reply_port,
                      mach_msg_type_name_t *reply_type)
{
  int pending = vser_pending_reply_port != MACH_PORT_NULL;

  *reply_port = vser_pending_reply_port;
  *reply_type = vser_pending_reply_type;
  vser_pending_reply_port = MACH_PORT_NULL;
  vser_pending_reply_type = 0;
  return pending;
}

int
vser_reply_pending (void)
{
  return vser_pending_reply_port != MACH_PORT_NULL;
}


/* Reply-send failures must not vanish silently: a dead reply
   port means the client hung without any server-side trace.
   Wrap each device_reply stub so failures log (verbose only
   would hide them exactly when debugging a hang). */
static void
vser_reply_log_failed (const char *what, kern_return_t kr)
{
  fprintf (stderr, "virtio-serial-serve: %s reply send failed: %s\n",
           what, mach_error_string (kr));
}

#define VSER_REPLY(what, call) \
  do { kern_return_t _kr = (call); \
       if (_kr != KERN_SUCCESS) { vser_reply_send_failed = 1; \
         vser_reply_log_failed (what, _kr); } } while (0)

/* Async requests queue like the kernel: strip D_NOWAIT so the
   handler blocks on its RPC thread until data/completion (the
   reply is the completion).  term passes D_NOWAIT expecting
   exactly this (its comment: "does not prevent blocks"). */
static dev_mode_t
vser_request_mode (dev_mode_t mode)
{
  return mode & ~D_NOWAIT;
}

kern_return_t
ds_device_read_request (vser_port_t device, dev_mode_t mode,
                        recnum_t recnum, int bytes_wanted)
{
  mach_port_t reply;
  mach_msg_type_name_t reply_type;
  vm_address_t buf = 0;
  int nread = 0;
  error_t err;

  vser_take_reply_port (&reply, &reply_type);
  if (device == NULL || reply == MACH_PORT_NULL)
    {
      if (reply != MACH_PORT_NULL)
        VSER_REPLY ("read", device_read_reply (reply, reply_type, D_NO_SUCH_DEVICE,
                           (io_buf_ptr_t) 0, 0));
      return D_NO_SUCH_DEVICE;
    }
  if (bytes_wanted <= 0)
    {
      VSER_REPLY ("read", device_read_reply (reply, reply_type, D_INVALID_SIZE, (io_buf_ptr_t) 0, 0));
      return 0;
    }
  err = vm_allocate (mach_task_self (), &buf, bytes_wanted, TRUE);
  if (err)
    {
      VSER_REPLY ("read", device_read_reply (reply, reply_type, D_NO_MEMORY, (io_buf_ptr_t) 0, 0));
      return 0;
    }
  err = vser_hurd_read (&device->hurd, vser_request_mode (mode), recnum,
                        (void *) buf, bytes_wanted, &nread);
  if (err)
    {
      vm_deallocate (mach_task_self (), buf, bytes_wanted);
      VSER_REPLY ("read", device_read_reply (reply, reply_type, err, (io_buf_ptr_t) 0, 0));
      return 0;
    }
  /* device_reply.defs dbsectdata deallocs after send. */
  VSER_REPLY ("read", device_read_reply (reply, reply_type, 0, (io_buf_ptr_t) buf, nread));
  return 0;
}

kern_return_t
ds_device_read_request_inband (vser_port_t device, dev_mode_t mode,
                               recnum_t recnum, int bytes_wanted)
{
  mach_port_t reply;
  mach_msg_type_name_t reply_type;
  io_buf_ptr_inband_t data = { 0 };
  int nread = 0;
  error_t err;

  vser_take_reply_port (&reply, &reply_type);
  if (device == NULL || reply == MACH_PORT_NULL)
    {
      if (reply != MACH_PORT_NULL)
        VSER_REPLY ("read_inband", device_read_reply_inband (reply, reply_type, D_NO_SUCH_DEVICE,
                                  data, 0));
      return D_NO_SUCH_DEVICE;
    }
  /* term asks for vm_page_size; the inband wire caps at
     IO_INBAND_MAX, so clamp rather than refuse: a short inband
     reply is exactly what the kernel sends for a long read
     (its inband buffer truncates the same way). */
  if (bytes_wanted > IO_INBAND_MAX)
    bytes_wanted = IO_INBAND_MAX;
  err = vser_hurd_read_inband (&device->hurd, vser_request_mode (mode),
                               recnum, bytes_wanted, data, &nread);
  if (vser_verbose)
    fprintf (stderr, "virtio-serial-serve: read_request_inband port %u "
             "want %d -> err %d nread %d\n",
             device->hurd.port_id, bytes_wanted, err, nread);
  VSER_REPLY ("read_inband", device_read_reply_inband (reply, reply_type, err, data, nread));
  return 0;
}

kern_return_t
ds_device_write_request (vser_port_t device, dev_mode_t mode,
                         recnum_t recnum, io_buf_ptr_t data,
                         mach_msg_type_number_t dataCnt)
{
  mach_port_t reply;
  mach_msg_type_name_t reply_type;
  int written = 0;
  error_t err;

  vser_take_reply_port (&reply, &reply_type);
  if (device == NULL || reply == MACH_PORT_NULL)
    {
      if (reply != MACH_PORT_NULL)
        VSER_REPLY ("write", device_write_reply (reply, reply_type, D_NO_SUCH_DEVICE, 0));
      return D_NO_SUCH_DEVICE;
    }
  if (data == NULL && dataCnt > 0)
    {
      VSER_REPLY ("write", device_write_reply (reply, reply_type, D_INVALID_SIZE, 0));
      return 0;
    }
  err = vser_hurd_write (&device->hurd, vser_request_mode (mode), recnum,
                         data, dataCnt, &written);
  VSER_REPLY ("write", device_write_reply (reply, reply_type, err, written));
  /* Out-of-line request data is ours to free (device_request
     defs: data deallocs on the server); after the reply send the
     stub's message teardown also owns a copy -- freeing here
     after success matches the synchronous write precedent. */
  if (!err && dataCnt > 0)
    vm_deallocate (mach_task_self (), (vm_address_t) data, dataCnt);
  return 0;
}

kern_return_t
ds_device_write_request_inband (vser_port_t device, dev_mode_t mode,
                                recnum_t recnum,
                                const io_buf_ptr_inband_t data,
                                mach_msg_type_number_t dataCnt)
{
  mach_port_t reply;
  mach_msg_type_name_t reply_type;
  int written = 0;
  error_t err;

  vser_take_reply_port (&reply, &reply_type);
  if (device == NULL || reply == MACH_PORT_NULL)
    {
      if (reply != MACH_PORT_NULL)
        VSER_REPLY ("write_inband", device_write_reply_inband (reply, reply_type, D_NO_SUCH_DEVICE, 0));
      return D_NO_SUCH_DEVICE;
    }
  if (vser_verbose)
    fprintf (stderr, "virtio-serial-serve: write_request_inband enter "
             "port %u bytes %u mode 0x%x\n",
             device->hurd.port_id, dataCnt, mode);
  err = vser_hurd_write_inband (&device->hurd, vser_request_mode (mode),
                                recnum, data, dataCnt, &written);
  if (vser_verbose)
    fprintf (stderr, "virtio-serial-serve: write_request_inband port %u "
             "bytes %u -> err %d written %d\n",
             device->hurd.port_id, dataCnt, err, written);
  VSER_REPLY ("write_inband", device_write_reply_inband (reply, reply_type, err, written));
  return 0;
}

kern_return_t
ds_device_open_request (mach_port_t master_port, dev_mode_t mode,
                        const_dev_name_t name)
{
  /* term opens with device_open_request and waits for
     device_open_reply on the same reply port.  There is no
     separate "master port" concept in this translator (the
     rendezvous node IS the master), so open directly on the
     name and reply.  device_open_reply's device_port is
     mach_port_make_send_t: the stub sends it as MAKE_SEND,
     meaning the name must denote a RECEIVE right and the
     kernel fabricates a send right from it on receipt
     (ipc_port_make_send on device->port,
     mach_convert_device_to_port in ds_routines.c).  The
     userspace equivalent is to name the handle's receive
     right: ports_get_right returns that name (and arms
     no-senders), the receiver's MAKE_SEND conversion creates
     its send right, and we keep our receive name until the
     no-senders teardown (see below). */
  mach_port_t reply;
  mach_msg_type_name_t reply_type;
  mach_port_t device = MACH_PORT_NULL;
  error_t err;
  void *p = NULL;

  (void) master_port;
  vser_take_reply_port (&reply, &reply_type);
  if (reply == MACH_PORT_NULL)
    return D_INVALID_OPERATION;

  p = virtio_serve_open_port (name, mode, &err);
  if (!p)
    {
      VSER_REPLY ("open", device_open_reply (reply, reply_type, err, MACH_PORT_NULL));
      return 0;
    }

  device = ports_get_right (p);
  if (device == MACH_PORT_NULL)
    {
      ports_port_deref (p);
      VSER_REPLY ("open", device_open_reply (reply, reply_type, D_NO_MEMORY, MACH_PORT_NULL));
      return 0;
    }
  if (vser_verbose)
    fprintf (stderr, "virtio-serial-serve: open_request '%s' -> "
             "recv %d err 0\n", name, (int) device);
  VSER_REPLY ("open", device_open_reply (reply, reply_type, 0, device));
  /* Lifetime mirrors the sync MOVE_SEND path: do NOT deallocate
     the receive name (it is the port's sole receive right;
     dropping it destroys the object under the client's new
     send right).  ports_get_right armed no-senders with the
     mscount including the peer's fabricated send right, so
     teardown fires when the client drops it; the clean hook
     then destroys the right.  Drop only the create reference,
     exactly as ds_device_open does after ports_get_send_right. */
  ports_port_deref (p);
  return 0;
}

kern_return_t
ds_device_open_new_request (mach_port_t master_port, dev_mode_t mode,
                            const_dev_name_t name)
{
  return ds_device_open_request (master_port, mode, name);
}

/* Serve forever.  Called with the device already brought up; never
   returns. */
void
vser_serve (struct vser *dev, const char *name)
{
  serving_dev = dev;
  /* NAME=NULL: the device_open name selects the port inside
     handle_open (serving_name NULL skips the scaffold restriction). */
  virtio_serve_run (&vser_serve_ops, dev, name);
}
