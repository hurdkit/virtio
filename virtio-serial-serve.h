/* virtio-serial-serve.h: per-open device handles for the MIG device
   server (mirrors virtio-net-serve.h).

   A handle is a libports port (in virtio_serve_bucket, class
   virtio_serve_class) whose struct begins with struct port_info; the
   rest is the Mach semantics layer (virtio-serial-hurd.c) plus the
   name the device_open arrived with, for logging.  One translator
   process owns one PCI function; the open name selects the port
   inside handle_open (plan §6.4 multiplexing). */

#ifndef VIRTIO_SERIAL_SERVE_H
#define VIRTIO_SERIAL_SERVE_H

#include <hurd/ports.h>
#include "virtio-serial.h"
#include "virtio-serial-hurd.h"

/* The device ports live in the shared translator scaffold's bucket
   and class (virtio-serve.c); the MIG stubs resolve device arguments
   against them. */
extern struct port_bucket *virtio_serve_bucket;
extern struct port_class *virtio_serve_class;

struct vser_port_handle
{
  struct port_info pi;
  struct vser_hurd hurd;
  char name[0];                 /* device_open name, NUL-terminated */
};
typedef struct vser_port_handle *vser_port_t;

/* MIG stub helpers (called by the generated code).  NULL means "not
   one of ours": the stub passes it through and the handler answers
   D_NO_SUCH_DEVICE, so a foreign port on this server cannot be
   mistaken for a live device. */
static inline vser_port_t __attribute__ ((unused))
begin_using_device_port (mach_port_t port)
{
  return ports_lookup_port (virtio_serve_bucket, port,
                            virtio_serve_class);
}

static inline vser_port_t __attribute__ ((unused))
begin_using_device_payload (uintptr_t payload)
{
  return ports_lookup_payload (virtio_serve_bucket, payload,
                               virtio_serve_class);
}

static inline void __attribute__ ((unused))
end_using_device (vser_port_t handle)
{
  if (handle)
    ports_port_deref (handle);
}

/* Reply-port stash for the async request handlers: the generated
   device_request stubs keep the ureplyport in the message header
   and do not pass it to ds_* handlers, so the stub dispatch
   (vser_server_routine wrapper in virtio-serial-serve.c) stashes
   it thread-locally around each handler call.  The reply type
   (polymorphic: the client's own header bits) travels with the
   port, mirroring the kernel's io_reply_port/io_reply_port_type
   pair in ds_routines.c. */
void vser_stash_reply_port (mach_port_t reply_port,
                            mach_msg_type_name_t reply_type);
/* Returns TRUE when a stash was pending (handler consumed it). */
int vser_take_reply_port (mach_port_t *reply_port,
                          mach_msg_type_name_t *reply_type);
/* TRUE while a stash awaits consumption (dispatch ack check). */
int vser_reply_pending (void);
/* TRUE when a device_reply send failed in this dispatch. */
int vser_reply_failed (void);

/* Serve forever (trivfs translator loop); called with DEV
   initialized.  Never returns.  NAME is NULL for serial: the
   device_open name selects a port (see file header), so no
   scaffold-level --name restriction applies. */
void vser_serve (struct vser *dev, const char *name);

#endif /* VIRTIO_SERIAL_SERVE_H */
