/* MIG type-translation macros for the virtio-serial device server.
   Mirrors vnet-mutate.h: device_t arguments are translated through
   the per-open handle lookups in virtio-serial-serve.h. */

#ifndef VIRTIO_SERIAL_MIG_MUTATE_H
#define VIRTIO_SERIAL_MIG_MUTATE_H

#define DEVICE_INTRAN \
  vser_port_t begin_using_device_port (mach_port_t)
/* The payload form is a bare function name: mig generates the call
   with the payload argument itself (same shape as libmachdev). */
#define DEVICE_INTRAN_PAYLOAD \
  vser_port_t begin_using_device_payload
#define DEVICE_DESTRUCTOR \
  end_using_device (vser_port_t)
#define DEVICE_IMPORTS \
  import "virtio-serial-serve.h";

#define NOTIFY_INTRAN \
  port_info_t begin_using_port_info_port (mach_port_t)
#define NOTIFY_INTRAN_PAYLOAD \
  port_info_t begin_using_port_info_payload
#define NOTIFY_DESTRUCTOR \
  end_using_port_info (port_info_t)
#define NOTIFY_IMPORTS \
  import "libports/mig-decls.h";

#endif /* VIRTIO_SERIAL_MIG_MUTATE_H */
