/* virtio-serial Hurd semantics layer types: one handle per
   device_open, bound to a port id for the stream.  Split from
   virtio-serial.h so the engine header stays free of Mach device
   types (mirrors blk/net hurd structs living in the device headers
   with device_types included there; serial keeps its engine header
   lean because both the harness and the PIC-less serve link it). */

#ifndef VIRTIO_SERIAL_HURD_H
#define VIRTIO_SERIAL_HURD_H

#include <mach.h>
#include <pthread.h>
#include <device/device_types.h>

#include "virtio-serial.h"

struct vser_hurd
{
  /* Guards opened/mode/nowait snapshots: multithread RPCs may run
     read/write concurrently with device_close on another thread,
     which zeroes these fields.  dev/port_id are set once at init
     before any RPC and never change. */
  pthread_mutex_t lock;
  struct vser *dev;
  uint32_t port_id;
  int opened;
  int mode;         /* D_READ/D_WRITE as opened */
  int nowait;       /* D_NOWAIT was set at open */
};

/* virtio-serial-hurd.c */
error_t vser_hurd_init (struct vser_hurd *, struct vser *,
                        uint32_t port_id);
error_t vser_hurd_open (struct vser_hurd *, int mode);
error_t vser_hurd_close (struct vser_hurd *);
error_t vser_hurd_read (struct vser_hurd *, int mode, recnum_t recnum,
                        void *data, int bytes_wanted, int *bytes_read);
error_t vser_hurd_write (struct vser_hurd *, int mode, recnum_t recnum,
                         const void *data, int bytes, int *bytes_written);
error_t vser_hurd_get_status (struct vser_hurd *, dev_flavor_t flavor,
                              int *status, mach_msg_type_number_t *count);
error_t vser_hurd_set_status (struct vser_hurd *, dev_flavor_t flavor,
                              const int *status,
                              mach_msg_type_number_t count);
error_t vser_hurd_read_inband (struct vser_hurd *, int mode,
                               recnum_t recnum, int bytes_wanted,
                               io_buf_ptr_inband_t data,
                               int *bytes_read);
error_t vser_hurd_write_inband (struct vser_hurd *, int mode,
                                recnum_t recnum,
                                const io_buf_ptr_inband_t data, int bytes,
                                int *bytes_written);
error_t vser_hurd_map (struct vser_hurd *, vm_prot_t prot,
                       vm_offset_t offset, vm_size_t size,
                       memory_object_t *pager, int unmap);

#endif /* VIRTIO_SERIAL_HURD_H */
