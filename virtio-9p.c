/* virtio-9p device translator: main, argp, trivfs glue.

   Installs as /dev/virtio-9p0 via `settrans -c /dev/virtio-9p0
   /hurd/virtio-9p --mount-tag=hostshare` and serves the raw 9P message
   stream over the virtio-9p PCI device, for the unmodified 9pfs translator
   on top.  Exit paths are clean: a guest booted without the -device flag
   must not leave a hung translator behind.  */

#include <argp.h>
#include <errno.h>
#include <error.h>
#include <fcntl.h>
#include <hurd.h>
#include <hurd/ports.h>
#include <hurd/trivfs.h>
#include <mach.h>
#include <mach/gnumach.h>
#include <mach/port.h>
#include <mach/vm_param.h>
#include <pthread.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/select.h>
#include <sys/types.h>
#include <unistd.h>

#include "virtio-9p.h"
#include "virtio-pci-modern.h"

const char *argp_program_version = "virtio-9p 0.1";

static const char *opt_device;
static const char *opt_transport;
static const char *opt_mount_tag = V9P_DEFAULT_MOUNT_TAG;
static int opt_selftest;
static int opt_force;
int v9p_verbose;

static const struct argp_option options[] =
{
  {"device", 'd', "0000:00:05.0", 0,
   "Use the virtio-9p device at this PCI slot instead of the one with "
   "the requested mount tag"},
  {"transport", 'T', "MODE", 0, "auto|legacy|modern"},
  {"mount-tag", 't', "NAME", 0,
   "Serve the virtio-9p device with mount tag NAME (default hostshare)"},
  {"force", 'f', 0, 0,
   "Take the device over even if another driver still owns it"},
  {"selftest", 's', 0, 0,
   "Run the Phase 1 device selftest and exit"},
  {"verbose", 'v', 0, 0,
   "Print notable events, such as a Tversion msize the buffers lowered"},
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
    case 't':
      opt_mount_tag = arg;
      break;
    case 'f':
      opt_force = 1;
      break;
    case 'v':
      v9p_verbose = 1;
      break;
    case 's':
      opt_selftest = 1;
      break;
    default:
      return ARGP_ERR_UNKNOWN;
    }
  return 0;
}

static const struct argp argp =
{
  options, parse_opt,
  "[--device=SLOT] [--mount-tag=NAME] [--selftest]",
  "Virtio-9p device translator: serves the 9P message stream of the QEMU "
  "virtio-9p device on a character device node"
};

/* The node is opened once and the fd dup'ed into a reader and a writer
   stream (that is how 9pfs drives it), so a second open is refused.  The
   peropen hooks track the open count.  */
static int open_count;

static error_t
check_open_hook (struct trivfs_control *cntl, struct iouser *user, int flags)
{
  if (open_count > 0)
    return EBUSY;
  return 0;
}

static error_t
peropen_create (struct trivfs_peropen *po)
{
  open_count++;
  return 0;
}

static void
peropen_destroy (struct trivfs_peropen *po)
{
  open_count--;
}

int trivfs_fstype = FSTYPE_DEV;
int trivfs_fsid = 0;

int trivfs_support_read = 1;
int trivfs_support_write = 1;
int trivfs_support_exec = 0;

int trivfs_allow_open = O_READ | O_WRITE;

void
trivfs_modify_stat (struct trivfs_protid *cred, io_statbuf_t *st)
{
  st->st_blksize = vm_page_size * 256;
  st->st_size = 0;
  st->st_blocks = 0;
  st->st_mode &= ~S_IFMT;
  st->st_mode |= S_IFCHR;
}

error_t
trivfs_goaway (struct trivfs_control *fsys, int flags)
{
  v9p_irq_uninstall ();
  exit (0);
}

kern_return_t
trivfs_S_io_map (struct trivfs_protid *cred,
                 mach_port_t reply, mach_msg_type_name_t replytype,
                 memory_object_t *rdobj,
                 mach_msg_type_name_t *rdtype,
                 memory_object_t *wrobj,
                 mach_msg_type_name_t *wrtype)
{
  return EOPNOTSUPP;
}

kern_return_t
trivfs_S_io_read (struct trivfs_protid *cred,
                  mach_port_t reply, mach_msg_type_name_t replytype,
                  data_t *data, mach_msg_type_number_t *dataCnt,
                  loff_t offs, vm_size_t amount)
{
  ssize_t n;
  int mapped = 0;

  if (!cred)
    return EOPNOTSUPP;
  else if (!(cred->po->openmodes & O_READ))
    return EBADF;
  else if (amount == 0)
    {
      *dataCnt = 0;
      *data = NULL;
      return 0;
    }
  else if (*dataCnt < amount)
    {
      /* Replace the stub-supplied buffer with one of the requested size.
         The incoming buffer is MiG reply scratch, not vm_allocate memory:
         deallocating it would unmap the serving thread's own stack, so it
         is simply dropped, exactly as trans/random.c does.  */
      *data = mmap (0, amount, PROT_READ | PROT_WRITE, MAP_ANON, 0, 0);
      if (*data == MAP_FAILED)
        {
          *data = NULL;
          *dataCnt = 0;
          return errno;
        }
      mapped = 1;
    }

  n = v9p_ios_read (*data, amount);
  if (n < 0)
    {
      if (mapped)
        munmap (*data, amount);
      *dataCnt = 0;
      return errno;
    }
  *dataCnt = n;
  return 0;
}

kern_return_t
trivfs_S_io_readable (struct trivfs_protid *cred,
                      mach_port_t reply, mach_msg_type_name_t replytype,
                      vm_size_t *amount)
{
  if (!cred)
    return EOPNOTSUPP;
  else if (!(cred->po->openmodes & O_READ))
    return EBADF;
  *amount = v9p_ios_can_read () ? vm_page_size : 0;
  return 0;
}

kern_return_t
trivfs_S_io_write (struct trivfs_protid *cred,
                   mach_port_t reply, mach_msg_type_name_t replytype,
                   const_data_t data, mach_msg_type_number_t dataCnt,
                   loff_t offs, vm_size_t *amount)
{
  ssize_t n;

  if (!cred)
    return EOPNOTSUPP;
  else if (!(cred->po->openmodes & O_WRITE))
    return EBADF;

  n = v9p_ios_write (data, dataCnt);
  if (n < 0)
    return errno;
  *amount = n;
  return 0;
}

kern_return_t
trivfs_S_io_seek (struct trivfs_protid *cred,
                  mach_port_t reply, mach_msg_type_name_t replytype,
                  off_t offset, int whence, off_t *new_offset)
{
  if (!cred)
    return EOPNOTSUPP;
  *new_offset = 0;
  return ESPIPE;
}

kern_return_t
trivfs_S_io_select (struct trivfs_protid *cred,
                    mach_port_t reply, mach_msg_type_name_t replytype,
                    int *type)
{
  int t;

  if (!cred)
    return EOPNOTSUPP;
  t = *type & (SELECT_READ | SELECT_WRITE);
  if ((t & SELECT_READ) && !v9p_ios_can_read ())
    t &= ~SELECT_READ;
  if ((t & SELECT_WRITE) && !v9p_ios_can_write ())
    t &= ~SELECT_WRITE;
  *type = t;
  return 0;
}

kern_return_t
trivfs_S_io_select_timeout (struct trivfs_protid *cred,
                            mach_port_t reply, mach_msg_type_name_t replytype,
                            struct timespec ts, int *type)
{
  return trivfs_S_io_select (cred, reply, replytype, type);
}

kern_return_t
trivfs_S_file_set_size (struct trivfs_protid *cred,
                        mach_port_t reply, mach_msg_type_name_t replytype,
                        loff_t size)
{
  if (!cred)
    return EOPNOTSUPP;
  return size < 0 ? EINVAL : 0;
}

kern_return_t
trivfs_S_io_get_openmodes (struct trivfs_protid *cred,
                           mach_port_t reply, mach_msg_type_name_t replytype,
                           int *bits)
{
  if (!cred)
    return EOPNOTSUPP;
  *bits = cred->po->openmodes;
  return 0;
}

kern_return_t
trivfs_S_io_set_all_openmodes (struct trivfs_protid *cred,
                               mach_port_t reply, mach_msg_type_name_t replytype,
                               int mode)
{
  if (!cred)
    return EOPNOTSUPP;
  return 0;
}

kern_return_t
trivfs_S_io_set_some_openmodes (struct trivfs_protid *cred,
                                mach_port_t reply, mach_msg_type_name_t replytype,
                                int bits)
{
  if (!cred)
    return EOPNOTSUPP;
  return 0;
}

kern_return_t
trivfs_S_io_clear_some_openmodes (struct trivfs_protid *cred,
                                  mach_port_t reply, mach_msg_type_name_t replytype,
                                  int bits)
{
  if (!cred)
    return EOPNOTSUPP;
  return 0;
}

kern_return_t
trivfs_S_io_get_owner (struct trivfs_protid *cred,
                       mach_port_t reply, mach_msg_type_name_t replytype,
                       pid_t *owner)
{
  if (!cred)
    return EOPNOTSUPP;
  *owner = 0;
  return 0;
}

kern_return_t
trivfs_S_io_mod_owner (struct trivfs_protid *cred,
                       mach_port_t reply, mach_msg_type_name_t replytype,
                       pid_t owner)
{
  if (!cred)
    return EOPNOTSUPP;
  return EINVAL;
}

/* 9P transport policy over the generic legacy core: the virtio-9p device ID
   and the required mount-tag feature.  The request buffers belong to the
   slots in virtio-9p-req.c.  */

struct virtio_pci_dev v9p_pci =
{
  .name = "virtio-9p",
  .device_id = V9P_DEVICE_VIRTIO_9P,
  .virtio_id = 9,
};
struct virtio_queue v9p_q;
int v9p_event_idx;
struct virtio_irq v9p_irq;
char v9p_tag[V9P_MAX_TAG_LEN + 1];
uint16_t v9p_tag_len;
uint64_t v9p_vring_phys;

/* The mount tag of the device behind V, read from its config space (a
   16-bit length followed by that many bytes).  The tag is static device
   state: QEMU fills the 9p config region when the device is created and
   never changes it, so it can be read before the device is initialized.
   That is what lets the translator pick the device carrying the
   requested share without resetting the other virtio-9p devices of the
   guest.  */
static error_t
v9p_read_tag (struct virtio_pci_dev *v, char *tag, size_t cap,
              uint16_t *len_out)
{
  uint16_t len;
  unsigned int i;

  /* The tag is read before MSI-X can be enabled by a driver, but go
     through the offset helper anyway: the config base is a transport
     property, and a future caller that reads after install must not
     silently read the vector registers.  */
  len = virtio_pci_inw (v, virtio_pci_config_off (v));
  if (len == 0 || len > V9P_MAX_TAG_LEN || cap < (size_t) len + 1)
    return EIO;
  for (i = 0; i < len; i++)
    tag[i] = virtio_pci_inb (v, virtio_pci_config_off (v) + 2 + i);
  tag[len] = '\0';
  if (len_out)
    *len_out = len;
  return 0;
}

/* Whether this process owns the device it claimed.  The device status
   register is the ownership marker: it is zero until a driver resets
   the device and sets ACKNOWLEDGE, and it stays set while that driver
   lives.  A driver that dies without giving the device back (SIGKILL,
   a crash) leaves it set, which is why the release path below exists
   and why --force can take such a device over.  */
static volatile sig_atomic_t v9p_claimed;

/* Give the device back: the status register goes back to zero, so the
   next driver may claim it.  */
static void
v9p_release_device (void)
{
  if (!v9p_claimed)
    return;
  virtio_pci_quiesce (&v9p_pci);
  v9p_claimed = 0;
}

/* A translator that is killed must not leave the device claimed: the
   next translator would find it in use and refuse to start.  The
   handler does the one thing that gives the device back -- a store to
   the status register -- and leaves.  */
static void
v9p_signal_handler (int sig)
{
  /* Quiesce before _exit drops the kernel MSI vector (the exit-time
     port reap releases it): the device must be silenced first or it can
     deliver to the freed vector.  v9p_release_device checks v9p_claimed
     and clears it, so reuse it instead of duplicating the quiesce. */
  v9p_release_device ();
  _exit (128 + sig);
}

static void
v9p_install_signal_handlers (void)
{
  signal (SIGTERM, v9p_signal_handler);
  signal (SIGINT, v9p_signal_handler);
  signal (SIGHUP, v9p_signal_handler);
  signal (SIGQUIT, v9p_signal_handler);
}

/* The PCI address of a device, for the messages below.  */
static void
v9p_slot_name (struct virtio_pci_dev *v, char *name, size_t cap)
{
  snprintf (name, cap, "%04x:%02x:%02x.%x",
            v->dev->domain, v->dev->bus, v->dev->dev, v->dev->func);
}

/* The probe callback: select the device whose mount tag is the one the
   caller asked for.  A guest can hold several virtio-9p devices, one
   per shared directory, and the tag is the only thing that tells them
   apart: claiming the first one instead would leave the other devices
   unused and put two drivers on one device.  */
static int
v9p_match_tag (struct virtio_pci_dev *v, void *arg)
{
  char tag[V9P_MAX_TAG_LEN + 1];
  char slot[64];

  (void) arg;

  /* Same observer hazard as the claim check: a previous driver may
     have died with MSI-X enabled on this candidate, shifting the
     config base.  Sync before reading or the tag read lands on the
     vector registers and this device is silently skipped. */
  virtio_pci_msix_sync_observer (v);
  if (v9p_read_tag (v, tag, sizeof tag, NULL) != 0)
    return 0;

  v9p_slot_name (v, slot, sizeof slot);
  fprintf (stderr, "virtio-9p: %s carries mount tag \"%s\"\n", slot, tag);
  return strcmp (tag, opt_mount_tag) == 0;
}

/* Check that the device can be claimed: it must carry the requested
   mount tag, and no other driver may own it.  The status register is
   zero until a driver sets ACKNOWLEDGE, so a non-zero status means
   somebody is already driving the device (or died while driving it).
   Two drivers on one device reset each other's ring and steal each
   other's completions, which is what made a second translator crash
   the first one.  */
static error_t
v9p_check_claimable (void)
{
  char tag[V9P_MAX_TAG_LEN + 1];
  char slot[64];
  uint8_t status;

  v9p_slot_name (&v9p_pci, slot, sizeof slot);

  /* A previous driver may have died with MSI-X enabled (QEMU keeps the
     PCI enable across the status reset); sync the config base before
     reading the tag or the read lands on the vector registers. */
  virtio_pci_msix_sync_observer (&v9p_pci);
  if (v9p_read_tag (&v9p_pci, tag, sizeof tag, NULL) != 0)
    {
      fprintf (stderr, "virtio-9p: cannot read the mount tag of %s\n", slot);
      return EIO;
    }
  if (strcmp (tag, opt_mount_tag) != 0)
    {
      fprintf (stderr, "virtio-9p: %s carries mount tag \"%s\", not the "
               "requested \"%s\"\n", slot, tag, opt_mount_tag);
      return ENODEV;
    }

  status = virtio_pci_read_status (&v9p_pci);
  if (status != 0)
    {
      if (!opt_force)
        {
          fprintf (stderr, "virtio-9p: %s is already in use (device status "
                   "0x%x); only one driver may own a virtio device\n"
                   "  (a driver that died leaves the device in this state; "
                   "take it over with --force)\n", slot, status);
          return EBUSY;
        }
      fprintf (stderr, "virtio-9p: taking %s over from the driver that "
               "owns it (device status 0x%x)\n", slot, status);
    }
  return 0;
}

error_t
v9p_pci_probe (const char *override)
{
  error_t err;

  if (override)
    {
      /* An explicit PCI slot: the device there must still carry the
         requested mount tag, or the translator would serve another
         share under the client's name.  */
      v9p_pci.transport_mode = virtio_transport_mode_resolve (opt_transport);
      err = virtio_pci_probe_transport (&v9p_pci, override,
                                         v9p_pci.transport_mode);
      if (err)
        return err;
      return v9p_check_claimable ();
    }

  /* No slot given: the mount tag picks the device.  */
  err = virtio_pci_probe_match (&v9p_pci, NULL, v9p_match_tag, NULL);
  if (err)
    {
      fprintf (stderr, "virtio-9p: no device with mount tag \"%s\"\n",
               opt_mount_tag);
      return err;
    }
  return v9p_check_claimable ();
}

/* Reset, ACKNOWLEDGE, DRIVER, require and acknowledge the mount-tag
   feature, read the config region.  Queue programming and DRIVER_OK happen
   after this returns, in that order.  */
error_t
v9p_pci_init (void)
{
  uint32_t features;

  virtio_pci_reset (&v9p_pci);
  /* The device is ours from here: every path out of the bring-up and
     every signal gives it back, so the next driver may claim it.  */
  v9p_claimed = 1;
  virtio_pci_set_driver (&v9p_pci);

  features = virtio_pci_read_host_features (&v9p_pci);
  if (!(features & (1u << V9P_F_MOUNT_TAG)))
    {
      fprintf (stderr, "virtio-9p: device does not offer VIRTIO_9P_MOUNT_TAG\n");
      v9p_release_device ();
      return ENODEV;
    }
  /* Writing guest_features = 0 would leave the mount tag undefined.
   * EVENT_IDX is accepted so the completion interrupt can be moderated:
   * a thread draining the used ring suppresses it over its drain and
   * arms the used event only when it must sleep.  */
  v9p_event_idx = (features & (1u << VIRTIO_RING_F_EVENT_IDX)) != 0;
  virtio_pci_set_guest_features (&v9p_pci, (1u << V9P_F_MOUNT_TAG)
                                 | (v9p_event_idx
                                    ? (1u << VIRTIO_RING_F_EVENT_IDX) : 0));

  {
    char tag[V9P_MAX_TAG_LEN + 1];
    error_t err;

    err = v9p_read_tag (&v9p_pci, tag, sizeof tag, &v9p_tag_len);
    if (err)
      {
        fprintf (stderr, "virtio-9p: implausible mount tag\n");
        v9p_release_device ();
        return err;
      }
    /* The claim check read the same tag before the reset; a device that
       changed its mind in between is not the one that was checked.  */
    if (strcmp (tag, opt_mount_tag) != 0)
      {
        fprintf (stderr, "virtio-9p: mount tag changed to \"%s\", not the "
                 "requested \"%s\"\n", tag, opt_mount_tag);
        v9p_release_device ();
        return ENODEV;
      }
    memcpy (v9p_tag, tag, v9p_tag_len + 1);
  }

  fprintf (stderr, "virtio-9p: mount tag \"%s\"\n", v9p_tag);
  /* Ack any interrupt the handshake itself raised.  */
  virtio_pci_read_isr (&v9p_pci);
  return 0;
}

error_t
v9p_queue_setup (void)
{
  error_t err;

  err = virtio_queue_setup (&v9p_pci, &v9p_q, 0);
  if (err)
    return err;
  virtio_queue_set_event_idx (&v9p_q, v9p_event_idx);

  v9p_vring_phys = v9p_q.region_phys;
  return 0;
}

error_t
v9p_irq_install (void)
{
  struct virtio_queue *queues[] = { &v9p_q };

  return virtio_irq_install (&v9p_irq, &v9p_pci, queues, 1);
}

void
v9p_irq_uninstall (void)
{
  virtio_irq_uninstall (&v9p_irq);
}

static error_t
v9p_start_device (void)
{
  error_t err;

  err = v9p_pci_probe (opt_device);
  if (err)
    return err;
  /* The handlers go up before the device is claimed: the ownership flag
     tells them whether there is a device to give back.  */
  v9p_install_signal_handlers ();
  err = v9p_pci_init ();
  if (err)
    return err;

  err = v9p_queue_setup ();
  if (err)
    goto fail;
  err = virtio_pci_driver_ok (&v9p_pci);
  if (err)
    goto fail;
  err = v9p_irq_install ();
  if (err)
    goto fail;
  err = v9p_ios_init ();
  if (err)
    {
      v9p_irq_uninstall ();
      return err;
    }
  err = v9p_collect_start ();
  if (err)
    {
      v9p_irq_uninstall ();
      return err;
    }
  return 0;

fail:
  v9p_release_device ();
  return err;
}

int
main (int argc, char **argv)
{
  error_t err;
  mach_port_t bootstrap;
  struct trivfs_control *fsys;

  argp_parse (&argp, argc, argv, 0, 0, 0);
  virtio_pci_set_transport_flag (opt_transport);

  if (opt_selftest)
    {
      err = v9p_start_device ();
      if (err)
        error (1, err, "device bring-up failed");
      err = v9p_selftest (opt_mount_tag);
      if (err)
        error (1, err, "selftest failed");
      printf ("selftest ok\n");
      v9p_irq_uninstall ();
      return 0;
    }

  err = v9p_start_device ();
  if (err)
    /* Die before trivfs_startup replies, so that settrans and the open of
       the node fail visibly instead of leaving a dead translator behind.  */
    error (4, err, "virtio-9p device not usable");

  task_get_bootstrap_port (mach_task_self (), &bootstrap);
  if (bootstrap == MACH_PORT_NULL)
    error (1, 0, "Must be started as a translator");

  err = trivfs_startup (bootstrap, 0, 0, 0, 0, 0, &fsys);
  mach_port_deallocate (mach_task_self (), bootstrap);
  if (err)
    error (3, err, "Contacting parent");

  trivfs_check_open_hook = check_open_hook;
  trivfs_peropen_create_hook = peropen_create;
  trivfs_peropen_destroy_hook = peropen_destroy;

  ports_manage_port_operations_multithread (fsys->pi.bucket, trivfs_demuxer,
                                            2 * 60 * 1000, 0, 0);
  return 0;
}
