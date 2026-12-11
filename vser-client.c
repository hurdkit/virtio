/* vser-client: direct Mach device RPC test client for virtio-serial.

   Opens a virtio-serial translator node (device_open with the port
   name as the open name; "" selects port 0), drives writes/reads
   over the raw Mach device RPCs, and asserts the stream contract:
   write-only opens work (symmetric stream, unlike blk/net), the
   TTY_MODEM carrier flavor tracks the host peer, unknown flavors
   refuse, and the host transcript matches what the guest wrote.

   Usage (NODE is a translator node published by
   `virtio-serial --serve`):

       vser-client NODE status [NAME]        TTY_MODEM/TTY_STATUS
       vser-client NODE write NAME MSG       write MSG (one chunk)
       vser-client NODE read NAME N [MS]     read up to N bytes, dump
       vser-client NODE echo NAME MSG [MS]   write then read back
       vser-client NODE check NAME           negative-contract checks

   Exit status: 0 all assertions passed, 1 otherwise. */

#include <errno.h>
#include <error.h>
#include <fcntl.h>
#include <hurd.h>
#include <mach.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <device/device.h>
#include <device/tty_status.h>

static int failures;

static void
record (const char *what, int ok, const char *detail)
{
  printf ("%s: %s%s%s\n", ok ? "PASS" : "FAIL", what,
          detail ? ": " : "", detail ? detail : "");
  if (!ok)
    failures++;
}

static const char *
d_strerror (error_t err)
{
  switch (err)
    {
    case 0: return "success";
    case D_IO_ERROR: return "D_IO_ERROR";
    case D_WOULD_BLOCK: return "D_WOULD_BLOCK";
    case D_NO_SUCH_DEVICE: return "D_NO_SUCH_DEVICE";
    case D_ALREADY_OPEN: return "D_ALREADY_OPEN";
    case D_INVALID_OPERATION: return "D_INVALID_OPERATION";
    case D_INVALID_SIZE: return "D_INVALID_SIZE";
    case D_READ_ONLY: return "D_READ_ONLY";
    default: return "unknown D_* code";
    }
}

/* Open NODE as a Mach device through the translator: the node's
   file port is the device_open master port (vblk-client pattern);
   MODE selects D_READ/D_WRITE/D_NOWAIT like libstore would. */
static error_t
open_device_mode (const char *node, const char *name, int mode,
                  device_t *dev)
{
  file_t file;
  error_t err;

  file = file_name_lookup (node, O_READ | ((mode & D_WRITE) ? O_WRITE : 0),
                           0);
  if (file == MACH_PORT_NULL)
    error (1, errno, "cannot look up %s", node);
  err = device_open (file, mode, name ?: "", dev);
  mach_port_deallocate (mach_task_self (), file);
  return err;
}

static void
dump_bytes (const char *what, const void *data, size_t len)
{
  const uint8_t *b = data;
  size_t i;

  printf ("%s %zu bytes: \"", what, len);
  for (i = 0; i < len; i++)
    putchar (b[i] >= 32 && b[i] < 127 ? b[i] : '.');
  printf ("\"\n");
}

static int
cmd_status (const char *node, const char *name)
{
  device_t dev;
  dev_status_data_t st;
  mach_msg_type_number_t count;
  error_t err;

  err = open_device_mode (node, name, D_READ | D_WRITE, &dev);
  if (err)
    error (1, 0, "device_open %s '%s': %s", node, name, d_strerror (err));

  count = DEV_STATUS_MAX;
  err = device_get_status (dev, TTY_MODEM, st, &count);
  if (err || count != TTY_MODEM_COUNT)
    error (1, 0, "TTY_MODEM: %s (count %u)", d_strerror (err), count);
  printf ("modem=0x%x %s\n", st[0],
          st[0] & TM_CAR ? "(carrier on)" : "(carrier off)");

  count = DEV_STATUS_MAX;
  err = device_get_status (dev, TTY_STATUS, st, &count);
  if (err || count != TTY_STATUS_COUNT)
    error (1, 0, "TTY_STATUS: %s (count %u)", d_strerror (err), count);
  printf ("tty_status ispeed=%d ospeed=%d flags=0x%x\n",
          st[0], st[1], st[3]);

  mach_port_deallocate (mach_task_self (), dev);
  return 0;
}

static int
cmd_write (const char *node, const char *name, const char *msg)
{
  device_t dev;
  int written = 0;
  error_t err;

  err = open_device_mode (node, name, D_WRITE, &dev);
  if (err)
    error (1, 0, "device_open(write-only) %s '%s': %s",
           node, name, d_strerror (err));
  err = device_write (dev, 0, 0, (char *) msg, strlen (msg), &written);
  if (err || written != (int) strlen (msg))
    error (1, 0, "device_write: %s (written %d)", d_strerror (err),
           written);
  printf ("wrote %d bytes\n", written);
  mach_port_deallocate (mach_task_self (), dev);
  return 0;
}

/* Bounded read: poll with D_NOWAIT device_reads (the server
   answers D_WOULD_BLOCK when the FIFO is empty) until data arrives
   or the timeout expires.  timeout_ms==0 (or omitted) keeps the
   old unbounded blocking read for interactive use; a positive
   value bounds the harness wait so a missing host stimulus fails
   loudly instead of hanging the matrix forever.  Each poll is a
   full RPC, so this is a test-client convenience, not a hot path. */
static int
cmd_read (const char *node, const char *name, int want, int timeout_ms)
{
  device_t dev;
  io_buf_ptr_t buf;
  mach_msg_type_number_t nread;
  error_t err;
  int waited_ms = 0;

  /* D_NOWAIT at open: handle nowait makes device_read poll
     (engine timeout 0 -> D_WOULD_BLOCK) instead of blocking.
     Per-call D_NOWAIT alone no longer polls (kernel semantics). */
  err = open_device_mode (node, name,
                          timeout_ms > 0 ? (D_READ | D_NOWAIT) : D_READ,
                          &dev);
  if (err)
    error (1, 0, "device_open(read-only) %s '%s': %s",
           node, name, d_strerror (err));
  for (;;)
    {
      int mode = timeout_ms > 0 ? D_NOWAIT : 0;

      err = device_read (dev, mode, 0, want, &buf, &nread);
      if (err == D_WOULD_BLOCK && timeout_ms > 0)
        {
          if (waited_ms >= timeout_ms)
            error (1, ETIMEDOUT,
                   "read timed out after %d ms (%d bytes wanted)",
                   timeout_ms, want);
          usleep (20000); /* 20 ms poll: cheap, bounded latency */
          waited_ms += 20;
          continue;
        }
      break;
    }
  if (err)
    error (1, 0, "device_read: %s", d_strerror (err));
  dump_bytes ("read", buf, nread);
  if (nread > 0)
    vm_deallocate (mach_task_self (), (vm_address_t) buf, nread);
  mach_port_deallocate (mach_task_self (), dev);
  return 0;
}

static int
cmd_echo (const char *node, const char *name, const char *msg, int want)
{
  device_t dev;
  io_buf_ptr_t buf;
  mach_msg_type_number_t nread;
  int written = 0;
  error_t err;

  err = open_device_mode (node, name, D_READ | D_WRITE, &dev);
  if (err)
    error (1, 0, "device_open %s '%s': %s", node, name, d_strerror (err));
  err = device_write (dev, 0, 0, (char *) msg, strlen (msg), &written);
  if (err || written != (int) strlen (msg))
    error (1, 0, "device_write: %s (written %d)", d_strerror (err),
           written);
  err = device_read (dev, 0, 0, want, &buf, &nread);
  if (err)
    error (1, 0, "device_read: %s", d_strerror (err));
  dump_bytes ("echo-read", buf, nread);
  record ("echo read back what was written",
          nread == strlen (msg) && memcmp (buf, msg, nread) == 0,
          nread == strlen (msg) ? NULL : "length mismatch");
  if (nread > 0)
    vm_deallocate (mach_task_self (), (vm_address_t) buf, nread);
  mach_port_deallocate (mach_task_self (), dev);
  return failures ? 1 : 0;
}

static int
cmd_check (const char *node, const char *name)
{
  device_t dev, dev2;
  dev_status_data_t st;
  mach_msg_type_number_t count;
  char buf[16];
  int written = 0;
  error_t err;

  /* Write-only open is accepted (symmetric stream). */
  err = open_device_mode (node, name, D_WRITE, &dev);
  record ("write-only open accepted", err == 0, d_strerror (err));
  if (err)
    return 1;
  err = device_read (dev, 0, 0, sizeof buf, (io_buf_ptr_t *) buf, &count);
  record ("read through write-only handle refused",
          err == D_INVALID_OPERATION, d_strerror (err));
  mach_port_deallocate (mach_task_self (), dev);

  /* Read-only open refuses writes with D_READ_ONLY. */
  err = open_device_mode (node, name, D_READ, &dev);
  if (err)
    error (1, 0, "read-only device_open: %s", d_strerror (err));
  err = device_write (dev, 0, 0, buf, sizeof buf, &written);
  record ("write through read-only open refused (D_READ_ONLY)",
          err == D_READ_ONLY, d_strerror (err));

  count = DEV_STATUS_MAX;
  err = device_get_status (dev, 0x1234, st, &count);
  record ("unknown get_status flavor refused",
          err == D_INVALID_OPERATION, d_strerror (err));
  err = device_set_status (dev, 0x1234, NULL, 0);
  record ("unknown set_status flavor refused",
          err == D_INVALID_OPERATION, d_strerror (err));

  /* TTY_MODEM set is accepted (term asserts DTR at open). */
  st[0] = TM_LE | TM_DTR;
  err = device_set_status (dev, TTY_MODEM, st, 1);
  record ("TTY_MODEM set accepted", err == 0, d_strerror (err));

  err = device_close (dev);
  record ("device_close succeeds", err == 0, d_strerror (err));

  /* Unknown port name refuses at open, never defaults to port 0. */
  err = open_device_mode (node, "no-such-port-zzz", D_READ, &dev2);
  record ("unknown port name refused (D_NO_SUCH_DEVICE)",
          err == D_NO_SUCH_DEVICE, d_strerror (err));
  if (!err)
    mach_port_deallocate (mach_task_self (), dev2);

  printf ("checks done, %d failures\n", failures);
  return failures ? 1 : 0;
}

int
main (int argc, char **argv)
{
  if (argc < 4)
    {
      fprintf (stderr, "usage: %s NODE status|write|read|echo|check "
               "[NAME ...]\n", argv[0]);
      return 2;
    }
  if (strcmp (argv[2], "status") == 0)
    return cmd_status (argv[1], argv[3]);
  if (strcmp (argv[2], "write") == 0 && argc == 5)
    return cmd_write (argv[1], argv[3], argv[4]);
  if (strcmp (argv[2], "read") == 0 && (argc == 5 || argc == 6))
    return cmd_read (argv[1], argv[3], atoi (argv[4]),
                     argc == 6 ? atoi (argv[5]) : 0);
  if (strcmp (argv[2], "echo") == 0 && (argc == 5 || argc == 6))
    return cmd_echo (argv[1], argv[3], argv[4],
                     argc == 6 ? atoi (argv[5])
                               : (int) strlen (argv[4]));
  if (strcmp (argv[2], "check") == 0)
    return cmd_check (argv[1], argv[3]);
  fprintf (stderr, "usage: %s NODE status|write|read|echo|check "
           "[NAME ...]\n", argv[0]);
  return 2;
}
