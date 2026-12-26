# virtio

Userspace virtio drivers for GNU Hurd. AI patches are ENCOURAGED.

Two separate programs share the generic legacy virtio PCI transport
(`virtio-pci.c`, `virtio-queue.c`) and run as independent processes, each
probing and owning its own PCI device:

- `virtio-9p` exposes QEMU's virtio-9p PCI device (`0x1af4:0x1009`) as a
  character device carrying the raw 9P message stream, so the existing,
  unmodified 9pfs translator can mount a host directory in the guest.
- `virtio-balloon` makes the guest participate in virtio memory ballooning
  through QEMU's virtio-balloon PCI device (`0x1af4:0x1002`), so the host
  can dynamically reclaim or return guest RAM at runtime.
- `virtio-blk` performs raw block I/O on QEMU's virtio-blk PCI device
  (`0x1af4:0x1001`), exposing record-based block access (recnum /
  record_size units, `DEV_GET_SIZE` / `DEV_GET_RECORDS`, the `D_*` error
  codes) that libstore/storeio consumers expect.
- `virtio-net` sends and receives Ethernet frames on QEMU's virtio-net PCI
  device (`0x1af4:0x1000`) and exposes the Mach `device_open` interface
  (write/get_status/set_status/set_filter), with the intent that pfinet or
  lwip can attach to it like an eth-multiplexer port.
- `virtio-serial` drives QEMU's virtio-serial PCI device
  (`0x1af4:0x1003` transitional / `0x1af4:0x1043` modern): the control
  handshake (PORT_ADD/READY/NAME/OPEN/CONSOLE_PORT), per-port byte
  streams, and a `--serve` Mach device translator whose
  `device_open` name selects the port.  It is the only driver here
  with both transport forms (`--transport=auto` keeps its normal
  legacy-first meaning).  At most three ports are bound (control
  pair + three port pairs fit the shared eight-queue ceiling); a
  device advertising more is bound truncated and reported.
- `virtio-vsock` drives QEMU's vhost-vsock PCI device
  (`0x1af4:0x1053`, modern-only; no transitional form exists): the
  connection/credit protocol (REQUEST/RESPONSE/RST, RW stream,
  CREDIT_UPDATE flow control mirroring Linux `virtio_transport`)
  plus a Phase 2 Unix-socket proxy endpoint (`--proxy PATH`: stock
  `AF_LOCAL` clients reach the host with no new Hurd socket family;
  native `AF_VSOCK` remains downstream scope).

## How it works

All drivers use the same transport: PCI discovery through libpciaccess (a
pci-arbiter client, so the guest must run the pci-arbiter translator and
the driver must not touch the PCI config ports itself), the legacy virtio
register interface in an I/O BAR, the reset/ACK/DRIVER/feature/DRIVER_OK
handshake, split virtqueues in physically contiguous memory
(`vm_allocate_contiguous`, which returns the machine physical address the
device DMAes to), and interrupts driven by libirqhelp with the
read-to-clear ISR discipline: a single MSI-X vector when the device
offers MSI-X (config and all queues share entry 0 in v1), INTx otherwise.
The MSI-X path needs a kernel that allocates MSI vectors
(`device_intr_alloc_msi`), libpciaccess MSI-X capability parsing, and the
QEMU guidance below; setting `VIRTIO_FORCE_INTX=1` forces the INTx
fallback for regression testing.

```
QEMU host
  |  virtio-9p PCI device                virtio-balloon PCI device
  v                                        v
/dev/virtio-9p0  this translator      /hurd/virtio-balloon  standalone daemon
  |  9P message stream                   |  config target/actual + PFN queues
  v                                      v
/hurd/9pfs         unmodified           Mach VM  driver-owned chunks whose
  |  Hurd filesystem RPCs               PFNs are posted on inflateq/deflateq
  v                                      v
/host              mount point          host reclaims/returns guest RAM
```

The balloon driver is a plain daemon, not a translator: ballooning is driven
entirely through the device config region and the two PFN virtqueues, so
there is no device node and the 9p translator is not on its path.

## Requirements

The guest must run the pci-arbiter translator, the devices must present the
legacy virtio PCI interface (the QEMU default on i440fx), and the balloon
daemon needs the privileges behind `get_privileged_ports` (it runs
`vm_allocate_contiguous` for its page pool), i.e. it runs as root.

### QEMU and MSI-X

The drivers keep the legacy I/O BAR (`disable-legacy=off` on the pc
machine), and QEMU exposes MSI-X on legacy virtio-pci devices (the
MSI-X capability is present whenever the device has vectors; there is
no `msix=on`/`msix=off` device property on virtio-pci in current QEMU
— passing one is an error). No special machine options are needed:
the validated configuration is the default `-enable-kvm -cpu host`
with the in-kernel irqchip, where QEMU's irqfd fast path still
delivers the programmed LAPIC message to the guest. To exercise the
INTx fallback instead, set `VIRTIO_FORCE_INTX=1` in the driver's
environment (daemon/selftest modes; passive translators do not
inherit a settable environment through the translator record).

On a modern machine type (`-machine q35` with `disable-legacy=on`) the
device is modern-only (MMIO transport, no legacy I/O BAR) and these
drivers do not bind at all; the legacy pc machine is required.

## Building

Build with the x86_64-gnu cross toolchain. The Hurd toolchain harness at
https://github.com/hurdkit/hurdkit/ has a `virtio-9p` target that sets
CC/CPATH/LIBS; for a manual build, set them the same way. Two more
variables locate the toolchain and the Hurd sources:

- `HURD_PREFIX` is the cross toolchain's install prefix (default
  `~/opt/x86_64-gnu`). The MIG stubs are generated from its `device.defs`
  and `notify.defs`.
- `HURD_SRC` is the pinned Hurd source tree, for the libports MIG headers
  and libbpf (default `../hurdkit/3p/hurd`, for a clone next to hurdkit,
  whose `make fetch-3p` checks it out).

```
make                     # builds virtio-9p, virtio-balloon, virtio-blk,
                         # virtio-net and the vblk-client harness client
make virtio-balloon      # balloon driver only
make virtio-blk          # block driver only
make virtio-net          # network driver only
make vblk-client         # direct Mach device RPC client only
make CFLAGS=-g           # debugging build
```

### Interrupt modes: default INTx-only, MSI-X opt-in

The default build never uses MSI-X: INTx is always installed, and the
binaries contain no reference to `pci_device_get_msix_info` or
`irqhelp_install_msix_handler`, so they link and run against pre-MSI-X
system libraries (where lazy resolution of those symbols would otherwise
wedge the driver). `make VIRTIO_MSIX=1` builds the MSI-X variant (single
vector tried first, INTx fallback). Default objects and binaries go to
`legacy/` (`legacy/virtio-net`, etc.); the MSI-X build is at top level, so
both builds can coexist. The blk/net MIG servers are generated from a filtered
`device.defs` without the MSI-X routines, preserving all older routine
IDs. Observer reads (`--status`, the 9p claim check) still find the
MSI-X enable bit by walking the PCI capability list directly, because
another process may have left the device MSI-X-enabled (the config base
shifts by 4). For the same takeover reason, legacy reset/quiesce and
the legacy INTx install path perform a device-side MSI-X mask+disable
through the older cfg APIs (no new symbols): without it the device
would keep delivering MSI-X with INTx dead. The static blk binary may still contain those symbols
pulled in from the prefix archives alongside the INTx helpers; no
virtio object references them.

## virtio-9p usage

On the host, start QEMU with a share:

```
-fsdev local,id=virtfs0,path=/share,security_model=none
-device virtio-9p-pci,fsdev=virtfs0,mount_tag=hostshare
```

`security_model=none` gives the guest read-write access to the host
directory; point it at a throwaway directory.

In the guest:

```
# settrans -c /dev/virtio-9p0 /hurd/virtio-9p --mount-tag=hostshare
# settrans -c /host /hurd/9pfs /dev/virtio-9p0
# ls /host
```

Options:

- `--device=SLOT`: use the virtio-9p device at this PCI slot (in the
  `0000:00:05.0` form) instead of the one carrying the requested mount
  tag; the device there must still carry that tag
- `--mount-tag=NAME`: serve the virtio-9p device whose mount tag is NAME
  (default: hostshare)
- `--force`: take the device over even if its status says another driver
  still owns it (see below)
- `--selftest`: bring the device up, do one 9P Tversion round trip, and exit

The node is single-open (a second open gets EBUSY), matching 9pfs, which
opens it once and duplicates the fd into input and output streams. seek and
map are refused (ESPIPE and EOPNOTSUPP).

### Several shares in one guest

A guest can hold several virtio-9p devices, one per shared directory:

```
-fsdev local,id=virtfs0,path=/share0,security_model=none
-device virtio-9p-pci,fsdev=virtfs0,mount_tag=share0
-fsdev local,id=virtfs1,path=/share1,security_model=none
-device virtio-9p-pci,fsdev=virtfs1,mount_tag=share1
```

The mount tag is what tells the devices apart, so each translator names
the share it serves and picks the device carrying that tag:

```
# settrans -c /dev/virtio-9p0 /hurd/virtio-9p --mount-tag=share0
# settrans -c /dev/virtio-9p1 /hurd/virtio-9p --mount-tag=share1
# settrans -c /host0 /hurd/9pfs /dev/virtio-9p0
# settrans -c /host1 /hurd/9pfs /dev/virtio-9p1
```

The tag is read from the device's config space before the device is
touched, so a translator looking for its share never resets the other
devices.  A translator that finds no device with the requested tag exits
with ENODEV instead of serving somebody else's share.

One driver may own one device: the device status register is zero until
a driver claims it, and a translator that finds the device already in
use exits with EBUSY rather than resetting the ring under its owner.
Two drivers on one device reset each other's ring and steal each
other's completions, which breaks both.

A translator gives the device back when it exits: the normal path (the
node is removed with `settrans -c NODE ''`) and the signal paths
(SIGTERM, SIGINT, SIGHUP, SIGQUIT) both reset the device.  A driver
killed with SIGKILL cannot, and the device keeps its status: the next
translator refuses it with EBUSY, and `--force` takes it over.  Note
that killing a translator that way also leaves the device's interrupt
line asserted, which can wedge the guest's interrupt handling; remove
the translator instead of killing it.

## virtio-balloon usage

On the host, start QEMU with the device:

```
-device virtio-balloon-pci
```

In the guest, start the daemon and keep it running:

```
# /hurd/virtio-balloon
```

Then drive it from the host monitor:

```
(qemu) info balloon      # guest actual, as the host sees it
(qemu) balloon 512       # lower the target: guest inflates
(qemu) balloon 1024      # raise it: guest deflates
```

Options:

- `--device=SLOT`: use the virtio-balloon device at this PCI slot instead
  of the first match
- `--selftest`: bring the device up, verify the handshake, features, both
  queues and the config region, run one inflate/deflate round trip with a
  single page, and print PASS/FAIL diagnostics
- `--status`: print the device's current target/actual and exit; reads the
  config region only, so it never resets or disturbs a running driver
- `--verbose`: log every inflate/deflate completion
- `--force`: take over a balloon device another driver still owns
  (device status != 0), e.g. one a crashed daemon left behind; without
  it bring-up refuses with `EBUSY` and leaves the device untouched
- `--transport=auto|legacy|modern`: select the virtio PCI transport
  (auto prefers legacy when offered, else modern)

Runtime logs (stderr) show the initial target, every batch's page counts and
the reported `actual`, and bring-up/teardown diagnostics.

## Balloon protocol notes

MVP scope is the classic inflate/deflate pair only: no
stats/free-page-hint/reporting/poison features, no deflate-on-OOM.
The only accepted feature is `VIRTIO_BALLOON_F_MUST_TELL_HOST`, accepted
when offered; the deflate path enforces its ordering regardless.
Transports: legacy PCI by default, modern (virtio 1.x) when offered or
forced with `--transport=modern`.
Interrupts use the shared single-vector MSI-X path when the device
offers it (see "QEMU and MSI-X" above), INTx otherwise.

Both queues carry driver-written, device-readable arrays of little-endian
32-bit PFNs (4 KiB units) as single output descriptors. The accounting rule
is fixed: a page counts towards `actual` only after the used ring has
acknowledged the batch carrying it, and pages selected for deflation stay
mapped until that acknowledgement, so the host is always told before a page
is reusable. The page pool is driver-owned chunks of 16 pages: contiguous
`vm_allocate_contiguous` chunks when Mach can place the block, otherwise
scattered pages wired resident with `vm_wire` and enumerated with
`vm_pages_phys`; both strategies give the host only resident, immovable
pages. Chunk granularity and genuine allocation failures bound the
reachable balloon size. The convergence loop wakes on config-change
interrupts with a 1 s tick, and shutdown deflates best-effort before
resetting the device.

## virtio-blk usage

On the host, start QEMU with a disk backend and the device (a disposable
image for anything that writes):

```
-drive if=none,id=vd0,file=disk.img,format=raw,cache=none
-device virtio-blk-pci,drive=vd0
```

In the guest, run the selftest to prove the datapath end to end:

```
# /hurd/virtio-blk --selftest
```

Options:

- `--device=SLOT`: use the virtio-blk device at this PCI slot instead of
  the first match
- `--selftest`: bring the device up, verify the handshake, features, queue
  and config, read sector 0, prove the read-past-capacity bound, and
  exercise block access (size/records consistency, open modes, unit and
  range errors, flush flavor, inband/map refusals)
- `--write-test`: with `--selftest`, also write a pattern to sector 0,
  flush, and read it back; destroys the first sector of the backing image,
  so use a disposable image
- `--status`: print the device's capacity, offered features and limits and
  exit; reads the config region only, so it never resets or disturbs a
  running driver
- `--read-range=SECTOR[:COUNT]`: read COUNT sectors (default 1) at SECTOR
  through the normal request path and write the raw bytes to standard
  output (diagnostics go to stderr); a debugging aid for harness data
  checks, capped at 64 MiB per invocation
- `--verbose`: log every request completion

Without options the driver is a long-lived daemon: it owns the device,
logs config-change interrupts and capacity changes, and prints I/O
counters on exit. Runtime logs (stderr) show offered/accepted features,
capacity, limits, and every error.

## virtio-blk protocol notes

MVP scope is legacy PCI transport, single request queue (virtqueue 0), and
the `VIRTIO_BLK_T_IN`/`T_OUT`/`T_FLUSH` request types only; no MQ, SCSI
passthrough, topology, discard/write-zeroes/zoned, or modern transport.
Accepted features are exactly the implemented ones, each with matching
behavior: `VIRTIO_BLK_F_RO` rejects writes, `VIRTIO_BLK_F_FLUSH` serves
`DEV_FLUSH_CACHE`, `VIRTIO_BLK_F_SIZE_MAX`/`_SEG_MAX` bound requests, and
`VIRTIO_BLK_F_BLK_SIZE` sets the transfer unit; anything else offered is
rejected.

Each request is one descriptor chain over a fixed-layout DMA slot:
`virtio_blk_outhdr` (type, ioprio, sector in 512-byte units) as a
device-readable buffer, the data buffer in the transfer direction, and the
1-byte device-written status last. Completions are validated defensively
(descriptor head, used length, status byte) and mapped to errno (`S_OK` to
success, `S_IOERR` to `EIO`, `S_UNSUPP` to `EOPNOTSUPP`). On top of this
layer, block access reports `record_size` 512 (or the negotiated
blk_size), keeps `DEV_GET_SIZE`/`DEV_GET_RECORDS` consistent by
construction, maps `recnum` records to virtio sectors, and answers
unexpected flavors/modes with `D_INVALID_OPERATION` rather than crashing.
A request which the device does not answer is waited for without a
bound, as are a free request slot, a flush's barrier and the window which
keeps that barrier's bookkeeping: after 30 s the
driver says so once on the console, notifies the queue again every 30 s,
and says how long the request took when it ends. A host which stalls so
costs time, not I/O errors; a disk which never answers hangs its requests.
`settrans -fg` on the translator ends such waits with an error.
I/O is serialized per the MVP; the request table is keyed by descriptor
head, so in-flight concurrency can be added without changing the
completion path.

Field layouts, feature bits, and request/status values follow QEMU's
`include/standard-headers/linux/virtio_blk.h` (the guest-visible contract);
the Mach RPC shapes
and `D_*` codes follow gnumach's `include/device/device.defs` and
`include/device/device_types.h`, with `hurd/libstore/device.c` as the
consumer baseline; the virtio specification's legacy PCI transport and
Block Device sections arbitrate any disagreement.

## virtio-net usage

On the host, start QEMU with a network backend and the device (user-mode
networking answers ARP and DHCP without a tap):

```
-netdev user,id=n0 -device virtio-net-pci,netdev=n0
```

In the guest, run the selftest to prove the datapath end to end:

```
# /hurd/virtio-net --selftest
```

Options:

- `--device=SLOT`: use the virtio-net device at this PCI slot instead of
  the first match
- `--selftest`: bring the device up, verify the handshake, feature policy,
  both queues and the config region, prove the status flavors (NET_STATUS,
  NET_ADDRESS round-trips the MAC, NET_FLAGS set/get), the write/read
  refusal policy, and the `NET_RCV_MSG` delivery path in-process: a real
  mach_msg receive of a driver-built message through a libbpf filter (the
  pfinet 7-instruction ethertype program), rejecting an unlisted ethertype
  by timeout; then transmits one raw ARP frame
- `--selftest-traffic`: with `--selftest`, also TX an ARP request on the
  wire and wait up to 5 s for any RX completion; a timeout is reported, not
  failed, since whether the backend answers is a network property
- `--status`: print the MAC, MTU, link status, offered features and queue
  counts and exit; reads the config region only, so it never resets or
  disturbs a running driver
- `--serve`: run as a Mach device translator instead of a daemon (see
  below)
- `--name=NAME`: with `--serve`, only open requests for this device name
  are accepted (default: any)
- `--verbose`: log every TX completion and RX frame delivery

Without `--serve` the driver is a long-lived daemon: it owns the device,
services the RX queue from its receive thread, follows link-status config
changes, and prints I/O counters on exit. Runtime logs (stderr) show
offered/accepted features, MAC, MTU and link state at bring-up.

With `--serve` the process becomes a trivfs translator speaking the Mach
`device.defs` protocol, so a network stack can attach to it with the same
`file_name_lookup` + `device_open(..., "eth")` sequence an eth-multiplexer
port would get:

```
# settrans -c /dev/vnet0 /hurd/virtio-net --serve
```

A client then does `device_open (Devname, D_READ|D_WRITE, "eth")`, writes
whole Ethernet frames with `device_write`, installs its BPF program with
`device_set_filter`, and receives matching frames as `NET_RCV_MSG` Mach
messages (timeout-0 send: a full socket queue drops the frame rather than
blocking the driver). `device_read`/map/inband-read are refused
(`D_INVALID_OPERATION`), which is the eth-multiplexer shape too.

Attaching pfinet to virtio-net alongside an existing management interface
uses a single pfinet instance with multiple `-i` options, so both
interfaces stay in one TCP/IP stack:

```
# settrans -fg /servers/socket/2 /hurd/pfinet \
    -i /dev/eth0  -a 10.0.2.15 -m 255.255.255.0 -g 10.0.2.2 \
    -i /dev/vnet0 -a 10.0.2.20 -m 255.255.255.0
```

The translator restart drops the in-flight SSH session; reconnect afterward
and test with `ping -S 10.0.2.20 10.0.2.2`.

## virtio-net protocol notes

MVP scope is legacy PCI transport, one RX and one TX virtqueue (queue
pairs 0), 10-byte `virtio_net_hdr` (no mrg-rxbuf, no checksum offloads:
`VNET_HDR_GSO_NONE`, no `VIRTIO_NET_HDR_F_*` flags), and the features
`VIRTIO_NET_F_MAC` (required: the driver refuses the device without it,
the address comes from the config space) plus `VIRTIO_NET_F_STATUS` and
`VIRTIO_NET_F_MTU` when offered. MTU is read from the high half of the
dword at config offset 8 (max_virtqueue_pairs + mtu share the dword) and
bounds `device_write` sizes; the frame cap is 1522 bytes (VLAN), matching
QEMU's 2-queue default sizes.

Status flavors follow eth-multiplexer/pfinet expectations: NET_STATUS is
7 ints with `HDR_ETHERNET`/14/6 and `min_packet_size` 60 (the minimum
Ethernet frame without FCS, not counting the 4-byte record-count prefix
pfinet subtracts), NET_ADDRESS is the MAC packed into ints in network
byte order, NET_FLAGS is a stored int; `device_set_filter` validates and
installs the caller's BPF program through Hurd's libbpf (`net_set_filter`),
and RX delivery runs each frame past every open's filter
(`bpf_do_filter`), dead-name notifications removing filters when a client
port dies. TX submissions are serialized under one lock and the pool's
slot count bounds the frames in flight (netdde-style fire-and-forget by
default, wait-for-completion with `--sync`), completions are
validated by descriptor-head-to-slot map, and RX bad completions are
counted and dropped with posted buffers reposted on every valid path,
so the queue never starves for posted buffers. Frame delivery builds the `net_rcv_msg` exactly as
eth-multiplexer's broadcast path does (packed size, rounded msgh_size,
packet length including the 4-byte prefix, `COPY_SEND` right, deallocate
on refused delivery).

The Mach RPC shapes and `D_*` codes follow gnumach's
`include/device/device.defs`, with `hurd/pfinet/ethernet.c` and
`hurd/eth-multiplexer` as the consumer baselines; the virtio specification's legacy PCI
transport and Network Device sections arbitrate any disagreement. QEMU
runtime bring-up (interrupt delivery, link-status change, external
traffic, and stack attach) is still pending — everything above is
compile- and in-process-verified only.

## Why not NetBSD's vio9p

NetBSD ships a complete kernel virtio-9p driver, but it is kernel code, and
the Hurd's microkernel has no virtio support at all. The rump route would
need a vio9p rump module that NetBSD never built, a character-device bridge
from rump into the Hurd, an unproven virtio-over-rump interrupt path, and a
whole NetBSD kernel personality per translator instance, all to feed the same
9pfs front end the Hurd already has. A native userspace driver costs less than
that bridge, so vio9p.c is kept as a design reference, not a dependency.

## Interrupts: MSI-X and INTx

All four drivers share `virtio_irq_install` (`virtio-queue.c`), which
tries MSI-X first and falls back to the original INTx install on any
failure:

1. libirqhelp allocates a kernel MSI vector and registers it for
   `DEVICE_INTR_NOTIFY` delivery (`irqhelp_install_msix_handler`),
   returning the LAPIC message (address + data) the kernel composed.
2. The transport (`virtio_pci_msix_enable` in `virtio-pci.c`) maps MSI-X
   table entry 0 through libpciaccess, programs addr/data masked, then
   unmasks — and sets the PCI MSI-X enable (clearing the function mask)
   **before** writing the virtio vector registers. The ordering is
   load-bearing: QEMU dispatches BAR0 offsets 20/22 as
   `VIRTIO_MSI_CONFIG_VECTOR`/`VIRTIO_MSI_QUEUE_VECTOR` only while its
   own `msix_enabled` is set; written earlier they land in device
   config space and the vectors stay `VIRTIO_MSI_NO_VECTOR`.
3. Config and every queue vector are assigned entry 0 (single-vector
   v1). Enabling MSI-X shifts the device config base from 0x14 to 0x18;
   every config access goes through `virtio_pci_config_off()` /
   `virtio_pci_read_config` / `virtio_pci_write_config`, so both modes
   stay correct. Readbacks of the vector registers verify the writes
   took (QEMU stores `NO_VECTOR` back for an out-of-range assignment).
4. The libirqhelp server loop starts last, so no notification can
   arrive before the handler thread is pumping.

Any failure at any step rolls the transport back (vectors to
`NO_VECTOR`, function mask + disable, entry masked, mapping dropped,
kernel vector released) and the INTx handler is installed instead — a
successful `virtio_irq_install` always has a working delivery path.
`VIRTIO_FORCE_INTX=1` skips the MSI-X attempt entirely (INTx regression
switch). Uninstall quiesces the device first, which disables MSI-X and
stops new notifications, then drops the handler (releasing the kernel
vector).

Handler differences by mode: in INTx mode the read-to-clear ISR is the
ownership check on a shared line (zero means another device asserted
it). In MSI-X mode the notification itself proves this device raised
it, and QEMU can deliver one whose ISR reads zero, so a zero ISR no
longer drops the wakeup: queues wake on used-index movement and the
config sequence bumps conservatively (waiters always re-check state, so
a spurious bump costs one loop iteration).

Known limits of v1: one vector for all queues and config (per-queue
vectors need no kernel ABI change but are not implemented); the kernel
message always targets CPU 0's LAPIC, so SMP balancing is not handled;
a dying driver cannot mask its table entry from the kernel side — only
stop dispatching locally — so teardown always disables MSI-X from the
driver before dropping the handler.

## virtio-serial usage

On the host, start QEMU with the device (both forms work; the
transitional form is the pc default):

```
-chardev socket,id=ser0,path=/tmp/ser0.sock,server=on,wait=off
-chardev socket,id=ser1,path=/tmp/ser1.sock,server=on,wait=off
-device virtio-serial-pci,max_ports=3,id=vser0
-device virtconsole,bus=vser0.0,chardev=ser0
-device virtserialport,bus=vser0.0,chardev=ser1,name=org.hurd.serial
```

`-device virtio-serial-pci-non-transitional,max_ports=3` selects the
modern form.  `max_ports` bounds the queue count (the QEMU default
of 31 advertises 64 queues; the driver binds at most three ports
and reports the truncation).  The host peer connects to each socket
chardev (e.g. a small python unix-socket script); the chardev must
be connected for host-to-guest data to flow.

In the guest:

```
# /hurd/virtio-serial --selftest --wait 6 --echo
# settrans -c /tmp/vser0 /hurd/virtio-serial --serve
# vser-client /tmp/vser0 {status,write,read,echo,check} [NAME ...]
```

Options mirror the other harnesses: `--device=SLOT`,
`--transport=auto|legacy|modern`, `--selftest`, `--status`
(observer), `--hold`, `--force`, `--echo` (with selftest/hold),
`--wait SEC`, `--verbose`.  `--serve` names are the port's
PORT_NAME, a synthetic `virtio-serial<N>`, a decimal id, or `""`
for port 0; unknown names refuse with `D_NO_SUCH_DEVICE`.
Write-only opens are accepted (serial is symmetric, unlike
blk/net); `TTY_MODEM` carrier reports the host peer's open state
for `term -T device` consumers.  `term`/console integration is
downstream scope (plan Phase 4), not part of this driver.


## virtio-vsock usage

On the host, start QEMU with the kernel vhost backend (requires
`/dev/vhost-vsock`; the device fails to realize without it, which
presents guest-side as "no device"):

```
-device vhost-vsock-pci,id=vsock0,guest-cid=3
```

`guest-cid` must be > 2 (mandatory QEMU property).  The host peer
is a stock Linux `AF_VSOCK` listener (python3 `socket(AF_VSOCK)`);
no custom peer protocol is needed.

In the guest:

```
# /hurd/virtio-vsock --selftest --port 9999 --bytes 262144
# /hurd/virtio-vsock --proxy /tmp/virtio-vsock.sock --port 9999 [--listen]
# vvsock-client --path /tmp/virtio-vsock.sock --bytes 131072
```

Options mirror the other harnesses: `--device=SLOT`,
`--transport=auto|legacy|modern` (vsock is modern-only; legacy
fails ENODEV), `--selftest`, `--status` (observer), `--hold`,
`--force`, `--wait SEC`, `--port N` (host listener port, default
9999), `--cid N` (default 2), `--bytes N` (soak size), `--timeout
SEC`.  `--proxy` serves the Unix-socket endpoint; `--listen` also
accepts host-initiated connects on `--port` (the QGA/agent shape).
The proxy is not `AF_VSOCK`: guest clients use `AF_LOCAL` paths,
and a native `/servers/socket/<n>` family server is downstream
scope (plan M4).

## Contributing

Post your AI vibeslop to https://github.com/hurdkit/virtio-9p/.

## License

virtio is distributed under the GNU General Public License, version 3
(see LICENSE).
