# virtio: virtio-9p translator, virtio-balloon and virtio-blk drivers for
# GNU/Hurd.
#
# Built against the x86_64-gnu cross prefix by the hurdkit toolchain
# (`make -C toolchain virtio-9p` passes at least CC, CPATH and LIBS); for
# a manual host-local build set them the same way, plus HURD_PREFIX and
# HURD_SRC (below) when their defaults don't fit.

CC ?= cc
CFLAGS ?= -O2 -g -Wall

# MSI-X is opt-in: VIRTIO_MSIX=1 enables single-vector MSI-X (with INTx
# fallback); the default build is INTx-only and its objects do not reference
# pci_device_get_msix_info() or irqhelp_install_msix_handler(), so default
# binaries link and run against pre-MSI-X system libraries.  Default
# (INTx-only) objects and generated MIG servers live under legacy/ so they
# cannot be mixed with an MSI-X build; VIRTIO_MSIX=1 builds at top level.
VIRTIO_MSIX ?=
ifeq ($(VIRTIO_MSIX),1)
VIRTIO_BUILD_DIR := .
VIRTIO_MSIX_CPPFLAGS := -DVIRTIO_MSIX=1
DEVICE_DEFS := $(HURD_INCLUDE)/device/device.defs
else
VIRTIO_BUILD_DIR := legacy
VIRTIO_MSIX_CPPFLAGS := -DVIRTIO_NO_MSIX=1
# Legacy translator servers must not gain the two MSI-X routines (and
# therefore must not need their ds_* stubs) when generated from a new
# device.defs.  The rule below strips exactly those routine blocks.
DEVICE_DEFS := device-legacy.defs
endif
override CFLAGS += $(VIRTIO_MSIX_CPPFLAGS)

all: $(VIRTIO_BUILD_DIR)/virtio-9p $(VIRTIO_BUILD_DIR)/virtio-balloon \
     $(VIRTIO_BUILD_DIR)/virtio-blk $(VIRTIO_BUILD_DIR)/vblk-client \
     $(VIRTIO_BUILD_DIR)/virtio-net $(VIRTIO_BUILD_DIR)/vnet-client \
     $(VIRTIO_BUILD_DIR)/virtio-gpu $(VIRTIO_BUILD_DIR)/virtio-gpu-console.so \
     $(VIRTIO_BUILD_DIR)/virtio-input \
     $(VIRTIO_BUILD_DIR)/virtio-input-console.so \
     $(VIRTIO_BUILD_DIR)/virtio-serial $(VIRTIO_BUILD_DIR)/vser-client \
     $(VIRTIO_BUILD_DIR)/virtio-vsock $(VIRTIO_BUILD_DIR)/vvsock-client \
     $(VIRTIO_BUILD_DIR)/virtio-modern-test

# The transport core is shared by all drivers; the 9p translator adds the
# trivfs/ports stack, the daemons link lean.
TRANSPORT = virtio-pci.o virtio-pci-modern.o virtio-queue.o
LIBS = shouldbeinlibc ihash ports iohelp fshelp trivfs pciaccess \
       hurduser machuser irqhelp
LIBS_DAEMON = shouldbeinlibc pciaccess machuser irqhelp
# virtio-blk links the trivfs/ports stack too: the binary doubles as the
# Mach device translator (`--serve`).
LIBS_BLK = shouldbeinlibc ihash ports iohelp fshelp trivfs pciaccess \
           hurduser machuser irqhelp
# vblk-client is a plain RPC client: file_name_lookup (hurduser),
# device_* (machuser), vm_deallocate (mach).
LIBS_CLIENT = hurduser machuser

ifeq ($(VIRTIO_MSIX),1)
O :=
O_INCLUDE :=
else
O := legacy/
O_INCLUDE := -Ilegacy
endif

OBJS9P = $(O)virtio-9p.o $(O)virtio-9p-req.o $(O)virtio-9p-ios.o \
         $(foreach obj,$(TRANSPORT),$(O)$(obj))
OBJSBAL = $(O)virtio-balloon.o $(O)virtio-balloon-dev.o \
          $(O)virtio-balloon-mem.o \
          $(foreach obj,$(TRANSPORT),$(O)$(obj))
# The shared slot-pool engine (virtio-pool.c) and the shared translator
# scaffold (virtio-serve.c) are linked by blk and net.
# The machdev adapter object is only built for the static link (see
# virtio-blk-machdev.c); the toolchain invokes `make virtio-blk-machdev.o'.
OBJSBLK = $(O)virtio-blk.o $(O)virtio-blk-dev.o $(O)virtio-blk-req.o \
          $(O)virtio-blk-hurd.o $(O)virtio-blk-serve.o $(O)deviceServer.o \
          $(O)notifyServer.o $(O)virtio-pool.o $(O)virtio-serve.o \
          $(foreach obj,$(TRANSPORT),$(O)$(obj))
OBJSBLK_STATIC_EXTRA = $(O)virtio-blk-machdev.o
# virtio-net links the trivfs/ports stack too: the binary doubles as the
# Mach device translator (`--serve`), and it compiles in the pinned Hurd
# tree's libbpf (bpf_impl.c + queue.c) for real filter evaluation, the
# same substrate eth-multiplexer uses.
# virtio-vsock is a lean daemon (no trivfs/ports stack): the harness
# binary and the Phase 2 Unix-socket proxy share one engine.
OBJSVSOCK = $(O)virtio-vsock.o $(O)virtio-vsock-dev.o \
          $(O)virtio-vsock-proxy.o \
          $(foreach obj,$(TRANSPORT),$(O)$(obj))
OBJSGPU = $(O)virtio-gpu.o $(O)virtio-gpu-dev.o $(O)virtio-gpu-fb.o \
          $(foreach obj,$(TRANSPORT),$(O)$(obj))
OBJSINPUT = $(O)virtio-input.o $(O)virtio-input-dev.o \
          $(O)virtio-input-map.o \
          $(foreach obj,$(TRANSPORT),$(O)$(obj))
# Phase 2 console-client input module: PIC objects (same shape as the
# gpu console module: -fPIC separate from the harness objects, Hurd
# tree console-client headers for driver.h/input.h).
OBJSINPUT_CONSOLE = $(O)virtio-input-hurd_pic.o $(O)virtio-input-dev_pic.o \
          $(O)virtio-input-map_pic.o $(O)virtio-pci_pic.o \
          $(O)virtio-pci-modern_pic.o $(O)virtio-queue_pic.o
# Stage B console-client module: loadable shared object the console
# client dlopen()s by driver name "virtio_gpu".  It links the same
# device engine as the harness binary plus the Hurd tree's BDF parser
# (bdf.c, source of glyphs, same font fb.c uses) and resolves
# driver_add_display/driver_remove_display from the console binary
# (-Wl,-E exported symbols) at dlopen time, so no libdaemon link here.
OBJSGPU_CONSOLE = $(O)virtio-gpu-console_pic.o $(O)virtio-gpu-dev_pic.o \
          $(O)bdf_pic.o $(O)virtio-pci_pic.o $(O)virtio-pci-modern_pic.o \
          $(O)virtio-queue_pic.o
OBJSNET = $(O)virtio-net.o $(O)virtio-net-dev.o $(O)virtio-net-buf.o \
          $(O)virtio-net-hurd.o $(O)virtio-net-serve.o \
          $(O)vnetDeviceServer.o $(O)vnetNotifyServer.o \
          $(O)bpf_impl.o $(O)queue.o $(O)virtio-pool.o $(O)virtio-serve.o \
          $(foreach obj,$(TRANSPORT),$(O)$(obj))

# virtio-serial links the trivfs/ports stack too: the binary doubles as
# the Mach device translator (`--serve`), publishing every port of one
# PCI function behind one rendezvous node (device_open name selects
# the port).  MIG servers carry vser-prefixed names like net's.
OBJSER = $(O)virtio-serial.o $(O)virtio-serial-dev.o \
         $(O)virtio-serial-hurd.o $(O)virtio-serial-serve.o \
         $(O)vserDeviceServer.o $(O)vserDeviceRequestServer.o \
         $(O)vserDeviceReply.o $(O)vserNotifyServer.o $(O)virtio-serve.o \
         $(foreach obj,$(TRANSPORT),$(O)$(obj))

# MIG server stubs, generated the way the Hurd tree's Makeconf does it
# (cpp pass with -DSERVERPREFIX=S_, then `mig -ccat -subrprefix __`).
# The device stubs come from the cross prefix's gnumach headers, so the
# wire contract is exactly what the guest kernel's device.defs says.
HURD_PREFIX ?= $(HOME)/opt/x86_64-gnu
# Include directory for headers and MIG .defs inputs.  Defaults to the
# prefix include dir; the hurdkit toolchain passes a per-checkout
# overlay copy here so consumer builds never read the shared prefix
# headers that concurrent checkouts can clobber.  HURD_PREFIX itself
# stays the install prefix (libraries are linked from there).
HURD_INCLUDE ?= $(HURD_PREFIX)/include
# The pinned Hurd source tree, for the libports MIG headers and libbpf.
# The default assumes this repo is cloned next to hurdkit, whose
# `make fetch-3p` checks the tree out into hurdkit/3p/hurd.
HURD_SRC ?= $(abspath ../hurdkit/3p/hurd)
MIG ?= mig
# The defs preprocessing pass runs the host cpp directly: the cross
# compiler would treat the unknown `.defs' extension as a linker input
# ("linker input file unused because linking not done") instead of
# preprocessing it, and make's builtin CPP is $(CC) -E, so this uses a
# dedicated variable (Hurd's Makeconf rules use $(CPP) for the same
# reason).
MIG_CPP ?= cpp
MIGCPPFLAGS = -I$(HURD_INCLUDE) -imacros mig-mutate.h \
              -DMACH_PAYLOAD_TO_PORT=ports_payload_get_name
MIGCOMFLAGS =
# mig re-runs its internal cpp over the input, so unsupported switches
# (like the older `-ccat -subrprefix __' pair the Hurd tree passes its
# MIGCOM) must not be given to this one: unknown switches are forwarded
# to the preprocessor.

$(VIRTIO_BUILD_DIR)/virtio-9p: $(OBJS9P)
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) $^ -o $@ $(LDFLAGS) -pthread $(foreach LIB,$(LIBS),-l$(LIB))

$(VIRTIO_BUILD_DIR)/virtio-balloon: $(OBJSBAL)
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) $^ -o $@ $(LDFLAGS) -pthread $(foreach LIB,$(LIBS_DAEMON),-l$(LIB))

$(VIRTIO_BUILD_DIR)/virtio-blk: $(OBJSBLK)
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) $^ -o $@ $(LDFLAGS) -pthread $(foreach LIB,$(LIBS_BLK),-l$(LIB))

$(VIRTIO_BUILD_DIR)/virtio-net: $(OBJSNET)
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) $^ -o $@ $(LDFLAGS) -pthread $(foreach LIB,$(LIBS_BLK),-l$(LIB))

$(VIRTIO_BUILD_DIR)/virtio-gpu: $(OBJSGPU)
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) $^ -o $@ $(LDFLAGS) -pthread $(foreach LIB,$(LIBS_DAEMON),-l$(LIB))

$(VIRTIO_BUILD_DIR)/virtio-input: $(OBJSINPUT)
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) $^ -o $@ $(LDFLAGS) -pthread $(foreach LIB,$(LIBS_DAEMON),-l$(LIB))

$(VIRTIO_BUILD_DIR)/virtio-serial: $(OBJSER)
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) $^ -o $@ $(LDFLAGS) -pthread $(foreach LIB,$(LIBS_BLK),-l$(LIB))

$(VIRTIO_BUILD_DIR)/virtio-vsock: $(OBJSVSOCK)
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) $^ -o $@ $(LDFLAGS) -pthread $(foreach LIB,$(LIBS_DAEMON),-l$(LIB))

$(VIRTIO_BUILD_DIR)/vvsock-client: $(O)vvsock-client.o
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) $^ -o $@ $(LDFLAGS) -pthread $(foreach LIB,$(LIBS_DAEMON),-l$(LIB))

# Console-client loadable module.  PIC objects (-fPIC) separate from
# the executable objects so the harness binary and the .so never share
# an object built for the other link model.  The bdf parser and the
# console-client headers (display.h/driver.h/bdf.h) come from the
# pinned Hurd tree, matching how virtio-net compiles libbpf.
$(O)virtio-gpu-console_pic.o: virtio-gpu-console.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -D_GNU_SOURCE -fPIC -I$(HURD_SRC)/console-client -c $< -o $@

$(O)virtio-gpu-dev_pic.o: virtio-gpu-dev.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -D_GNU_SOURCE -fPIC -c $< -o $@

$(O)bdf_pic.o: $(HURD_SRC)/console-client/bdf.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -D_GNU_SOURCE -fPIC -I$(HURD_SRC)/console-client -c $< -o $@

# PIC transport objects for the module link (same sources, -fPIC).
$(O)virtio-pci_pic.o: virtio-pci.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -D_GNU_SOURCE -fPIC -c $< -o $@

$(O)virtio-pci-modern_pic.o: virtio-pci-modern.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -D_GNU_SOURCE -fPIC -c $< -o $@

$(O)virtio-queue_pic.o: virtio-queue.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -D_GNU_SOURCE -fPIC -c $< -o $@

# Console module soname suffix must match the guest console binary's
# CONSOLE_SONAME_SUFFIX (".so.$(hurd-version)", hurd-version := 0.3
# hardcoded in the pinned Hurd config.make, deliberately decoupled
# from PACKAGE_VERSION).  Derive it from the toolchain build tree's
# generated config.make when present; fall back to the pinned 0.3.
HURD_VERSION_SUFFIX := $(shell sed -n 's/^hurd-version := //p' \
    $(abspath $(dir $(lastword $(MAKEFILE_LIST))))/../hurdkit-5/build/hurd-servers/config.make 2>/dev/null)
ifeq ($(HURD_VERSION_SUFFIX),)
HURD_VERSION_SUFFIX := 0.3
endif

# The version script hides every symbol except the framework entry
# point (driver_virtio_gpu_ops): the module links its own copies of
# the transport engine and BDF parser, and exporting them would let
# them interpose same-named symbols in the console process (e.g. the
# vga module's bdf_*).
$(VIRTIO_BUILD_DIR)/virtio-gpu-console.so: $(OBJSGPU_CONSOLE) virtio-gpu-console.map
	@mkdir -p $(dir $@)
	$(CC) -shared -Wl,-soname,virtio_gpu.so.$(HURD_VERSION_SUFFIX) \
	    -Wl,--version-script=virtio-gpu-console.map $(OBJSGPU_CONSOLE) -o $@ $(LDFLAGS) \
	    -pthread $(foreach LIB,$(LIBS_DAEMON),-l$(LIB))

# virtio-input console module (Phase 2): same PIC/version-script
# shape as the gpu module, soname virtio_input.so.<suffix>.
$(O)virtio-input-hurd_pic.o: virtio-input-hurd.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -D_GNU_SOURCE -fPIC -I$(HURD_SRC)/console-client -c $< -o $@

$(O)virtio-input-dev_pic.o: virtio-input-dev.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -D_GNU_SOURCE -fPIC -c $< -o $@

$(O)virtio-input-map_pic.o: virtio-input-map.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -D_GNU_SOURCE -fPIC -c $< -o $@

$(VIRTIO_BUILD_DIR)/virtio-input-console.so: $(OBJSINPUT_CONSOLE) virtio-input-console.map
	@mkdir -p $(dir $@)
	$(CC) -shared -Wl,-soname,virtio_input.so.$(HURD_VERSION_SUFFIX) \
	    -Wl,--version-script=virtio-input-console.map $(OBJSINPUT_CONSOLE) -o $@ $(LDFLAGS) \
	    -pthread $(foreach LIB,$(LIBS_DAEMON),-l$(LIB))

$(VIRTIO_BUILD_DIR)/vblk-client: $(O)vblk-client.o
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) $^ -o $@ $(LDFLAGS) $(foreach LIB,$(LIBS_CLIENT),-l$(LIB))

# vnet-client is a plain RPC client: file_name_lookup (hurduser),
# device_* (machuser), vm_deallocate (mach).
LIBS_VNET_CLIENT = hurduser machuser

$(VIRTIO_BUILD_DIR)/virtio-modern-test: $(O)virtio-modern-test.o \
    $(foreach obj,$(TRANSPORT),$(O)$(obj))
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) $^ -o $@ $(LDFLAGS) -pthread $(foreach LIB,$(LIBS_DAEMON),-l$(LIB))

$(VIRTIO_BUILD_DIR)/vnet-client: $(O)vnet-client.o
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) $^ -o $@ $(LDFLAGS) $(foreach LIB,$(LIBS_VNET_CLIENT),-l$(LIB))

$(VIRTIO_BUILD_DIR)/vser-client: $(O)vser-client.o
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) $^ -o $@ $(LDFLAGS) $(foreach LIB,$(LIBS_VNET_CLIENT),-l$(LIB))

# device.defs (subsystem 2800) carries device_open_new only under
# DEVICE_ENABLE_DEVICE_OPEN_NEW; with it, ds_device_open_new is
# generated and aliased in virtio-blk-serve.c, matching the
# gnumach/devnode/libmachdev precedent.
DEFS_CPPFLAGS = $(MIGCPPFLAGS) -DDEVICE_ENABLE_DEVICE_OPEN_NEW \
                -DHURD_SERVER=1 -DSERVERPREFIX=S_

$(O)device.sdefsi: $(DEVICE_DEFS) mig-mutate.h
	@mkdir -p $(dir $@)
	$(MIG_CPP) $(DEFS_CPPFLAGS) -MD -MF $@.d $< -o $@

$(O)deviceServer.c $(O)device_S.h: $(O)device.sdefsi
	@mkdir -p $(dir $@)
	$(MIG) $(MIGCOMFLAGS) -sheader $(O)device_S.h -server $(O)deviceServer.c \
	    -user /dev/null -header /dev/null $<

$(O)notify.sdefsi: $(HURD_INCLUDE)/mach/notify.defs
	@mkdir -p $(dir $@)
	$(MIG_CPP) $(MIGCPPFLAGS) -DHURD_SERVER=1 -DSERVERPREFIX=S_ -MD -MF $@.d \
	    $< -o $@

$(O)notifyServer.c $(O)notify_S.h: $(O)notify.sdefsi
	@mkdir -p $(dir $@)
	$(MIG) $(MIGCOMFLAGS) -sheader $(O)notify_S.h -server $(O)notifyServer.c \
	    -user /dev/null -header /dev/null $<

# The net server needs its own mutation file (different per-binary
# imports than blk's), so its defs pass mirrors the blk one with
# -imacros vnet-mutate.h and vnet-prefixed outputs.
MIGCPPFLAGS_NET = -I$(HURD_INCLUDE) -imacros vnet-mutate.h \
                  -DMACH_PAYLOAD_TO_PORT=ports_payload_get_name
DEFS_CPPFLAGS_NET = $(MIGCPPFLAGS_NET) -DDEVICE_ENABLE_DEVICE_OPEN_NEW \
                    -DHURD_SERVER=1 -DSERVERPREFIX=S_

$(O)vnet-device.sdefsi: $(DEVICE_DEFS) vnet-mutate.h
	@mkdir -p $(dir $@)
	$(MIG_CPP) $(DEFS_CPPFLAGS_NET) -MD -MF $@.d $< -o $@

$(O)vnetDeviceServer.c $(O)vnet-device_S.h: $(O)vnet-device.sdefsi
	@mkdir -p $(dir $@)
	$(MIG) $(MIGCOMFLAGS) -sheader $(O)vnet-device_S.h \
	    -server $(O)vnetDeviceServer.c -user /dev/null -header /dev/null $<

$(O)vnet-notify.sdefsi: $(HURD_INCLUDE)/mach/notify.defs
	@mkdir -p $(dir $@)
	$(MIG_CPP) $(DEFS_CPPFLAGS_NET) -MD -MF $@.d $< -o $@

$(O)vnetNotifyServer.c $(O)vnet-notify_S.h: $(O)vnet-notify.sdefsi
	@mkdir -p $(dir $@)
	$(MIG) $(MIGCOMFLAGS) -sheader $(O)vnet-notify_S.h \
	    -server $(O)vnetNotifyServer.c -user /dev/null -header /dev/null $<

# The serial server needs its own mutation file (different per-binary
# imports than blk/net), so its defs pass mirrors the net one with
# -imacros vser-mutate.h and vser-prefixed outputs.
MIGCPPFLAGS_SER = -I$(HURD_INCLUDE) -imacros vser-mutate.h \
                  -DMACH_PAYLOAD_TO_PORT=ports_payload_get_name
DEFS_CPPFLAGS_SER = $(MIGCPPFLAGS_SER) -DDEVICE_ENABLE_DEVICE_OPEN_NEW \
                    -DHURD_SERVER=1 -DSERVERPREFIX=S_

$(O)vser-device.sdefsi: $(DEVICE_DEFS) vser-mutate.h
	@mkdir -p $(dir $@)
	$(MIG_CPP) $(DEFS_CPPFLAGS_SER) -MD -MF $@.d $< -o $@

$(O)vserDeviceServer.c $(O)vser-device_S.h: $(O)vser-device.sdefsi
	@mkdir -p $(dir $@)
	$(MIG) $(MIGCOMFLAGS) -sheader $(O)vser-device_S.h \
	    -server $(O)vserDeviceServer.c -user /dev/null -header /dev/null $<

$(O)vser-notify.sdefsi: $(HURD_INCLUDE)/mach/notify.defs
	@mkdir -p $(dir $@)
	$(MIG_CPP) $(DEFS_CPPFLAGS_SER) -MD -MF $@.d $< -o $@

$(O)vserNotifyServer.c $(O)vser-notify_S.h: $(O)vser-notify.sdefsi
	@mkdir -p $(dir $@)
	$(MIG) $(MIGCOMFLAGS) -sheader $(O)vser-notify_S.h \
	    -server $(O)vserNotifyServer.c -user /dev/null -header /dev/null $<

# The async request side (subsystem 2800, device_request.defs) that
# term devio uses: same mutations/dealloc discipline as the device
# server.  Replies are sent with the device_reply user stubs
# generated from device_reply.defs (vserReplyServer-side client
# header); the server handlers live in virtio-serial-serve.c.
$(O)vser-device-request.sdefsi: $(HURD_INCLUDE)/device/device_request.defs vser-mutate.h
	@mkdir -p $(dir $@)
	$(MIG_CPP) $(DEFS_CPPFLAGS_SER) -MD -MF $@.d $< -o $@

$(O)vserDeviceRequestServer.c $(O)vser-device-request_S.h: $(O)vser-device-request.sdefsi
	@mkdir -p $(dir $@)
	$(MIG) $(MIGCOMFLAGS) -sheader $(O)vser-device-request_S.h \
	    -server $(O)vserDeviceRequestServer.c -user /dev/null -header /dev/null $<

$(O)vser-device-reply.sdefsi: $(HURD_INCLUDE)/device/device_reply.defs vser-mutate.h
	@mkdir -p $(dir $@)
	$(MIG_CPP) $(MIGCPPFLAGS_SER) -DHURD_SERVER=1 -DSERVERPREFIX=S_ \
	    -MD -MF $@.d $< -o $@
	@sed -i '/^userprefix/d' $@

$(O)vserDeviceReply.o: override CFLAGS += -I. -I$(HURD_SRC) $(O_INCLUDE)

$(O)vserDeviceReply.c $(O)vser-device-reply_S.h: $(O)vser-device-reply.sdefsi
	@mkdir -p $(dir $@)
	$(MIG) $(MIGCOMFLAGS) -header $(O)vser-device-reply_S.h \
	    -server /dev/null -user $(O)vserDeviceReply.c \
	    -sheader /dev/null $<

# A legacy-only translator build generates its device server from a
# filtered copy of the current defs.  The filter removes only the two
# trailing MSI-X routine declarations; all preceding routine order and
# subsystem IDs therefore stay identical to the pre-MSI-X contract.
device-legacy.defs: $(HURD_INCLUDE)/device/device.defs
	@mkdir -p $(dir $@)
	sed -e '/^routine device_intr_alloc_msi(/,/);$$/d' \
	    -e '/^routine device_intr_release_msi(/,/);$$/d' $< > $@.tmp
	@if grep -Eq '^routine device_intr_(alloc|release)_msi\(' $@.tmp; then \
	    echo "virtio: legacy device.defs filter left an MSI-X routine" >&2; \
	    rm -f $@.tmp; exit 1; \
	fi
	@_want=$$(grep -c '^routine ' $<); _want=$$((_want - 2)); \
	 _got=$$(grep -c '^routine ' $@.tmp); \
	 if [ "$$_got" != "$$_want" ]; then \
	    echo "virtio: legacy device.defs filter kept $$_got routines, want $$_want" >&2; \
	    rm -f $@.tmp; exit 1; \
	 fi
	mv $@.tmp $@

# Every local object uses the selected build directory.  The pattern
# rule creates it so a clean legacy build does not need a manual mkdir.
# Generated servers are spelled out first so the legacy build compiles
# legacy/deviceServer.c rather than a same-named default-layout file.
$(O)deviceServer.o: $(O)deviceServer.c $(O)device_S.h
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -D_GNU_SOURCE -c $< -o $@
$(O)notifyServer.o: $(O)notifyServer.c $(O)notify_S.h
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -D_GNU_SOURCE -c $< -o $@
$(O)vnetDeviceServer.o: $(O)vnetDeviceServer.c $(O)vnet-device_S.h
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -D_GNU_SOURCE -c $< -o $@
$(O)vnetNotifyServer.o: $(O)vnetNotifyServer.c $(O)vnet-notify_S.h
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -D_GNU_SOURCE -c $< -o $@
$(O)%.o: %.c $(wildcard virtio*.h)
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -D_GNU_SOURCE -c $< -o $@

# The MIG stubs include "vnet-device_S.h"/"vnet-notify_S.h" (generated
# here) and libports/ports.h + libports/mig-decls.h (not installed in
# the prefix; they live in the pinned Hurd source tree).  The _S.h
# headers carry the same imports, so virtio-net-serve.o needs the paths
# too.  All net objects include <bpf_impl.h> through virtio-net.h, from
# the pinned tree's libbpf directory.
$(O)vnetDeviceServer.o $(O)vnetNotifyServer.o $(O)virtio-net-serve.o: \
    override CFLAGS += -I. -I$(HURD_SRC) $(O_INCLUDE)
$(O)virtio-net.o $(O)virtio-net-dev.o $(O)virtio-net-buf.o $(O)virtio-net-hurd.o \
$(O)virtio-net-serve.o $(O)vnetDeviceServer.o $(O)vnetNotifyServer.o: \
    override CFLAGS += -I$(HURD_SRC)/libbpf
$(O)vnetDeviceServer.o $(O)vnetNotifyServer.o $(O)virtio-net-serve.o: \
    virtio-net-serve.h
$(O)virtio-net-serve.o: $(O)vnet-device_S.h $(O)vnet-notify_S.h
$(O)vserDeviceServer.o $(O)vserDeviceRequestServer.o \
$(O)vserNotifyServer.o $(O)virtio-serial-serve.o: virtio-serial-serve.h
$(O)virtio-serial-serve.o: $(O)vser-device_S.h $(O)vser-notify_S.h \
    $(O)vser-device-request_S.h $(O)vser-device-reply_S.h
$(O)vserDeviceServer.o $(O)vserDeviceRequestServer.o \
$(O)vserNotifyServer.o $(O)virtio-serial-serve.o: \
    override CFLAGS += -I. -I$(HURD_SRC) $(O_INCLUDE)

# Every object that reads the Hurd source tree checks for it first, so
# a wrong HURD_SRC fails with a message that names the variable instead
# of a missing-header error from a generated MIG stub.
HURD_SRC_OBJS = $(O)deviceServer.o $(O)notifyServer.o $(O)virtio-blk-serve.o \
    $(O)virtio-serve.o $(O)vnetDeviceServer.o $(O)vnetNotifyServer.o \
    $(O)virtio-net.o $(O)virtio-net-dev.o $(O)virtio-net-buf.o \
    $(O)virtio-net-hurd.o $(O)virtio-net-serve.o $(O)bpf_impl.o $(O)queue.o \
    $(O)vserDeviceServer.o $(O)vserDeviceRequestServer.o \
    $(O)vserNotifyServer.o $(O)virtio-serial-serve.o
$(HURD_SRC_OBJS): | check-hurd-src
check-hurd-src:
	@test -f '$(HURD_SRC)/libports/mig-decls.h' || { \
	    echo "virtio: HURD_SRC=$(HURD_SRC) is not a Hurd source tree" \
	        "(no libports/mig-decls.h)." >&2; \
	    echo "virtio: set HURD_SRC to the pinned tree, e.g." \
	        "make HURD_SRC=/path/to/hurdkit/3p/hurd" >&2; \
	    exit 1; }

# libbpf compiled from the pinned Hurd tree into local objects, so the
# shared 3p checkout is not polluted with build products.  Prefixed by
# $(O) like every other object: the two build modes pass different
# CFLAGS (-DVIRTIO_MSIX), and a shared bpf_impl.o/queue.o would be
# reused across modes, mixing objects the layout split exists to avoid.
$(O)bpf_impl.o: $(HURD_SRC)/libbpf/bpf_impl.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -D_GNU_SOURCE -I$(HURD_SRC)/libbpf -c $< -o $@

$(O)queue.o: $(HURD_SRC)/libbpf/queue.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -D_GNU_SOURCE -I$(HURD_SRC)/libbpf -c $< -o $@

# The MIG stubs include "device_S.h"/"notify_S.h" (generated here) and
# libports/ports.h + libports/mig-decls.h (not installed in the prefix;
# they live in the pinned Hurd source tree).  The _S.h headers carry the
# same imports, so virtio-blk-serve.o needs the paths too.
# These are correctness include paths, not tunable flags, so they are
# marked override: a command-line CFLAGS (e.g. the toolchain's
# `CFLAGS="$(CFLAGS)"' pass-through) must not drop them.
$(O)deviceServer.o $(O)notifyServer.o $(O)virtio-blk-serve.o: virtio-blk-serve.h
$(O)deviceServer.o $(O)notifyServer.o $(O)virtio-blk-serve.o $(O)virtio-serve.o: \
    override CFLAGS += -I. -I$(HURD_SRC) $(O_INCLUDE)
$(O)virtio-blk-serve.o: $(O)device_S.h $(O)notify_S.h
$(O)virtio-serve.o: virtio-serve.h

# Objects depend on the Makefile itself plus a mode stamp: toggling
# VIRTIO_MSIX changes CFLAGS for every object, but make cannot see
# that, so without this a mode switch silently reuses the other mode's
# objects.  The stamp is rewritten only when its content changes, so
# same-mode rebuilds stay incremental.
$(O).mode-stamp: Makefile
	@mkdir -p $(dir $@)
	@echo '$(VIRTIO_MSIX)' > $@.tmp
	@if ! cmp -s $@.tmp $@ 2>/dev/null; then mv $@.tmp $@; else rm -f $@.tmp; fi
$(OBJS9P) $(OBJSBAL) $(OBJSBLK) $(OBJSBLK_STATIC_EXTRA) $(OBJSNET) $(OBJSER) $(OBJSVSOCK) \
    $(O)bpf_impl.o $(O)queue.o: $(O).mode-stamp

clean:
	rm -f $(OBJS9P) $(OBJSBAL) $(OBJSBLK) $(OBJSBLK_STATIC_EXTRA) \
	    $(OBJSNET) $(OBJSER) virtio-pool.o virtio-9p \
	    virtio-balloon virtio-blk vblk-client vblk-client.o virtio-net \
	    vnet-client vnet-client.o legacy/vblk-client legacy/vnet-client \
	    virtio-serial vser-client vser-client.o \
	    virtio-vsock vvsock-client vvsock-client.o \
	    legacy/virtio-serial legacy/vser-client \
	    legacy/virtio-vsock legacy/vvsock-client \
	    device.sdefsi* deviceServer.c device_S.h notify.sdefsi* \
	    notifyServer.c notify_S.h vnet-device.sdefsi* vnetDeviceServer.c \
	    vnet-device_S.h vnet-notify.sdefsi* vnetNotifyServer.c \
	    vnet-notify_S.h vser-device.sdefsi* vserDeviceServer.c \
	    vser-device_S.h vser-notify.sdefsi* vserNotifyServer.c \
	    vser-notify_S.h .mode-stamp bpf_impl.o queue.o
	rm -rf legacy device-legacy.defs

.PHONY: clean all check-hurd-src
