# SPDX-License-Identifier: MIT
#-------------------------------------------------------------------------------
# Out-of-tree build of the netbridge kernel host and its nbctl client.
#
#   make                                      # module against the running kernel
#   make KDIR=/path/to/linux/build            # module against another tree
#   make ARCH=arm CROSS_COMPILE=arm-linux-gnueabi- KDIR=/path/to/build
#   make nbctl CC=arm-linux-gnueabi-gcc       # the client for the target
#   make install DESTDIR=/host                # module and client
#
# KDIR (or KERNEL_DIR) is the only absolute path a build needs, and it is never
# written into this file: a prepared kernel tree is named on the command line or in
# the environment, which is exactly what Buildroot does for a kernel package.
#-------------------------------------------------------------------------------

obj-m := netbridge.o
netbridge-objs := nb_codec.o nb_link.o nb_net.o nb_genl.o

# The engine is shared and the bindings are not, so each one joins the module only when
# the kernel it is built against carries that bus. A board wired for SPI therefore needs no
# serial-dev controller at all, and one wired for the UART needs no SPI target support. The
# target side of SPI, including the spi_target_abort() the teardown needs, is built under
# CONFIG_SPI_SLAVE, not CONFIG_SPI.
#
# Each test also names the binding to the compiler, which is what netbridge.h keys its
# prototypes on: the object list and the declarations cannot then disagree, as they would
# with an IS_ENABLED() guard once the bus is a module option or CONFIG_ is passed on the
# command line. A bus built as a module is deliberately left out, because netbridge can be
# loaded before the bus that registers its devices.
ifeq ($(CONFIG_SERIAL_DEV_BUS),y)
netbridge-objs += nb_serdev.o
ccflags-y += -DNB_UART_BINDING
endif

ifeq ($(CONFIG_SPI_SLAVE),y)
netbridge-objs += nb_spi.o
ccflags-y += -DNB_SPI_BINDING
endif

# The wire contract lives with the protocol definitions the firmware and the
# userspace host share, so the module reads the same header instead of a copy.
ccflags-y += -I$(src)/../../proto/netlink

ifdef KERNEL_DIR
KDIR := $(KERNEL_DIR)
endif
KDIR ?= /lib/modules/$(shell uname -r)/build

INSTALL ?= install
DESTDIR ?=
NBCTL ?= nbctl

.PHONY: all modules nbctl install install-modules install-nbctl clean

all: modules

modules:
	$(MAKE) -C $(KDIR) M=$(CURDIR) modules

# nbctl talks generic netlink through plain sockets, so the C library is all it
# needs; nothing here links against libnl or libmnl. It still reads the wire header
# for the statistics structure, hence the same include the module is given.
nbctl: nbctl.c
	$(CC) $(CFLAGS) -std=gnu11 -Wall -Wextra -O2 -I$(CURDIR)/../../proto/netlink -o $@ $<

install-modules: modules
	$(MAKE) -C $(KDIR) M=$(CURDIR) INSTALL_MOD_PATH=$(DESTDIR) modules_install

install-nbctl: nbctl
	$(INSTALL) -D -m 0755 $(NBCTL) $(DESTDIR)/usr/bin/$(NBCTL)

install: install-modules install-nbctl

clean:
	$(MAKE) -C $(KDIR) M=$(CURDIR) clean
	rm -f $(NBCTL)
