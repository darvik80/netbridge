################################################################################
#
# netbridge-kmod
#
################################################################################

NETBRIDGE_KMOD_VERSION = 0.2.0
NETBRIDGE_KMOD_SITE = $(BR2_EXTERNAL_NETBRIDGE_PATH)/..
NETBRIDGE_KMOD_SITE_METHOD = local
# The site is the whole repository; keep build trees and tool caches out of
# the copy so a local output/ directory can never be rsynced into itself.
NETBRIDGE_KMOD_OVERRIDE_SRCDIR_RSYNC_EXCLUSIONS = \
	--exclude=/.git \
	--exclude=/.idea \
	--exclude=/.cache \
	--exclude=/.toolchains \
	--exclude=/build \
	--exclude=/out \
	--exclude=/output \
	--exclude=/buildroot/output \
	--exclude='/cmake-build-*'
NETBRIDGE_KMOD_LICENSE = MIT
NETBRIDGE_KMOD_LICENSE_FILES = LICENSE

# The module and its client live in one directory; the kernel-module infrastructure
# builds the .ko inside the kernel tree and this package builds nbctl by itself.
NETBRIDGE_KMOD_MODULE_SUBDIRS = hosts/linux-kmod

define NETBRIDGE_KMOD_BUILD_CMDS
	$(TARGET_MAKE_ENV) $(MAKE) $(TARGET_CONFIGURE_OPTS) -C $(@D)/hosts/linux-kmod nbctl
endef

define NETBRIDGE_KMOD_INSTALL_TARGET_CMDS
	$(INSTALL) -D -m 0755 $(@D)/hosts/linux-kmod/nbctl $(TARGET_DIR)/usr/bin/nbctl
endef

# The interface is bound to a serdev slave described in the device tree, which only
# exists when the UART core registers its port as a serdev controller.
NETBRIDGE_KMOD_LINUX_CONFIG_FIXUPS = \
	$(call KCONFIG_ENABLE_OPT,CONFIG_SERIAL_DEV_BUS) \
	$(call KCONFIG_ENABLE_OPT,CONFIG_SERIAL_DEV_CTRL_TTYPORT)

$(eval $(kernel-module))
$(eval $(generic-package))
