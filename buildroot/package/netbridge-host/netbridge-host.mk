################################################################################
#
# netbridge-host
#
################################################################################

NETBRIDGE_HOST_VERSION = 0.2.0
NETBRIDGE_HOST_SITE = $(BR2_EXTERNAL_NETBRIDGE_PATH)/..
NETBRIDGE_HOST_SITE_METHOD = local
# The site is the whole repository; keep build trees and tool caches out of
# the copy so a local output/ directory can never be rsynced into itself.
NETBRIDGE_HOST_OVERRIDE_SRCDIR_RSYNC_EXCLUSIONS = \
	--exclude=/.git \
	--exclude=/.idea \
	--exclude=/.cache \
	--exclude=/.toolchains \
	--exclude=/build \
	--exclude=/out \
	--exclude=/output \
	--exclude=/buildroot/output \
	--exclude='/cmake-build-*'
NETBRIDGE_HOST_LICENSE = MIT
NETBRIDGE_HOST_LICENSE_FILES = LICENSE
NETBRIDGE_HOST_CONF_OPTS = \
	-DNETBRIDGE_BUILD_LINKD=ON \
	-DNETBRIDGE_BUILD_TESTS=OFF

$(eval $(cmake-package))
