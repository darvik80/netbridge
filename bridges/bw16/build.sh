#!/usr/bin/env bash
# Builds the BW16 netlink peer into the AmebaD SDK image set.
#
# Environment:
#   BW16_TRANSPORT   spi (SPI1 master, default) or uart (UART3, PB_1/PB_2)
#   AMEBA_SDK        path to the ameba-rtos-d checkout (default: ~/ameba/sdk)
#   AMEBA_TOOLCHAIN  path to the asdk-10.3.1 x86_64 Linux toolchain
#                    (default: ~/ameba/tc/asdk-10.3.1/linux/newlib)
#
# Run inside WSL/Linux: bash bridges/bw16/build.sh
set -euo pipefail

HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
REPO=$(cd "$HERE/../.." && pwd)
SDK=${AMEBA_SDK:-"$HOME/ameba/sdk"}
TC=${AMEBA_TOOLCHAIN:-"$HOME/ameba/tc/asdk-10.3.1/linux/newlib"}
TRANSPORT=${BW16_TRANSPORT:-spi}

case "$TRANSPORT" in
    spi) LINK_SRC=bw16_spi.cpp; LINK_DEFINE=1 ;;
    uart) LINK_SRC=bw16_uart.cpp; LINK_DEFINE=0 ;;
    *) echo "BW16_TRANSPORT must be spi or uart" >&2; exit 1 ;;
esac

APP=$SDK/project/realtek_amebaD_va0_example/src/src_hp
PROJ=$SDK/project/realtek_amebaD_va0_example/GCC-RELEASE/project_hp
LPROJ=$SDK/project/realtek_amebaD_va0_example/GCC-RELEASE/project_lp
OUT=$HERE/out

fail() { echo "$*" >&2; exit 1; }

[ -d "$SDK/project/realtek_amebaD_va0_example" ] || \
    fail "AmebaD SDK not found at $SDK; set AMEBA_SDK"
[ -x "$TC/bin/arm-none-eabi-gcc" ] || \
    fail "toolchain not found at $TC; set AMEBA_TOOLCHAIN"

mkdir -p "$OUT"
cp "$REPO"/proto/netlink/net_link_proto.h \
   "$REPO"/proto/netlink/net_link_codec.h \
   "$REPO"/proto/netlink/net_link_codec.cpp \
   "$HERE"/app/bw16_$TRANSPORT.h "$HERE"/app/bw16_$TRANSPORT.cpp \
   "$HERE"/app/bw16_wifi.h "$HERE"/app/bw16_wifi.cpp \
   "$HERE"/app/bw16_link.h "$HERE"/app/bw16_link.cpp \
   "$APP"/

cat > "$APP/Makefile" <<EOF
include \$(MAKE_INCLUDE_GEN)

.PHONY: all clean

DIR = \$(SRCDIR)

MODULE_IFLAGS = -I\$(DIR)./ -DBW16_TRANSPORT_SPI=$LINK_DEFINE -std=gnu++14
vpath %.c \$(DIR)
vpath %.cpp \$(DIR)

CSRC   = \$(DIR)/main.c
CXXSRC = \$(DIR)/$LINK_SRC \$(DIR)/bw16_wifi.cpp \$(DIR)/bw16_link.cpp \$(DIR)/net_link_codec.cpp

OBJS = \$(patsubst %.c,%.o,\$(notdir \$(CSRC))) \$(patsubst %.cpp,%.o,\$(notdir \$(CXXSRC)))

all: CLEAN_OBJS CORE_TARGETS COPY_RAM_OBJS

CORE_TARGETS: \$(OBJS)

clean: CLEAN_OBJS
	\$(REMOVE) *.o
	\$(REMOVE) *.i
	\$(REMOVE) *.s
	\$(REMOVE) *.d

-include \$(DEPS)
EOF

# main() runs before the scheduler starts; start the link task there.
python3 - "$APP/main.c" <<'PY'
import io
import sys

path = sys.argv[1]
src = io.open(path, encoding="utf-8").read()
if "bw16_app_start" not in src:
    if "vTaskStartScheduler();" not in src:
        raise SystemExit("main.c: vTaskStartScheduler() not found")
    src = src.replace(
        "vTaskStartScheduler();", "bw16_app_start();\n\tvTaskStartScheduler();", 1)
    src = src.replace(
        '#include "main.h"', '#include "main.h"\n\nextern void bw16_app_start(void);', 1)
    io.open(path, "w", encoding="utf-8").write(src)
    print("main.c: bw16_app_start wired in")
PY

# Dependency files from an earlier build at another absolute path list that
# path as a prerequisite and break make when the SDK tree is relocated (for
# example when a Docker container mounts it at /ameba/sdk).
find "$PROJ/asdk" "$LPROJ/asdk" -name '*.d' -delete

# KM0 (project_lp) first: project_hp's image2 step merges the KM4 image with
# the KM0 image into km0_km4_image2.bin.
make -C "$LPROJ" all ASDK_TOOLCHAIN="$TC" ASDK_TOOLCHAIN_R="$TC"
make -C "$PROJ" all ASDK_TOOLCHAIN="$TC" ASDK_TOOLCHAIN_R="$TC"

cp "$LPROJ/asdk/image/km0_boot_all.bin" "$OUT/"
cp "$PROJ/asdk/image/km4_boot_all.bin" "$OUT/"
cp "$PROJ/asdk/image/km0_km4_image2.bin" "$OUT/"

TOOL=$SDK/tools/AmebaD/Image_Tool
if [ -d "$TOOL" ]; then
    mkdir -p "$OUT/Image_Tool"
    cp -r "$TOOL"/. "$OUT/Image_Tool/"
fi

echo
echo "Artifacts in $OUT:"
ls -1 "$OUT"
