#!/usr/bin/env bash
# Builds the BW16 netlink peer into the AmebaD SDK image set.
#
# Environment:
#   BW16_TRANSPORT      spi (SPI1 master, default) or uart (UART3, PB_1/PB_2)
#   BW16_SPI_CLOCK_HZ   SPI SCK Hz when TRANSPORT=spi (default 5000000; must
#                       match host CONFIG_NETBRIDGE_SPI_CLOCK_HZ)
#   AMEBA_SDK           path to the ameba-rtos-d checkout (default: ~/ameba/sdk)
#   AMEBA_TOOLCHAIN     path to the asdk-10.3.1 x86_64 Linux toolchain
#                       (default: ~/ameba/tc/asdk-10.3.1/linux/newlib)
#
# Run inside WSL/Linux: bash bridges/bw16/build.sh
set -euo pipefail

HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
REPO=$(cd "$HERE/../.." && pwd)
SDK=${AMEBA_SDK:-"$HOME/ameba/sdk"}
TC=${AMEBA_TOOLCHAIN:-"$HOME/ameba/tc/asdk-10.3.1/linux/newlib"}
TRANSPORT=${BW16_TRANSPORT:-spi}
SPI_HZ=${BW16_SPI_CLOCK_HZ:-5000000}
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
   "$REPO"/proto/netlink/net_link_config.h \
   "$HERE"/app/bw16_$TRANSPORT.h "$HERE"/app/bw16_$TRANSPORT.cpp \
   "$HERE"/app/bw16_wifi.h "$HERE"/app/bw16_wifi.cpp \
   "$HERE"/app/bw16_ble.h "$HERE"/app/bw16_ble.cpp \
   "$HERE"/app/bw16_link.h "$HERE"/app/bw16_link.cpp \
   "$HERE"/app/bw16_log.h \
   "$APP"/

# Enable Ameba BT stack (amebad_bsp + btgap.a). Make reads asdk/config/.config;
# C code reads platform_autoconf.h. Enable BT_EN/BT in both. Keep
# CONFIG_BT_PERIPHERAL only in the header so APIs are available without
# linking the stock ble_peripheral example (conflicts with bw16_ble).
CONF="$SDK/project/realtek_amebaD_va0_example/inc/inc_hp/platform_autoconf.h"
MENUCFG="$SDK/project/realtek_amebaD_va0_example/GCC-RELEASE/project_hp/asdk/config/.config"
python3 - "$CONF" "$MENUCFG" <<'PY'
import io, re, sys

conf, menucfg = sys.argv[1], sys.argv[2]

src = io.open(conf, encoding="utf-8").read()
def force_h(name, on=True):
    global src
    pat = rf"#undef\s+{name}\b|#define\s+{name}\b.*"
    repl = f"#define {name} 1" if on else f"#undef  {name}"
    src2, n = re.subn(pat, repl, src, count=1)
    if n:
        src = src2
    elif on and f"#define {name}" not in src:
        src = src.replace("#endif", f"#define {name} 1\n#endif", 1)
force_h("CONFIG_BT_EN", True)
force_h("CONFIG_BT", True)
force_h("CONFIG_BT_PERIPHERAL", True)
io.open(conf, "w", encoding="utf-8").write(src)
print("platform_autoconf.h: CONFIG_BT / CONFIG_BT_EN / CONFIG_BT_PERIPHERAL enabled")

mc = io.open(menucfg, encoding="utf-8").read()
def force_mk(name, on=True):
    global mc
    # menuconfig lines: CONFIG_FOO=y  or  # CONFIG_FOO is not set
    pat = rf"(?m)^(?:#\s*{name}\s+is not set|{name}=.*)$"
    repl = f"{name}=y" if on else f"# {name} is not set"
    mc2, n = re.subn(pat, repl, mc, count=1)
    if n:
        mc = mc2
    elif on:
        mc += f"\n{name}=y\n"
force_mk("CONFIG_BT_EN", True)
force_mk("CONFIG_BT", True)
# Do NOT enable CONFIG_BT_PERIPHERAL in .config — skips example app_task.
force_mk("CONFIG_BT_PERIPHERAL", False)
io.open(menucfg, "w", encoding="utf-8").write(mc)
print(".config: CONFIG_BT_EN=y CONFIG_BT=y (peripheral example off)")
PY

cat > "$APP/Makefile" <<EOF
include \$(MAKE_INCLUDE_GEN)

.PHONY: all clean

DIR = \$(SRCDIR)

MODULE_IFLAGS = -I\$(DIR)./ -DBW16_TRANSPORT_SPI=$LINK_DEFINE -DNETLINK_SPI_CLOCK_HZ=$SPI_HZ -std=gnu++14
vpath %.c \$(DIR)
vpath %.cpp \$(DIR)

CSRC   = \$(DIR)/main.c
CXXSRC = \$(DIR)/$LINK_SRC \$(DIR)/bw16_wifi.cpp \$(DIR)/bw16_ble.cpp \$(DIR)/bw16_link.cpp \$(DIR)/net_link_codec.cpp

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

# Force-rebuild FW config + BT BSP after CONFIG_BT_EN flips; otherwise stale
# objects omit ftl_phy_page_* / btgap wiring from a pre-BLE build.
rm -f "$PROJ/asdk/build/ram/rtl8721dhp_intfcfg.o" \
      "$PROJ/asdk/make/target/fwlib"/rtl8721dhp_intfcfg.o \
      "$PROJ/asdk/make/rtl_bluetooth/amebad_bsp"/*.o 2>/dev/null || true
find "$PROJ/asdk/make/rtl_bluetooth" -name '*.a' -delete 2>/dev/null || true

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
