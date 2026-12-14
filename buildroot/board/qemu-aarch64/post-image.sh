#!/bin/sh
# Generate start-qemu.sh next to the images. The second PL011 (ttyAMA1 in the
# guest) is a unix socket, so a peer - the real bridge, or a test harness - can
# attach without a physical UART. Override the socket path with
# NETBRIDGE_LINK_SOCK when running the script.
set -eu

OUT="${BINARIES_DIR:?BINARIES_DIR is not set}"

cat > "${OUT}/start-qemu.sh" <<'EOF'
#!/bin/sh
cd "$(dirname "$0")"
exec qemu-system-aarch64 -M virt -cpu cortex-a53 -nographic -smp 1 \
	-kernel Image \
	-append "rootwait root=/dev/vda rw console=ttyAMA0" \
	-netdev user,id=eth0 -device virtio-net-device,netdev=eth0 \
	-drive file=rootfs.ext4,if=none,format=raw,id=hd0 \
	-device virtio-blk-device,drive=hd0 \
	-chardev socket,id=nblink,path="${NETBRIDGE_LINK_SOCK:-/tmp/netbridge-link.sock}",server=on,wait=off \
	-serial chardev:nblink "$@"
EOF

chmod +x "${OUT}/start-qemu.sh"
