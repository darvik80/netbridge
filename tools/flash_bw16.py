"""Flash BW16 (RTL8720DN) over UART using the vendor download protocol.

Mirrors ImageTool's sequence, verified against the vendor tool's IL:
  ROM at 1.5M -> 1K XMODEM (additive checksum) uploads the RAM flashloader,
  the ROM jumps into it on EOT -> flashloader at its own 115200 -> status
  init (0x26), erase (0x17, 24-bit offset + 16-bit sector count), 1K XMODEM
  image writes (0x07 trigger), per-image checksum verify, then reset.

CLI: python flash_bw16.py [COM9]
"""
import sys, os, time
import serial

SOH = 0x01
STX = 0x02
EOT = 0x04
ACK = 0x06
NAK = 0x15
CMD_ERASE = 0x17
CMD_STATUS = 0x26
CMD_XMD = 0x07
CMD_CHECKSUM = 0x27
BAUDSET = 0x05
BAUDCHK = 0x07
BAUD = 1500000
BAUD_IDX = 24
FLASHLOADER_ADDR = 0x00082000
SECTOR = 0x1000

HERE = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.dirname(HERE)
DEFAULT_IMAGES_DIR = os.path.join(REPO_ROOT, "bridges", "bw16", "out")
IMAGE_LAYOUT = (
    ("km0_boot_all.bin", 0x08000000),
    ("km4_boot_all.bin", 0x08004000),
    ("km0_km4_image2.bin", 0x08006000),
)


def log(msg):
    print(msg, flush=True)


def open_serial(port, baud):
    s = serial.Serial()
    s.port = port
    s.baudrate = baud
    s.timeout = 0.05
    s.dtr = False
    s.rts = False
    s.open()
    return s


def read_some(s, timeout):
    end = time.time() + timeout
    out = bytearray()
    while time.time() < end:
        chunk = s.read(256)
        if chunk:
            out.extend(chunk)
    return out


def wait_ack(s, timeout, label=""):
    # NAK from the ROM/flashloader means "busy", not "rejected": the ACK for an
    # erase command arrives only after the physical erase completes.
    end = time.time() + timeout
    seen = bytearray()
    t0 = time.time()
    next_note = 20.0
    while time.time() < end:
        chunk = s.read(64)
        if chunk:
            for b in chunk:
                seen.append(b)
                if b == ACK:
                    return True
        el = time.time() - t0
        if el > next_note:
            log("    still waiting (%ds) %s" % (int(el), label))
            next_note += 20.0
    log("    no ACK %s, saw %s" % (label, seen[:16].hex(" ") or "nothing"))
    return False


def enter_rom(port):
    s = open_serial(port, 115200)
    s.dtr = False
    s.rts = True
    time.sleep(0.05)
    s.dtr = True
    s.rts = False
    time.sleep(0.05)
    s.dtr = False
    boot = read_some(s, 1.5)
    log("boot banner: %d bytes, FlashDownloadStart=%s, NAKs=%d" %
        (len(boot), b"Flash Download Start" in bytes(boot), boot.count(NAK)))
    if b"Flash Download Start" not in bytes(boot):
        s.close()
        return None
    return s


def switch_baud(s, port):
    """ROM handshake: [0x05, idx] -> ACK, reopen, 0x07 -> ACK.

    Returns (handle, mode): 'switched' | 'unchanged' (device kept the old
    rate) | 'broken' (acked 0x05 but not 0x07; the port is unusable).
    """
    read_some(s, 0.05)
    s.write(bytes([BAUDSET]))
    s.flush()
    time.sleep(0.002)
    s.write(bytes([BAUD_IDX]))
    s.flush()
    if not wait_ack(s, 3.0, "baudset"):
        return s, "unchanged"
    s.close()
    time.sleep(0.02)
    s = open_serial(port, BAUD)
    time.sleep(0.02)
    read_some(s, 0.02)
    s.write(bytes([BAUDCHK]))
    s.flush()
    if not wait_ack(s, 2.0, "baudchk"):
        return s, "broken"
    return s, "switched"


def flash_cmd(s, cmd, data=b"", timeout=5.0):
    read_some(s, 0.05)
    s.write(bytes([cmd]) + data)
    s.flush()
    return wait_ack(s, timeout, "cmd 0x%02X" % cmd)


def xmodem_write(s, addr, data, label, trigger):
    # The flashloader arms its XMODEM receiver only on 0x07; the ROM is always
    # armed. Frames are 1K STX with a 4-byte address and an additive checksum
    # (ImageTool clears its crc flag for downloads).
    if trigger and not flash_cmd(s, CMD_XMD, timeout=5.0):
        log("  %s: xmodem trigger not acked" % label)
        return False
    off = 0
    seq = 1
    sent = 0
    t0 = time.time()
    total = (len(data) + 1023) // 1024
    while off < len(data):
        chunk = data[off:off + 1024]
        pkt = bytearray([STX, seq & 0xFF, (~seq) & 0xFF])
        cur = addr + off
        pkt += bytes([cur & 0xFF, (cur >> 8) & 0xFF, (cur >> 16) & 0xFF, (cur >> 24) & 0xFF])
        pkt += chunk + b"\x1A" * (1024 - len(chunk))
        pkt.append(sum(pkt[3:]) & 0xFF)
        ok = False
        for _ in range(6):
            s.write(pkt)
            s.flush()
            if wait_ack(s, 2.0, "%s pkt %d" % (label, seq)):
                ok = True
                break
        if not ok:
            log("  %s: packet %d not acked" % (label, seq))
            return False
        sent += 1
        seq = (seq + 1) & 0xFF
        off += 1024
        if sent % 64 == 0 or off >= len(data):
            el = time.time() - t0
            log("  %s: %d/%d packets (%.1f KB/s)" % (label, sent, total, off / el / 1024))
    s.write(bytes([EOT]))
    s.flush()
    if not wait_ack(s, 3.0, "eot %s" % label):
        log("  %s: EOT not acked" % label)
        return False
    return True


def erase_flash(s, addr, sectors, timeout=900.0):
    # ImageTool frame: 24-bit flash offset + 16-bit sector count (6 bytes).
    data = bytes([addr & 0xFF, (addr >> 8) & 0xFF, (addr >> 16) & 0xFF,
                  sectors & 0xFF, (sectors >> 8) & 0xFF])
    log("erasing %d sectors at 0x%08X" % (sectors, addr))
    read_some(s, 0.05)
    t0 = time.time()
    s.write(bytes([CMD_ERASE]) + data)
    s.flush()
    ok = wait_ack(s, timeout, "erase 0x%08X+%d" % (addr, sectors))
    log("  erase acked=%s in %.1fs" % (ok, time.time() - t0))
    return ok


def floader_checksum(s, addr, length, timeout=10.0):
    cmd = bytes([CMD_CHECKSUM, addr & 0xFF, (addr >> 8) & 0xFF, (addr >> 16) & 0xFF,
                 length & 0xFF, (length >> 8) & 0xFF, (length >> 16) & 0xFF])
    read_some(s, 0.05)
    s.write(cmd)
    s.flush()
    end = time.time() + timeout
    buf = bytearray()
    while time.time() < end:
        chunk = s.read(32)
        if chunk:
            buf.extend(chunk)
            i = buf.find(bytes([CMD_CHECKSUM]))
            if i >= 0 and len(buf) >= i + 5:
                return int.from_bytes(buf[i + 1:i + 5], "little")
    log("  checksum: no reply, saw %s" % (buf[:16].hex(" ") or "nothing"))
    return None


def calc_checksum(data):
    total = 0
    words = len(data) // 4
    for i in range(0, words * 4, 4):
        total = (total + int.from_bytes(data[i:i + 4], "little")) & 0xFFFFFFFF
    for i in range(len(data) % 4):
        total = (total + (data[words * 4 + i] << ((i * 8) & 31))) & 0xFFFFFFFF
    return total


def boot_reset(port):
    # BOOT stays high (DTR off): pulsing RTS alone resets into flash boot.
    s = open_serial(port, 115200)
    s.dtr = False
    s.rts = True
    time.sleep(0.05)
    s.rts = False
    return s


def main():
    args = sys.argv[1:]
    port = "COM9"
    images_dir = DEFAULT_IMAGES_DIR
    i = 0
    while i < len(args):
        if args[i] == "--images" and i + 1 < len(args):
            images_dir = args[i + 1]
            i += 2
        else:
            port = args[i]
            i += 1

    flashloader_path = os.path.join(images_dir, "Image_Tool", "imgtool_flashloader_amebad.bin")
    images_layout = [(os.path.join(images_dir, name), addr) for name, addr in IMAGE_LAYOUT]
    for path, _ in images_layout:
        if not os.path.exists(path):
            log("missing image: " + path)
            return 1
    if not os.path.exists(flashloader_path):
        log("missing flashloader: " + flashloader_path)
        return 1
    with open(flashloader_path, "rb") as f:
        flashloader = f.read()
    images = []
    for path, addr in images_layout:
        with open(path, "rb") as f:
            images.append((os.path.basename(path), addr, f.read()))

    s = enter_rom(port)
    if not s:
        log("ERROR: ROM bootloader not detected")
        return 2

    s, mode = switch_baud(s, port)
    if mode == "broken":
        log("ERROR: ROM did not confirm %d baud" % BAUD)
        s.close()
        return 3
    log("ROM at %d baud" % s.baudrate)

    log("uploading flashloader (XMODEM -> RAM 0x%08X)" % FLASHLOADER_ADDR)
    if not xmodem_write(s, FLASHLOADER_ADDR, flashloader, "floader", trigger=False):
        log("ERROR: flashloader upload failed")
        s.close()
        return 4

    time.sleep(0.15)
    if s.baudrate != 115200:
        # The RAM flashloader initializes its own UART at 115200 and does not
        # survive a further baud switch, so the whole flash phase runs there.
        s.close()
        s = open_serial(port, 115200)
        time.sleep(0.05)
    read_some(s, 0.2)
    if not flash_cmd(s, CMD_STATUS, bytes([0x01, 0x01, 0x00])):
        log("ERROR: flashloader not answering (status init)")
        s.close()
        return 5
    log("flash controller initialized")

    t_all = time.time()
    for name, addr, data in images:
        end = (addr + len(data) + SECTOR - 1) // SECTOR * SECTOR
        sectors = (end >> 12) - (addr >> 12)
        if not erase_flash(s, addr, sectors):
            log("ERROR: erase failed for " + name)
            s.close()
            return 6

    for name, addr, data in images:
        log("writing %s (%d bytes -> 0x%08X)" % (name, len(data), addr))
        if not xmodem_write(s, addr, data, name, trigger=True):
            log("ERROR: write failed for " + name)
            s.close()
            return 7
        exp = calc_checksum(data)
        got = floader_checksum(s, addr, len(data))
        log("  checksum %s flash=0x%08X expect=0x%08X" %
            (name, got if got is not None else 0, exp))
        if got != exp:
            log("ERROR: checksum mismatch for " + name)
            s.close()
            return 8

    el = time.time() - t_all
    log("flash phase done in %.1fs" % el)

    s.close()
    log("resetting into firmware")
    s = boot_reset(port)
    boot = read_some(s, 4.0)
    s.close()
    log("=== firmware log (%d bytes) ===" % len(boot))
    log(bytes(boot[:400]))
    log("DONE: all images written and verified")
    return 0


if __name__ == "__main__":
    sys.exit(main())
