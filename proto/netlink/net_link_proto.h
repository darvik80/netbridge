#ifndef NETLINK_NET_LINK_PROTO_H
#define NETLINK_NET_LINK_PROTO_H

/**
 * @file net_link_proto.h
 * @brief On-wire contract of the STM32 <-> ESP32-C3 netlink bridge.
 *
 * The C3 is a transparent 802.3 bridge between its Wi-Fi station interface and
 * this link; the STM32 runs the only IP stack. The same header is compiled into
 * the STM32 firmware, the C3 firmware and the host unit tests, so the frame
 * layout and message identifiers can never drift apart.
 *
 * Frame before COBS encoding (all integers little-endian):
 *
 *   +0   u8    version:2 | type:6
 *   +1   u8    channel
 *   +2   u8    flags
 *   +3   u16   req_id
 *   +5   u16   len
 *   +7   ...   payload (len bytes)
 *   +7+n u32   CRC-32C over bytes 0..6+n
 *
 * The whole block is COBS-encoded and terminated with a single 0x00 delimiter,
 * which gives unambiguous resynchronisation after any corruption or boot noise.
 */

#include <stddef.h>
#include <stdint.h>

namespace netlink {

constexpr uint8_t  kVersion        = 1u;      ///< Protocol version carried in every frame.
constexpr uint16_t kMaxPayload     = 1520u;   ///< Largest payload (fits a 1514-byte frame plus margin).
constexpr size_t   kHeaderBytes    = 7u;      ///< Fixed header size.
constexpr size_t   kCrcBytes       = 4u;      ///< CRC-32C trailer size.
constexpr size_t   kMaxFrame       = kHeaderBytes + kMaxPayload + kCrcBytes;
constexpr size_t   kMaxEncoded     = kMaxFrame + (kMaxFrame / 254u) + 1u; ///< Worst-case COBS.
constexpr size_t   kMaxEncodedWire = kMaxEncoded + 1u;                    ///< Plus the 0x00 delimiter.
constexpr uint8_t  kDelimiter      = 0x00u;

constexpr uint16_t kDefaultMaxFrame = 1520u;  ///< Advertised in HELLO; receiver buffer limit.
constexpr uint32_t kDefaultBaud     = 115200u;///< Boot rate; the host raises it after the handshake.
// Link rates in descending order. The host walks the ladder from the top on
// upgrade: a tier is kept only if the switch handshake and the integrity probe
// succeed; a refused or failed tier is skipped, so the link settles on the
// fastest rate the wiring supports (about 4 Mbaud on a healthy board). Tiers
// are the exact divisors of the 42 MHz USART3 clock: OVER16 above 2.625 Mbaud,
// OVER8 down to fCK/8.
constexpr uint32_t kBaudLadder[]    = {4666667u, 4200000u, 2625000u, 1500000u};
constexpr size_t   kBaudLadderCount = sizeof(kBaudLadder) / sizeof(kBaudLadder[0]);

/** @brief true when @p rate is an allowed post-handshake line rate. */
constexpr bool is_link_baud(uint32_t rate) noexcept
{
    if (rate == kDefaultBaud) return true;
    for (size_t i = 0; i < kBaudLadderCount; ++i)
        if (rate == kBaudLadder[i]) return true;
    return false;
}
constexpr uint32_t kRxWindowBytes   = 11680u; ///< Credit each side grants the peer. Matches TCP_WND of 8*1460.

/** @brief Frame kind. */
enum class FrameType : uint8_t {
    Hello    = 1,   ///< STM32 -> C3: version, max frame, feature bits.
    HelloAck = 2,   ///< C3 -> STM32: version, firmware version, reset reason.
    Req      = 3,   ///< Control request, req_id correlates with Resp.
    Resp     = 4,   ///< Control response: status byte followed by data.
    Data     = 5,   ///< One 802.3 frame (channel Data), or an OTA chunk.
                    ///< With kFeatureAck on both peers, req_id is the Data sequence (1..).
    Window   = 6,   ///< Credit update in bytes (u16). With kFeatureAck, a second u16
                    ///< carries the cumulative Data ACK (last in-order sequence, 0 if none).
    Evt      = 7,   ///< Unsolicited event: association, link loss.
    Ping     = 8,   ///< Heartbeat request; payload may echo a u32 token.
    Pong     = 9,   ///< Heartbeat reply, echoes Ping payload.
    Log      = 10,  ///< C3 log line: level u8 followed by text.
    Reset    = 11,  ///< Force re-handshake, payload = reason u8.
    Baud     = 12,  ///< Request a line-rate change, payload = rate u32.
};

/** @brief Logical channels. Values 2..7 are reserved. */
enum class Chan : uint8_t {
    Control = 0,    ///< HELLO/REQ/EVT/control traffic.
    Data    = 1,    ///< Bridged 802.3 frames.
    Log     = 0xFE, ///< C3 diagnostics, best effort.
};

/** @brief Feature bits exchanged in HELLO / HELLO_ACK. */
enum Feature : uint16_t {
    kFeatureBaud   = 1u << 0,  ///< Peer implements the Baud request.
    kFeatureLog    = 1u << 1,  ///< Peer sends Log frames.
    kFeatureStats  = 1u << 2,  ///< Peer answers Stats requests.
    kFeatureOta    = 1u << 3,  ///< Peer accepts OTA chunks.
    kFeatureSpi    = 1u << 4,  ///< Peer runs the SPI physical link, not the UART.
    kFeatureBle    = 1u << 5,  ///< Peer implements host-driven BLE GATT (BW16 / ESP32-C3).
    kFeatureAck    = 1u << 6,  ///< Data sequence, cumulative ACK on Window, link retransmit.
                               ///< Active only when both peers advertise the bit.
};

/** @brief Control operation codes carried in Req/Resp on Chan::Control. */
enum class CtrlOp : uint8_t {
    WifiConfig     = 1,  ///< ssid, pass, flags(SAVE=1); store and connect.
    WifiConnect    = 2,  ///< no payload; connect with stored credentials.
    WifiDisconnect = 3,  ///< no payload.
    WifiStatus     = 4,  ///< resp: WifiStatusReply.
    WifiScan       = 5,  ///< resp: count u8, per AP: rssi i8, ssid (u8 length + bytes).
    Stats          = 6,  ///< resp: status followed by NetLinkStats.
    OtaBegin       = 7,  ///< size u32, sha256[32]; resp status.
    OtaEnd         = 8,  ///< no payload; resp status after verification.
    OtaAbort       = 9,  ///< no payload.
    IfInfo         = 10, ///< resp: IfInfoReply.
    BleEnable      = 11, ///< start BLE stack (peripheral).
    BleDisable     = 12, ///< stop advertising, disconnect, tear down GATT.
    BleAdvStart    = 13, ///< name (u8 len + bytes) + flags u8; register pending GATT + advertise.
    BleAdvStop     = 14, ///< stop advertising.
    BleGattClear   = 15, ///< drop pending GATT (before AdvStart / after Disable).
    BleGattAddService = 16, ///< uuid; begin a primary service in the pending DB.
    BleGattAddChar = 17, ///< uuid + props u8 + max_len u16; resp: handle u16.
    BleGattSetValue = 18, ///< handle u16 + data; update cached value.
    BleNotify      = 19, ///< handle u16 + data; notification if CCCD enabled.
    BleDisconnect  = 20, ///< drop the active BLE connection.
    BleStatus      = 21, ///< resp: BleStatusReply.
};

/** @brief BLE characteristic property bits (BleGattAddChar props). */
enum : uint8_t {
    kBlePropRead     = 1u << 0,
    kBlePropWrite    = 1u << 1,
    kBlePropWriteNr  = 1u << 2,
    kBlePropNotify   = 1u << 3,
    kBlePropIndicate = 1u << 4,
};

/** @brief UUID size discriminator in BLE payloads. */
enum : uint8_t {
    kBleUuid16  = 2,
    kBleUuid128 = 16,
};

/** @brief BleAdvStart flags. */
enum : uint8_t {
    kBleAdvGeneral = 1u << 0, ///< GAP general discoverable (default when 0).
};

/** @brief WifiConfig flags. */
enum : uint8_t {
    kWifiSave = 1u << 0, ///< Persist the credentials in C3 NVS.
};

/** @brief Result codes carried as the first Resp/Evt byte. */
enum class Status : uint8_t {
    Ok           = 0,
    Invalid      = 1,
    NoMemory     = 2,
    Timeout      = 3,
    Resolve      = 4,
    Refused      = 5,
    Reset        = 6,
    NoLink       = 7,
    Busy         = 8,
    Unsupported  = 9,
    BadState     = 10,
    BadImage     = 11,
};

/** @brief Unsolicited events on Chan::Control. */
enum class Evt : uint8_t {
    Up      = 1,  ///< Wi-Fi associated (L2 up): rssi i8, channel u8, bssid 6, ssid.
    Down    = 2,  ///< Association lost: reason u8.
    LogDrop = 3,  ///< C3 dropped log lines (best effort): count u16.
    BleConnected    = 4, ///< peer addr[6] + addr_type u8.
    BleDisconnected = 5, ///< reason u8.
    BleWrite        = 6, ///< handle u16 + data.
    BleCccd         = 7, ///< handle u16 + cccd u16.
};

/** @brief C3 association state in WifiStatus/IfInfo replies. */
enum class WifiState : uint8_t {
    Unconfigured = 0,
    Idle         = 1,
    Connecting   = 2,
    Connected    = 3,
};

/** @brief Link statistics exchanged with the Stats request. */
struct LinkStats {
    uint32_t frames;       ///< Frames accepted from the peer.
    uint32_t crc_errors;   ///< Frames dropped on CRC or COBS failure.
    uint32_t oversize;     ///< Frames dropped because they exceeded kMaxFrame.
    uint32_t rx_bytes;     ///< Payload bytes accepted.
    uint32_t tx_bytes;     ///< Payload bytes sent.
    uint32_t windows;      ///< Window frames exchanged.
    uint32_t resets;       ///< Link resets performed.
    uint32_t rtt_us;       ///< Last ping round-trip in microseconds.
    uint32_t uptime_s;     ///< Peer uptime.
    uint16_t tx_credit;    ///< Peer credit towards us at snapshot time.
    uint16_t reserved;
    uint32_t heap_free;    ///< Peer free heap bytes at snapshot time.
    uint32_t heap_min_free;///< Peer lowest free heap since boot.
};
static_assert(sizeof(LinkStats) == 48u, "LinkStats is part of the wire contract");

/** @brief HELLO payload. */
struct __attribute__((packed)) Hello {
    uint8_t  version;   ///< kVersion.
    uint16_t max_frame; ///< Largest accepted payload.
    uint16_t features;  ///< Feature bits.
};
static_assert(sizeof(Hello) == 5u, "Hello is part of the wire contract");

/** @brief HELLO_ACK payload. */
struct __attribute__((packed)) HelloAck {
    uint8_t  version;      ///< kVersion.
    uint16_t max_frame;    ///< Largest payload the C3 accepts.
    uint16_t features;     ///< Feature bits.
    uint8_t  fw_major;     ///< C3 firmware version.
    uint8_t  fw_minor;     ///< C3 firmware version.
    uint8_t  fw_patch;     ///< C3 firmware version.
    uint8_t  reset_reason; ///< esp_reset_reason() value.
    uint8_t  needs_provisioning; ///< 1 when C3 NVS holds no Wi-Fi credentials.
};
static_assert(sizeof(HelloAck) == 10u, "HelloAck is part of the wire contract");

/** @brief EVT UP payload. */
struct __attribute__((packed)) EvtUp {
    int8_t   rssi;      ///< dBm.
    uint8_t  channel;   ///< Wi-Fi channel.
    uint8_t  bssid[6];  ///< Access point BSSID.
    uint8_t  ssid_len;  ///< 0..32.
    char     ssid[32];  ///< Not NUL-terminated.
    uint8_t  sta_mac[6];///< Station address the AP associates with.
};
static_assert(sizeof(EvtUp) == 47u, "EvtUp is part of the wire contract");

/** @brief OTA_BEGIN payload. */
struct OtaBegin {
    uint32_t size;       ///< Image size in bytes.
    uint8_t  sha256[32]; ///< SHA-256 of the image.
};
static_assert(sizeof(OtaBegin) == 36u, "OtaBegin is part of the wire contract");

/** @brief WIFI_STATUS reply body. */
struct __attribute__((packed)) WifiStatusReply {
    uint8_t  state;      ///< WifiState.
    int8_t   rssi;       ///< dBm, 0 when not associated.
    uint8_t  ip[16];     ///< NUL-terminated dotted quad of the C3 STA, if any.
    uint8_t  ssid_len;   ///< 0..32.
    char     ssid[32];   ///< Not NUL-terminated.
    uint8_t  bssid[6];   ///< Access point BSSID.
    uint8_t  sta_mac[6]; ///< Station address the AP associates with.
    uint8_t  channel;    ///< Wi-Fi channel, 0 when unknown.
};
static_assert(sizeof(WifiStatusReply) == 64u, "WifiStatusReply is part of the wire contract");

/** @brief IF_INFO reply body. */
struct __attribute__((packed)) IfInfoReply {
    uint8_t state;       ///< WifiState.
    uint8_t ip[16];      ///< NUL-terminated dotted quad.
    uint8_t gw[16];      ///< NUL-terminated dotted quad.
    uint8_t netmask[16]; ///< NUL-terminated dotted quad.
};
static_assert(sizeof(IfInfoReply) == 49u, "IfInfoReply is part of the wire contract");

/** @brief BLE_STATUS reply body. */
struct __attribute__((packed)) BleStatusReply {
    uint8_t  enabled;      ///< 1 when the BLE stack is up.
    uint8_t  advertising;  ///< 1 when advertising.
    uint8_t  connected;    ///< 1 when a central is connected.
    uint8_t  addr_type;    ///< peer address type when connected.
    uint8_t  peer_addr[6]; ///< peer address when connected, else zeros.
    uint16_t char_count;   ///< registered characteristic handles.
};
static_assert(sizeof(BleStatusReply) == 12u, "BleStatusReply is part of the wire contract");

/** @brief EVT BleConnected payload. */
struct __attribute__((packed)) EvtBleConnected {
    uint8_t addr[6];
    uint8_t addr_type;
};
static_assert(sizeof(EvtBleConnected) == 7u, "EvtBleConnected is part of the wire contract");

/** @brief Little-endian helpers shared by both firmware sides. */
inline void put_u16(uint8_t* p, uint16_t v) noexcept
{
    p[0] = static_cast<uint8_t>(v);
    p[1] = static_cast<uint8_t>(v >> 8);
}

inline void put_u32(uint8_t* p, uint32_t v) noexcept
{
    p[0] = static_cast<uint8_t>(v);
    p[1] = static_cast<uint8_t>(v >> 8);
    p[2] = static_cast<uint8_t>(v >> 16);
    p[3] = static_cast<uint8_t>(v >> 24);
}

inline uint16_t get_u16(const uint8_t* p) noexcept
{
    return static_cast<uint16_t>(p[0] | (static_cast<uint16_t>(p[1]) << 8));
}

inline uint32_t get_u32(const uint8_t* p) noexcept
{
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

/** @brief Build the first header byte from a frame type. */
constexpr uint8_t encode_ver_type(FrameType t) noexcept
{
    return static_cast<uint8_t>((kVersion << 6) | (static_cast<uint8_t>(t) & 0x3Fu));
}

/** @brief Extract the version and type from the first header byte. */
constexpr uint8_t frame_version(uint8_t b) noexcept { return static_cast<uint8_t>(b >> 6); }
constexpr FrameType frame_type(uint8_t b) noexcept { return static_cast<FrameType>(b & 0x3Fu); }

} // namespace netlink

#endif // NETLINK_NET_LINK_PROTO_H
