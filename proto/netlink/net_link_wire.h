#ifndef NETLINK_NET_LINK_WIRE_H
#define NETLINK_NET_LINK_WIRE_H

/* SPDX-License-Identifier: MIT */

/**
 * @file net_link_wire.h
 * @brief Plain-C restatement of the netlink on-wire contract.
 *
 * net_link_proto.h is the authoritative definition and is written as C++
 * (namespaces, constexpr, enum class). The Linux kernel half is a C module and
 * cannot include it, so the same constants, enumerators and payload layouts are
 * restated here in C89-compatible form. tests/kmod_wire_test.cpp compares the
 * two definitions at compile time: a value or a field offset that drifts
 * between them breaks the build instead of the wire.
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
 * The block is COBS-encoded and terminated with a single 0x00 delimiter.
 */

#ifdef __KERNEL__
#include <linux/build_bug.h>
#include <linux/types.h>
#else
#include <stddef.h>
#include <stdint.h>
#endif

/** @brief Protocol version carried in every frame. */
#define NB_VERSION 1u
/** @brief Largest payload (fits a 1514-byte frame plus margin). */
#define NB_MAX_PAYLOAD 1520u
/** @brief Fixed header size. */
#define NB_HEADER_BYTES 7u
/** @brief CRC-32C trailer size. */
#define NB_CRC_BYTES 4u
/** @brief Largest decoded frame. */
#define NB_MAX_FRAME (NB_HEADER_BYTES + NB_MAX_PAYLOAD + NB_CRC_BYTES)
/** @brief Worst-case COBS expansion of a decoded frame. */
#define NB_MAX_ENCODED (NB_MAX_FRAME + (NB_MAX_FRAME / 254u) + 1u)
/** @brief Worst-case frame on the wire, including the delimiter. */
#define NB_MAX_ENCODED_WIRE (NB_MAX_ENCODED + 1u)
/** @brief Frame terminator. */
#define NB_DELIMITER 0x00u
/** @brief Largest payload advertised in HELLO. */
#define NB_DEFAULT_MAX_FRAME 1520u
/** @brief Boot rate; the host raises it after the handshake. */
#define NB_DEFAULT_BAUD 115200u
/** @brief Credit the host grants the bridge. */
#define NB_RX_WINDOW_BYTES 11680u

/** @brief Frame kind. */
enum nb_frame_type {
	NB_TYPE_HELLO     = 1,  /**< host -> bridge: version, max frame, features. */
	NB_TYPE_HELLO_ACK = 2,  /**< bridge -> host: version, firmware, reset reason. */
	NB_TYPE_REQ       = 3,  /**< control request, req_id correlates with RESP. */
	NB_TYPE_RESP      = 4,  /**< control response: status byte followed by data. */
	NB_TYPE_DATA      = 5,  /**< one bridged 802.3 frame, or an OTA chunk. */
	NB_TYPE_WINDOW    = 6,  /**< credit u16; with NB_FEATURE_ACK a second u16 is the Data ACK. */
	NB_TYPE_EVT       = 7,  /**< unsolicited event: association, link loss. */
	NB_TYPE_PING      = 8,  /**< heartbeat request; payload echoes a token. */
	NB_TYPE_PONG      = 9,  /**< heartbeat reply, echoes the PING payload. */
	NB_TYPE_LOG       = 10, /**< bridge log line: level u8 followed by text. */
	NB_TYPE_RESET     = 11, /**< force a re-handshake, payload = reason u8. */
	NB_TYPE_BAUD      = 12, /**< request a line-rate change, payload = rate u32. */
};

/** @brief Logical channels. Values 2..7 are reserved. */
enum nb_chan {
	NB_CHAN_CONTROL = 0,    /**< HELLO/REQ/EVT and other control traffic. */
	NB_CHAN_DATA    = 1,    /**< bridged 802.3 frames. */
	NB_CHAN_LOG     = 0xFE, /**< bridge diagnostics, best effort. */
};

/** @brief Feature bits exchanged in HELLO / HELLO_ACK. */
enum nb_feature {
	NB_FEATURE_BAUD = 1u << 0, /**< peer implements the Baud request. */
	NB_FEATURE_LOG  = 1u << 1, /**< peer sends Log frames. */
	NB_FEATURE_STATS= 1u << 2, /**< peer answers Stats requests. */
	NB_FEATURE_OTA  = 1u << 3, /**< peer accepts OTA chunks. */
	NB_FEATURE_SPI  = 1u << 4, /**< peer runs the SPI physical link. */
	NB_FEATURE_BLE  = 1u << 5, /**< peer implements host-driven BLE GATT. */
	NB_FEATURE_ACK  = 1u << 6, /**< Data sequence and cumulative ACK; both peers must set it. */
};

/** @brief Control operation codes carried in REQ/RESP on the control channel. */
enum nb_ctrl_op {
	NB_OP_WIFI_CONFIG     = 1,  /**< ssid, pass, flags(SAVE=1); store and connect. */
	NB_OP_WIFI_CONNECT    = 2,  /**< connect with stored credentials. */
	NB_OP_WIFI_DISCONNECT = 3,
	NB_OP_WIFI_STATUS     = 4,  /**< reply: struct nb_wifi_status_reply. */
	NB_OP_WIFI_SCAN       = 5,
	NB_OP_STATS           = 6,  /**< reply: struct nb_link_stats. */
	NB_OP_OTA_BEGIN       = 7,
	NB_OP_OTA_END         = 8,
	NB_OP_OTA_ABORT       = 9,
	NB_OP_IF_INFO         = 10, /**< reply: struct nb_if_info_reply. */
	NB_OP_BLE_ENABLE      = 11,
	NB_OP_BLE_DISABLE     = 12,
	NB_OP_BLE_ADV_START   = 13,
	NB_OP_BLE_ADV_STOP    = 14,
	NB_OP_BLE_GATT_CLEAR  = 15,
	NB_OP_BLE_GATT_ADD_SERVICE = 16,
	NB_OP_BLE_GATT_ADD_CHAR = 17,
	NB_OP_BLE_GATT_SET_VALUE = 18,
	NB_OP_BLE_NOTIFY      = 19,
	NB_OP_BLE_DISCONNECT  = 20,
	NB_OP_BLE_STATUS      = 21,
};

/** @brief WIFI_CONFIG flags. */
#define NB_WIFI_SAVE 1u

/** @brief BLE characteristic property bits. */
#define NB_BLE_PROP_READ      (1u << 0)
#define NB_BLE_PROP_WRITE     (1u << 1)
#define NB_BLE_PROP_WRITE_NR  (1u << 2)
#define NB_BLE_PROP_NOTIFY    (1u << 3)
#define NB_BLE_PROP_INDICATE  (1u << 4)

/** @brief UUID size discriminator in BLE payloads. */
#define NB_BLE_UUID16  2u
#define NB_BLE_UUID128 16u

/** @brief BleAdvStart flags. */
#define NB_BLE_ADV_GENERAL (1u << 0)

/** @brief Result codes carried as the first RESP/EVT byte. */
enum nb_status {
	NB_STATUS_OK          = 0,
	NB_STATUS_INVALID     = 1,
	NB_STATUS_NO_MEMORY   = 2,
	NB_STATUS_TIMEOUT     = 3,
	NB_STATUS_RESOLVE     = 4,
	NB_STATUS_REFUSED     = 5,
	NB_STATUS_RESET       = 6,
	NB_STATUS_NO_LINK     = 7,
	NB_STATUS_BUSY        = 8,
	NB_STATUS_UNSUPPORTED = 9,
	NB_STATUS_BAD_STATE   = 10,
	NB_STATUS_BAD_IMAGE   = 11,
};

/** @brief Unsolicited events on the control channel. */
enum nb_evt {
	NB_EVT_UP      = 1, /**< Wi-Fi associated: rssi i8, channel u8, bssid 6, ssid. */
	NB_EVT_DOWN    = 2, /**< association lost: reason u8. */
	NB_EVT_LOG_DROP= 3, /**< bridge dropped log lines: count u16. */
	NB_EVT_BLE_CONNECTED    = 4, /**< peer addr[6] + addr_type u8. */
	NB_EVT_BLE_DISCONNECTED = 5, /**< reason u8. */
	NB_EVT_BLE_WRITE        = 6, /**< handle u16 + data. */
	NB_EVT_BLE_CCCD         = 7, /**< handle u16 + cccd u16. */
};

/** @brief Bridge Wi-Fi state reported in WIFI_STATUS and IF_INFO replies. */
enum nb_wifi_state {
	NB_WIFI_UNCONFIGURED = 0,
	NB_WIFI_IDLE         = 1,
	NB_WIFI_CONNECTING   = 2,
	NB_WIFI_CONNECTED    = 3,
};

/**
 * @brief HELLO payload.
 *
 * Packed exactly like netlink::Hello: the version byte is followed immediately
 * by the two 16-bit fields on the wire.
 */
struct nb_hello {
	uint8_t  version;    /**< NB_VERSION. */
	uint16_t max_frame;  /**< largest accepted payload. */
	uint16_t features;   /**< feature bits. */
} __attribute__((packed));

/** @brief HELLO_ACK payload, packed like netlink::HelloAck. */
struct nb_hello_ack {
	uint8_t  version;             /**< NB_VERSION. */
	uint16_t max_frame;           /**< largest payload the bridge accepts. */
	uint16_t features;            /**< feature bits. */
	uint8_t  fw_major;
	uint8_t  fw_minor;
	uint8_t  fw_patch;
	uint8_t  reset_reason;
	uint8_t  needs_provisioning;  /**< 1 when the bridge holds no credentials. */
} __attribute__((packed));

/** @brief EVT UP payload. */
struct nb_evt_up {
	int8_t   rssi;      /**< dBm. */
	uint8_t  channel;   /**< Wi-Fi channel. */
	uint8_t  bssid[6];  /**< access point BSSID. */
	uint8_t  ssid_len;  /**< 0..32. */
	char     ssid[32];  /**< not NUL-terminated. */
	uint8_t  sta_mac[6];/**< station address the access point associates with. */
};

/** @brief OTA_BEGIN payload. */
struct nb_ota_begin {
	uint32_t size;
	uint8_t  sha256[32];
};

/** @brief WIFI_STATUS reply body. */
struct nb_wifi_status_reply {
	uint8_t  state;     /**< enum nb_wifi_state. */
	int8_t   rssi;      /**< dBm, 0 when not associated. */
	uint8_t  ip[16];    /**< NUL-terminated dotted quad of the bridge STA. */
	uint8_t  ssid_len;  /**< 0..32. */
	char     ssid[32];  /**< not NUL-terminated. */
	uint8_t  bssid[6];
} __attribute__((packed));

/** @brief IF_INFO reply body. */
struct nb_if_info_reply {
	uint8_t  state;     /**< enum nb_wifi_state. */
	uint8_t  ip[16];    /**< NUL-terminated dotted quad. */
	uint8_t  gw[16];
	uint8_t  netmask[16];
} __attribute__((packed));

/** @brief BLE_STATUS reply body. */
struct nb_ble_status_reply {
	uint8_t  enabled;
	uint8_t  advertising;
	uint8_t  connected;
	uint8_t  addr_type;
	uint8_t  peer_addr[6];
	uint16_t char_count;
} __attribute__((packed));

/** @brief EVT BleConnected payload. */
struct nb_evt_ble_connected {
	uint8_t addr[6];
	uint8_t addr_type;
} __attribute__((packed));

/** @brief Link statistics exchanged with the STATS request. */
struct nb_link_stats {
	uint32_t frames;        /**< frames accepted by the peer. */
	uint32_t crc_errors;    /**< frames dropped on CRC or COBS failure. */
	uint32_t oversize;      /**< frames dropped for exceeding NB_MAX_FRAME. */
	uint32_t rx_bytes;
	uint32_t tx_bytes;
	uint32_t windows;
	uint32_t resets;
	uint32_t rtt_us;        /**< last ping round-trip. */
	uint32_t uptime_s;
	uint16_t tx_credit;     /**< peer credit towards us at snapshot time. */
	uint16_t reserved;
	uint32_t heap_free;
	uint32_t heap_min_free;
};

/**
 * @brief Post-handshake line rates, fastest first.
 *
 * These are the exact divisors of the bridge-side 42 MHz USART clock, so a
 * host UART that cannot produce one of them must simply skip that tier.
 */
static inline const uint32_t *nb_baud_ladder(void)
{
	static const uint32_t ladder[] = { 4666667u, 4200000u, 2625000u, 1500000u };

	return ladder;
}

/** @brief Number of entries in nb_baud_ladder(). */
#define NB_BAUD_LADDER_COUNT 4u

/** @brief true when @p rate is an allowed post-handshake line rate. */
static inline int nb_is_link_baud(uint32_t rate)
{
	const uint32_t *ladder = nb_baud_ladder();
	unsigned int i;

	if (rate == NB_DEFAULT_BAUD)
		return 1;
	for (i = 0; i < NB_BAUD_LADDER_COUNT; ++i)
		if (ladder[i] == rate)
			return 1;
	return 0;
}

static inline void nb_put_u16(uint8_t *p, uint16_t v)
{
	p[0] = (uint8_t)v;
	p[1] = (uint8_t)(v >> 8);
}

static inline void nb_put_u32(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)v;
	p[1] = (uint8_t)(v >> 8);
	p[2] = (uint8_t)(v >> 16);
	p[3] = (uint8_t)(v >> 24);
}

static inline uint16_t nb_get_u16(const uint8_t *p)
{
	return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

static inline uint32_t nb_get_u32(const uint8_t *p)
{
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
	       ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

/** @brief Build the first header byte from a frame type. */
static inline uint8_t nb_encode_ver_type(unsigned int type)
{
	return (uint8_t)((NB_VERSION << 6) | (type & 0x3Fu));
}

/** @brief Extract the protocol version from the first header byte. */
static inline uint8_t nb_frame_version(uint8_t b)
{
	return (uint8_t)(b >> 6);
}

/** @brief Extract the frame type from the first header byte. */
static inline uint8_t nb_frame_type(uint8_t b)
{
	return (uint8_t)(b & 0x3Fu);
}

#if defined(__KERNEL__) || defined(__cplusplus)
static_assert(sizeof(struct nb_hello) == 5u, "nb_hello is part of the wire contract");
static_assert(sizeof(struct nb_hello_ack) == 10u, "nb_hello_ack is part of the wire contract");
static_assert(sizeof(struct nb_evt_up) == 47u, "nb_evt_up is part of the wire contract");
static_assert(sizeof(struct nb_ota_begin) == 36u, "nb_ota_begin is part of the wire contract");
static_assert(sizeof(struct nb_wifi_status_reply) == 57u,
	      "nb_wifi_status_reply is part of the wire contract");
static_assert(sizeof(struct nb_if_info_reply) == 49u,
	      "nb_if_info_reply is part of the wire contract");
static_assert(sizeof(struct nb_ble_status_reply) == 12u,
	      "nb_ble_status_reply is part of the wire contract");
static_assert(sizeof(struct nb_evt_ble_connected) == 7u,
	      "nb_evt_ble_connected is part of the wire contract");
static_assert(sizeof(struct nb_link_stats) == 48u,
	      "nb_link_stats is part of the wire contract");
static_assert(NB_MAX_FRAME == 1531u, "frame sizing is part of the wire contract");
static_assert(NB_MAX_ENCODED_WIRE == 1539u, "wire sizing is part of the wire contract");
#endif

#endif /* NETLINK_NET_LINK_WIRE_H */
