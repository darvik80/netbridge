/* SPDX-License-Identifier: MIT */
#ifndef NB_UAPI_H
#define NB_UAPI_H

/**
 * @file nb_uapi.h
 * @brief Netlink interface of the netbridge kernel host, shared by the module and
 *        nbctl.
 *
 * This header is the whole contract between the two: the module registers the family
 * with these command and attribute numbers, and nbctl builds its requests from them.
 * It includes nothing and uses no kernel or libc types, so both sides can take it as
 * they are. A command that the module does not implement, or an attribute it starts
 * to mean differently, is a change here first.
 */

/** @brief Family name as it appears in `ip genl` and to CTRL_CMD_GETFAMILY. */
#define NB_GENL_FAMILY_NAME	"netbridge"
/** @brief Family version, checked by the caller after resolving the family id. */
#define NB_GENL_VERSION		1
/** @brief Multicast group carrying link and association notifications. */
#define NB_GENL_MCGROUP		"events"
/** @brief Longest SSID and passphrase the provision command accepts. */
#define NB_SSID_MAX		32
#define NB_PASS_MAX		64
/** @brief Access points one scan reply carries; the rest are reported as a count. */
#define NB_SCAN_MAX_AP		16

/** @brief Commands of the family. */
enum nb_genl_cmd {
	NB_GENL_CMD_STATUS = 1,	/**< local view of one link, no peer round trip. */
	NB_GENL_CMD_STATS,	/**< peer counters from the STATS request. */
	NB_GENL_CMD_WIFI,	/**< connect, disconnect or query the association. */
	NB_GENL_CMD_SCAN,	/**< ask the bridge for its scan results. */
	NB_GENL_CMD_PROVISION,	/**< store credentials and connect. */
	NB_GENL_CMD_BAUD,	/**< switch the line rate now. */
	NB_GENL_CMD_EVENT,	/**< notification, see enum nb_genl_event. */
};

/** @brief Attributes of the family. */
enum nb_genl_attr {
	NB_A_UNSPEC,
	NB_A_IFINDEX,
	NB_A_IFNAME,
	NB_A_READY,		/**< u8: the netlink session is up. */
	NB_A_FIXED_MAC,		/**< u8: the address comes from the device tree. */
	NB_A_AUTO_BAUD,		/**< u8: the ladder may raise the rate on its own. */
	NB_A_REQ_PENDING,	/**< u8: a control request is waiting for its reply. */
	NB_A_MAC,		/**< binary ETH_ALEN: the address in use. */
	NB_A_BSSID,		/**< binary ETH_ALEN. */
	NB_A_BAUD,		/**< u32: line rate in bit/s. */
	NB_A_PEER_FW,		/**< u32: packed major.minor.patch. */
	NB_A_PEER_FEATURES,	/**< u16: feature bits from the handshake. */
	NB_A_TX_CREDIT,		/**< u16: credit the peer granted us. */
	NB_A_WIFI_STATE,	/**< u8: enum nb_wifi_state. */
	NB_A_WIFI_REASON,	/**< u8: deassociation reason while down. */
	NB_A_RSSI,		/**< u8 holding a signed dBm value. */
	NB_A_CHANNEL,		/**< u8. */
	NB_A_SSID,		/**< string. */
	NB_A_PASS,		/**< string: credentials, written only. */
	NB_A_IP,		/**< string: dotted quad the bridge holds. */
	NB_A_NEEDS_PROVISION,	/**< u8: the bridge has no credentials. */
	NB_A_RX_FRAMES,
	NB_A_TX_FRAMES,
	NB_A_PONGS,
	NB_A_CRC_ERRORS,
	NB_A_OVERSIZE,
	NB_A_FIFO_DROPS,
	NB_A_LOG_DROPS,
	NB_A_CREDIT_STALLS,
	NB_A_RESTARTS,
	NB_A_PEER_STATS,	/**< binary struct nb_link_stats from the bridge. */
	NB_A_SCAN_AP,		/**< nested: one access point. */
	NB_A_SCAN_COUNT,	/**< u32: access points in this reply. */
	NB_A_OP,		/**< u8: enum nb_genl_wifi_op. */
	NB_A_EVENT,		/**< u8: enum nb_genl_event. */
	NB_A_TRANSPORT,		/**< string: the line under the engine, "uart" or "spi". */
	__NB_A_MAX,
};
#define NB_A_MAX (__NB_A_MAX - 1)

/** @brief Sub-operations of the wifi command. */
enum nb_genl_wifi_op {
	NB_GENL_WIFI_CONNECT = 1,
	NB_GENL_WIFI_DISCONNECT,
	NB_GENL_WIFI_STATUS,
};

/** @brief Notification causes carried in NB_A_EVENT. */
enum nb_genl_event {
	NB_GENL_EVENT_LINK_UP = 1,	/**< handshake completed. */
	NB_GENL_EVENT_LINK_DOWN,	/**< the link was torn down or went silent. */
	NB_GENL_EVENT_WIFI_UP,		/**< the bridge associated. */
	NB_GENL_EVENT_WIFI_DOWN,	/**< the bridge lost association. */
	NB_GENL_EVENT_PROVISION,	/**< the bridge booted without credentials. */
};

#endif /* NB_UAPI_H */
