/* SPDX-License-Identifier: MIT */
#ifndef NETBRIDGE_KMOD_H
#define NETBRIDGE_KMOD_H

/**
 * @file netbridge.h
 * @brief Shared definitions of the Linux kernel half of a netlink bridge.
 *
 * The module registers one Ethernet netdev per bridge line it is bound to and speaks
 * the same COBS/CRC-32C frame stream as the STM32 and ESP32-C3 firmwares and as the
 * userspace netbridge-linkd daemon, so the two host implementations are
 * interchangeable on the wire.
 *
 * A line is a serdev UART or an SPI target, and the engine only ever reaches it
 * through &struct nb_phy_ops, so a board can carry either transport without the
 * kernel configuration of the other one.
 */

#include <linux/netdevice.h>
#include <linux/of.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/version.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include "net_link_wire.h"
#include "nb_uapi.h"

/* The bindings are named by the Makefile, in the same test that adds their objects, so a
 * declared register function always has a definition behind it. The kernel options they
 * stand for are checked there rather than here: a bus built as a module has the symbols
 * this driver needs but cannot supply them to it at load time. */
#if !defined(NB_UART_BINDING) && !defined(NB_SPI_BINDING)
#error "netbridge needs CONFIG_SERIAL_DEV_BUS=y for the UART line or CONFIG_SPI_SLAVE=y for the SPI target"
#endif

#define NB_DRV_NAME		"netbridge"
#define NB_IF_TEMPLATE		"nb%d"
#define NB_OF_COMPATIBLE	"netbridge,netlink"
#define NB_FW_MAJOR		0
#define NB_FW_MINOR		2
#define NB_FW_PATCH		0
/** @brief reset_reason reported by a host that has no MCU reset semantics. */
#define NB_RESET_UNKNOWN	0xFFu

/**
 * @brief Engine timing, identical to the firmware and the userspace host.
 *
 * The keepalive stays well inside the silence window so an idle link does not
 * drop itself between two heartbeats, and the window refresh is fast enough to
 * repair a window that lost a frame on the wire.
 */
#define NB_HELLO_MS		500u
#define NB_PING_MS		1000u
#define NB_SILENCE_MS		3000u
#define NB_WINDOW_MS		500u
#define NB_HANDSHAKE_MS		1500u
#define NB_REQUEST_MS		3000u
/** @brief Patience for a scan, which turns the bridge's radio around synchronously. */
#define NB_SCAN_MS		15000u
#define NB_RECOVER_MS		5000u
#define NB_ERR_LOG_MS		1000u
#define NB_RETRY_MS		5000u
/** @brief Idle period of the link scheduler; producers kick the work instead. */
#define NB_TICK_MS		100u
/** @brief Delay after the link becomes ready before the baud ladder is walked. */
#define NB_BAUD_AFTER_MS	5000u
/** @brief Framing-noise observation window after a rate switch. */
#define NB_BAUD_SETTLE_MS	15000u
/** @brief How long a control request for a manual rate switch may take. */
#define NB_BAUD_WAIT_MS		10000u
/** @brief One PING/PONG slot of the integrity probe and the drain tail after it. */
#define NB_PROBE_SLOT_MS	15u
#define NB_PROBE_TAIL_MS	300u
#define NB_PROBE_FRAMES		64u
#define NB_PROBE_BYTES		256u
/** @brief Bytes the UART is given before the drain loop checks progress. */
#define NB_DRAIN_STALLS		200u

/** @brief Encoded frames buffered for the line. */
#define NB_TX_SLOTS		4u
/** @brief Free slots at which the transmit queue is stopped. */
#define NB_TX_LOW_SLOTS		2u

/**
 * @brief The SPI link, sized to what the bridge master clocks.
 *
 * The bridge owns the clock and opens one chip-select frame of NB_SPI_CHUNK bytes,
 * so the host keeps a transfer of exactly that length armed and the frames it has
 * nothing to say in come back zero-padded, which the decoder reads as delimiters.
 */
#define NB_SPI_CHUNK		1024u
#define NB_SPI_SCK_HZ		5000000u
/** @brief Bytes the SPI phy buffers between the engine and the armed chunk. */
#define NB_SPI_TX_RING		4096u

/** @brief Longest forwarded bridge log line. */
#define NB_PEER_LOG_MAX		120
/** @brief Bytes of a control reply kept for the caller, a full scan included. */
#define NB_RESP_MAX		NB_MAX_PAYLOAD
/** @brief Largest control request body (op byte plus payload). */
#define NB_BODY_MAX		192u
/** @brief Forwarded peer log lines buffered across one scheduler pass. */
#define NB_LOG_SLOTS		4u
/** @brief PING payload token, chosen so a PONG can be told from an echo. */
#define NB_PING_TOKEN		0xbeb0c360u

/** @brief Persistent device state. */
enum nb_state {
	NB_READY = 0,		/**< HELLO/HELLO_ACK done and heartbeats answered. */
	NB_STOPPING,		/**< remove() is running; touch nothing on the netdev. */
	NB_PEER_RESET,		/**< the peer asked for a reset, handled by the work. */
	NB_PEER_RESTART,	/**< peer re-handshaked, so its RAM credentials are gone. */
	NB_PEER_INITIATED,	/**< the last handshake came from a peer HELLO. */
	NB_LINK_LOG,		/**< a handshake completed, report it from the work. */
	NB_CARRIER_UP,		/**< association reported, carrier and MAC pending. */
	NB_CARRIER_DOWN,	/**< association lost, carrier off pending. */
	NB_WINDOW_PENDING,	/**< grant the receive window on the next pass. */
	NB_TX_XOFF,		/**< the transmit queue was stopped by us. */
	NB_BAUD_TRIED,		/**< the ladder was already walked in this session. */
	NB_BAUD_SETTLING,	/**< watching framing counters after a rate switch. */
	NB_BAUD_MANUAL,		/**< a control request asked for a specific rate. */
	NB_TIERS_DONE,		/**< the UART capability probe already ran. */
	NB_MISMATCH_LOG,	/**< a one-shot log about an incompatible peer. */
};

/** @brief The driver private of one link, defined below. */
struct nb_net;

/**
 * @brief One physical link under the protocol engine.
 *
 * The engine reaches the line through this table and nothing else, so the serdev UART
 * binding and the SPI target binding differ by the table alone: the same scheduler,
 * the same credit windows and the same frames drive either one. room(), write() and
 * wait_idle() are called from the work item, which is the only context that may sleep;
 * a phy's receive path runs wherever the bus delivers bytes and may not.
 */
struct nb_phy_ops {
	const char	*name;	/**< as it appears in the log and to nbctl. */
	bool		spi;	/**< the SPI phy: carries NB_FEATURE_SPI, has no rate ladder. */
	u32		rate;	/**< bit/s for a phy that never changes rate. */
	/** @brief Bytes the line can take right now without waiting. */
	size_t		(*room)(struct nb_net *nb);
	/** @brief Hand @p len bytes to the line, return how many it took. */
	ssize_t		(*write)(struct nb_net *nb, const u8 *data, size_t len);
	/** @brief Sleep until the line has taken everything, up to @p timeout jiffies. */
	void		(*wait_idle)(struct nb_net *nb, unsigned long timeout);
	/** @brief Forget what the line still holds; used when the session drops. */
	void		(*flush)(struct nb_net *nb);
	/** @brief NULL on a phy with no rate to switch, else move it to @p rate. */
	int		(*set_baud)(struct nb_net *nb, u32 rate);
};

/** @brief Decoded frame handed to the link layer. */
struct nb_frame {
	u8	 type;		/**< enum nb_frame_type. */
	u8	 chan;
	u8	 flags;
	u16	 req_id;
	u16	 len;
	const u8	*payload;
};

/** @brief Streaming COBS/CRC-32C decoder with resynchronisation. */
struct nb_decoder {
	u8	 enc[NB_MAX_ENCODED_WIRE];
	u8	 dec[NB_MAX_FRAME];
	size_t	 enc_len;
	bool	 over;
	u32	 frames;
	u32	 crc_errors;
	u32	 oversize;
	void	(*cb)(void *ctx, const struct nb_frame *f);
	void	 *cb_ctx;
};

/** @brief One encoded frame waiting for the line. */
struct nb_slot {
	u8	 data[NB_MAX_ENCODED_WIRE];
	u16	 len;		/**< bytes ready in data[], 0 when the slot is free. */
	u16	 off;		/**< bytes already handed to the UART. */
	u16	 cost;		/**< credit bytes to charge, 0 for control frames. */
	u16	 bytes;		/**< payload bytes carried, for netdev statistics. */
};

/** @brief Last Wi-Fi association report from the bridge. */
struct nb_wifi {
	bool	 up;
	u8	 state;		/**< enum nb_wifi_state. */
	s8	 rssi;
	u8	 channel;
	u8	 reason;	/**< deassociation reason while down. */
	u8	 bssid[ETH_ALEN];
	u8	 sta_mac[ETH_ALEN];
	char	 ssid[33];
	char	 ip[16];
};

/**
 * @brief Severity carried in a peer Log frame.
 *
 * Ascending, matching what the bridge firmware stamps and what the userspace
 * host maps onto syslog priorities, so both hosts classify a line identically.
 */
enum nb_peer_log_level {
	NB_PLOG_VERBOSE = 0,
	NB_PLOG_DEBUG   = 1,
	NB_PLOG_INFO    = 2,
	NB_PLOG_WARN    = 3,
	NB_PLOG_ERROR   = 4,
};

/** @brief One peer log line staged for the kernel log. */
struct nb_logline {
	u8	 level;		/**< enum nb_peer_log_level. */
	u8	 len;
	char	 text[NB_PEER_LOG_MAX];
};

/** @brief Driver private attached to the netdev. */
struct nb_net {
	struct net_device	*netdev;
	const struct nb_phy_ops	*phy;
	void			*phy_priv;	/**< owned by the phy binding. */
	struct workqueue_struct	*wq;
	struct delayed_work	dwork;
	spinlock_t		lock;	/**< link state, slots and counters */
	struct mutex		ctrl;	/**< one outstanding control request */
	wait_queue_head_t	resp_wq;

	struct nb_decoder	dec;
	unsigned long		state;

	struct nb_slot		txq[NB_TX_SLOTS];
	u8			tx_head;
	u8			tx_tail;
	u8			tx_count;
	/** @brief Assembly buffer for the encoder, reached only with nb->lock held. */
	u8			tx_frame[NB_MAX_FRAME];
	/** Work-owned copy handed to the sleeping UART write. */
	u8			drain[NB_MAX_ENCODED_WIRE];
	/** Peer log lines staged in the receive callback, printed by the work. */
	struct nb_logline	logq[NB_LOG_SLOTS];
	u8			log_head;
	u8			log_tail;

	/* Link state, protected by lock. */
	unsigned long		last_rx;
	unsigned long		last_hello;
	unsigned long		last_ping;
	unsigned long		last_window;
	unsigned long		ready_at;
	unsigned long		settle_until;
	unsigned long		last_err_log;
	u32			settle_crc;
	u32			settle_over;
	u16			tx_credit;
	u16			rx_outstanding;
	u16			next_req_id;
	u16			pending_req_id;
	bool			resp_pending;
	u8			resp_status;
	u8			resp_buf[NB_RESP_MAX];
	u16			resp_len;
	u16			features;
	u16			peer_features;
	u8			peer_proto_version;
	u8			mismatch_reason;	/**< 1 version, 2 physical link. */
	u32			peer_fw;	/* major<<16 | minor<<8 | patch. */
	u8			needs_provisioning;

	/* Line rate, work-owned. */
	u32			baud;
	bool			auto_baud;
	/** Rate a manual request asked for, and what the work made of it. */
	u32			baud_want;
	int			baud_result;
	u8			tier[NB_BAUD_LADDER_COUNT];
	u8			tier_count;
	u8			tier_next;

	struct nb_wifi		wifi;
	u8			fixed_mac[ETH_ALEN];
	bool			has_fixed_mac;

	/** Provisioning kept in RAM so a bridge reboot can be survived. */
	char			cfg_ssid[33];
	char			cfg_pass[65];
	u8			cfg_ssid_len;
	u8			cfg_pass_len;
	bool			cfg_valid;

	/* Framing and buffer statistics, protected by lock. */
	u32			rx_frames;
	u32			tx_frames;
	u32			pongs;
	u32			crc_errors;
	u32			oversize;
	u32			fifo_drops;
	u32			log_drops;
	u32			credit_stalls;
	u32			restarts;
	u32			last_crc;	/**< crc_errors at the last report. */
	u32			last_oversize;	/**< oversize at the last report. */
	struct rtnl_link_stats64	lstats;
};

/** @brief true once remove() has begun. */
static inline bool nb_is_stopping(const struct nb_net *nb)
{
	return test_bit(NB_STOPPING, &nb->state);
}

/** @brief true while the peer answers heartbeats. */
static inline bool nb_is_ready(const struct nb_net *nb)
{
	return test_bit(NB_READY, &nb->state);
}

/* nb_codec.c */
void nb_crc32c_build(void);
u32 nb_crc32c(const u8 *data, size_t len);
size_t nb_cobs_encode(const u8 *src, size_t len, u8 *dst, size_t cap);
bool nb_cobs_decode(const u8 *src, size_t len, u8 *dst, size_t cap, size_t *out_len);
size_t nb_encode_frame(u8 *scratch, u8 type, u8 chan, u8 flags, u16 req_id,
		       const u8 *payload, u16 len, u8 *out, size_t cap);
void nb_decoder_reset(struct nb_decoder *d);
void nb_decoder_feed(struct nb_decoder *d, const u8 *data, size_t len);

/* nb_link.c */
void nb_on_frame(void *ctx, const struct nb_frame *f);
void nb_kick(struct nb_net *nb);
int nb_send(struct nb_net *nb, u8 type, u8 chan, u8 flags, u16 req_id,
	    const u8 *payload, u16 len, u16 cost);
void nb_rx_bytes(struct nb_net *nb, const u8 *data, size_t len);
void nb_link_service(struct nb_net *nb);
void nb_link_reschedule(struct nb_net *nb);
int nb_control(struct nb_net *nb, u8 op, const u8 *payload, u16 len,
	       u8 *resp, size_t *resp_len);
int nb_control_timeout(struct nb_net *nb, u8 op, const u8 *payload, u16 len,
		       u8 *resp, size_t *resp_len, unsigned int timeout_ms);
int nb_store_credentials(struct nb_net *nb, const char *ssid, size_t ssid_len,
			 const char *pass, size_t pass_len);
int nb_provision(struct nb_net *nb);
void nb_link_wifi_status(struct nb_net *nb, const u8 *body, size_t len);
int nb_link_baud_request(struct nb_net *nb, u32 rate);

/* nb_net.c */
extern const struct net_device_ops nb_netdev_ops;
/** @brief Device tree match shared by both bindings; the bus tells them apart. */
extern const struct of_device_id nb_of_match[];

struct nb_net *nb_net_alloc(struct device *parent, const char *wq_name,
			    const struct nb_phy_ops *phy, void *phy_priv);
int nb_net_register(struct nb_net *nb);
void nb_net_quiesce(struct nb_net *nb);
void nb_net_release(struct nb_net *nb);
void nb_net_adopt_mac(struct nb_net *nb, const u8 *mac);

/* nb_serdev.c and nb_spi.c: one binding per physical link, declared real only when the
 * Makefile added that object. A board uses one line, so the binding it did not get
 * contributes a stub rather than a link error. The target half of the SPI API, and with
 * it spi_target_abort(), lives under CONFIG_SPI_SLAVE rather than CONFIG_SPI. */
#ifdef NB_UART_BINDING
int nb_serdev_register(void);
void nb_serdev_unregister(void);
#else
static inline int nb_serdev_register(void)
{
	return 0;
}

static inline void nb_serdev_unregister(void)
{
}
#endif

#ifdef NB_SPI_BINDING
int nb_spi_register(void);
void nb_spi_unregister(void);
#else
static inline int nb_spi_register(void)
{
	return 0;
}

static inline void nb_spi_unregister(void)
{
}
#endif

/* nb_genl.c */
int nb_genl_register(void);
void nb_genl_unregister(void);
void nb_genl_notify(struct nb_net *nb, enum nb_genl_event event);

#endif /* NETBRIDGE_KMOD_H */
