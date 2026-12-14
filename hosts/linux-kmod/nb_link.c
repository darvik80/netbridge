// SPDX-License-Identifier: MIT
/**
 * @file nb_link.c
 * @brief netlink engine of the kernel host: handshake, credit windows,
 *        heartbeats, control requests and the baud ladder.
 *
 * The state machine mirrors hosts/linux/net/link_engine.cpp so the bridge cannot
 * tell a kernel host from the userspace daemon. Encoded frames wait in a slot ring
 * and are handed to the line by the work item, the only context allowed to sleep or
 * to change the line rate. The line is reached only through &nb_phy_ops, so the same
 * engine drives a serdev UART and an SPI target; a phy without a set_baud() simply
 * has no ladder to walk. The receive callback runs in bus context, which is atomic
 * for both transports, so it never sleeps, never prints and never takes the RTNL:
 * everything that needs those is recorded in nb->state for the work item to apply.
 */

#include <linux/delay.h>
#include <linux/etherdevice.h>
#include <linux/jiffies.h>
#include <linux/netdevice.h>
#include <linux/skbuff.h>
#include <linux/string.h>

#include "netbridge.h"

static void nb_link_tick(struct nb_net *nb);
static void nb_tx_drain(struct nb_net *nb);
static int nb_set_baud(struct nb_net *nb, u32 rate);

/* -------------------------------------------------------------------- transmit */

/** @brief Forget everything in flight; caller holds nb->lock. */
static void nb_flush_tx(struct nb_net *nb)
{
	unsigned int i;

	for (i = 0; i < NB_TX_SLOTS; ++i)
		nb->txq[i].len = 0;
	nb->tx_head = 0;
	nb->tx_tail = 0;
	nb->tx_count = 0;
}

/**
 * @brief Encode a frame straight into the next free slot.
 * @param cost	Credit bytes to charge when the frame reaches the line; 0 for
 *		control traffic, which the credit window does not gate.
 *
 * Caller holds nb->lock.
 */
static int nb_queue(struct nb_net *nb, u8 type, u8 chan, u8 flags, u16 req_id,
		    const u8 *payload, u16 len, u16 cost)
{
	struct nb_slot *slot;
	size_t n;

	if (nb->tx_count >= NB_TX_SLOTS)
		return -ENOSPC;

	slot = &nb->txq[nb->tx_tail];
	n = nb_encode_frame(nb->tx_frame, type, chan, flags, req_id, payload, len,
			    slot->data, sizeof(slot->data));
	if (n == 0u)
		return -EIO;

	slot->len = (u16)n;
	slot->off = 0;
	slot->cost = cost;
	slot->bytes = len;
	nb->tx_tail = (u8)((nb->tx_tail + 1u) % NB_TX_SLOTS);
	++nb->tx_count;

	return 0;
}

/** @brief Queue a credit grant; caller holds nb->lock. */
static void nb_queue_window(struct nb_net *nb)
{
	u8 payload[2];

	nb_put_u16(payload, NB_RX_WINDOW_BYTES);
	if (nb_queue(nb, NB_TYPE_WINDOW, NB_CHAN_CONTROL, 0, 0, payload,
		     sizeof(payload), 0))
		++nb->fifo_drops;
}

/**
 * @brief Ask for the next scheduler pass as soon as possible.
 *
 * The workqueue pointer is read under the lock because teardown clears it: a control
 * request that was already in flight when remove() began must not queue onto a work
 * queue that is being destroyed.
 */
void nb_kick(struct nb_net *nb)
{
	unsigned long irqf;

	spin_lock_irqsave(&nb->lock, irqf);
	if (nb->wq && !nb_is_stopping(nb))
		mod_delayed_work(nb->wq, &nb->dwork, 0);
	spin_unlock_irqrestore(&nb->lock, irqf);
}

int nb_send(struct nb_net *nb, u8 type, u8 chan, u8 flags, u16 req_id,
	    const u8 *payload, u16 len, u16 cost)
{
	unsigned long irqf;
	int ret;

	spin_lock_irqsave(&nb->lock, irqf);
	if (nb_is_stopping(nb)) {
		spin_unlock_irqrestore(&nb->lock, irqf);
		return -ENODEV;
	}
	ret = nb_queue(nb, type, chan, flags, req_id, payload, len, cost);
	if (ret)
		++nb->fifo_drops;
	spin_unlock_irqrestore(&nb->lock, irqf);

	if (!ret)
		nb_kick(nb);

	return ret;
}

/** @brief Open (or reopen) the session with the bridge; caller holds nb->lock. */
static void nb_queue_hello(struct nb_net *nb)
{
	u8 body[5];

	body[0] = NB_VERSION;
	nb_put_u16(&body[1], NB_DEFAULT_MAX_FRAME);
	nb_put_u16(&body[3], nb->features);
	if (nb_queue(nb, NB_TYPE_HELLO, NB_CHAN_CONTROL, 0, 0, body,
		     sizeof(body), 0))
		++nb->fifo_drops;
}

/* --------------------------------------------------------------------- receive */

/**
 * @brief Answer a bridge that handshakes from its side.
 *
 * The engine accepts HELLO as well as sending it: a firmware that comes back up
 * during a live session restarts its half of the handshake, and its RAM, with any
 * credentials only held there, goes with it. Caller holds nb->lock.
 */
static void nb_handle_hello(struct nb_net *nb, const struct nb_frame *f)
{
	u8 ack[10];
	u16 peer_features;
	u8 version;

	if (f->len < sizeof(struct nb_hello))
		return;
	version = f->payload[0];
	peer_features = nb_get_u16(f->payload + 3);
	if (version != NB_VERSION) {
		nb->mismatch_reason = 1;
		nb->peer_proto_version = version;
		__set_bit(NB_MISMATCH_LOG, &nb->state);
		return;
	}
	/* The frames are the same on either line, so a disagreement about which one is
	 * under the bridge is worth a warning rather than a refusal: it usually means a
	 * cable moved, and the link still carries traffic. */
	if (((peer_features & NB_FEATURE_SPI) != 0u) != nb->phy->spi) {
		nb->mismatch_reason = 2u;
		__set_bit(NB_MISMATCH_LOG, &nb->state);
	}

	nb->peer_features = peer_features;
	nb->peer_proto_version = version;

	ack[0] = NB_VERSION;
	nb_put_u16(&ack[1], NB_DEFAULT_MAX_FRAME);
	nb_put_u16(&ack[3], nb->features);
	ack[5] = NB_FW_MAJOR;
	ack[6] = NB_FW_MINOR;
	ack[7] = NB_FW_PATCH;
	ack[8] = NB_RESET_UNKNOWN;
	ack[9] = 0u;
	if (nb_queue(nb, NB_TYPE_HELLO_ACK, NB_CHAN_CONTROL, 0, 0, ack,
		     sizeof(ack), 0))
		++nb->fifo_drops;

	if (test_and_set_bit(NB_READY, &nb->state)) {
		__set_bit(NB_PEER_RESTART, &nb->state);
		return;
	}
	__set_bit(NB_PEER_INITIATED, &nb->state);
	__set_bit(NB_LINK_LOG, &nb->state);
	nb->last_ping = jiffies;
	nb->last_window = jiffies;
	nb->ready_at = jiffies;
	nb->rx_outstanding = NB_RX_WINDOW_BYTES;
	nb_queue_window(nb);
}

/** @brief Caller holds nb->lock. */
static void nb_handle_hello_ack(struct nb_net *nb, const struct nb_frame *f)
{
	u16 peer_features;
	u8 version;

	if (f->len < sizeof(struct nb_hello_ack))
		return;
	version = f->payload[0];
	peer_features = nb_get_u16(f->payload + 3);
	if (version != NB_VERSION) {
		nb->mismatch_reason = 1;
		nb->peer_proto_version = version;
		__set_bit(NB_MISMATCH_LOG, &nb->state);
		return;
	}
	if (((peer_features & NB_FEATURE_SPI) != 0u) != nb->phy->spi) {
		nb->mismatch_reason = 2u;
		__set_bit(NB_MISMATCH_LOG, &nb->state);
	}

	nb->peer_features = peer_features;
	nb->peer_proto_version = version;
	nb->peer_fw = ((u32)f->payload[5] << 16) | ((u32)f->payload[6] << 8) |
		      f->payload[7];
	nb->needs_provisioning = f->payload[9];

	if (test_and_set_bit(NB_READY, &nb->state))
		return;

	__clear_bit(NB_PEER_INITIATED, &nb->state);
	__set_bit(NB_LINK_LOG, &nb->state);
	nb->last_ping = jiffies;
	nb->last_window = jiffies;
	nb->ready_at = jiffies;
	nb->rx_outstanding = NB_RX_WINDOW_BYTES;
	nb_queue_window(nb);
}

/** @brief Caller holds nb->lock. */
static void nb_handle_evt(struct nb_net *nb, const struct nb_frame *f)
{
	const u8 *p = f->payload;
	u8 n;

	if (f->len < 1u)
		return;

	switch (p[0]) {
	case NB_EVT_UP: {
		const struct nb_evt_up *up = (const struct nb_evt_up *)(p + 1);

		if (f->len < 1u + sizeof(*up))
			return;
		nb->wifi.up = true;
		nb->wifi.state = NB_WIFI_CONNECTED;
		nb->wifi.rssi = up->rssi;
		nb->wifi.channel = up->channel;
		memcpy(nb->wifi.bssid, up->bssid, ETH_ALEN);
		memcpy(nb->wifi.sta_mac, up->sta_mac, ETH_ALEN);
		n = min_t(u8, up->ssid_len, (u8)(sizeof(nb->wifi.ssid) - 1u));
		memcpy(nb->wifi.ssid, up->ssid, n);
		nb->wifi.ssid[n] = '\0';
		__set_bit(NB_CARRIER_UP, &nb->state);
		break;
	}
	case NB_EVT_DOWN:
		nb->wifi.up = false;
		nb->wifi.state = NB_WIFI_IDLE;
		nb->wifi.reason = f->len >= 2u ? p[1] : 0u;
		__set_bit(NB_CARRIER_DOWN, &nb->state);
		break;
	case NB_EVT_LOG_DROP:
		if (f->len >= 3u)
			nb->log_drops = nb_get_u16(p + 1);
		break;
	default:
		break;
	}
}

/** @brief Caller holds nb->lock. */
static void nb_handle_resp(struct nb_net *nb, const struct nb_frame *f)
{
	if (!nb->resp_pending || f->req_id != nb->pending_req_id || f->len < 1u)
		return;

	nb->resp_status = f->payload[0];
	nb->resp_len = min_t(u16, f->len - 1u, NB_RESP_MAX);
	memcpy(nb->resp_buf, f->payload + 1, nb->resp_len);
	nb->resp_pending = false;
	wake_up(&nb->resp_wq);
}

/**
 * @brief Stage a forwarded bridge log line; caller holds nb->lock.
 *
 * The line is copied out of the decoder buffer and printed by the work item,
 * which is the only context allowed to log without rate-distorting the link.
 */
static void nb_handle_log(struct nb_net *nb, const struct nb_frame *f)
{
	struct nb_logline *line;
	u8 n;

	if (f->len < 2u)
		return;
	if ((u8)(nb->log_head - nb->log_tail) >= NB_LOG_SLOTS) {
		++nb->log_drops;
		return;
	}

	line = &nb->logq[nb->log_head % NB_LOG_SLOTS];
	n = min_t(u8, (u8)(f->len - 1u), NB_PEER_LOG_MAX);
	line->level = f->payload[0];
	line->len = n;
	memcpy(line->text, f->payload + 1, n);
	nb->log_head = (u8)(nb->log_head + 1u);
}

/**
 * @brief Deliver one bridged frame and refresh its credit.
 *
 * The payload lives in the decoder buffer, so it is copied into the skb before
 * the next bytes are fed. netif_rx() is safe from the bus callback, which is atomic
 * on both phyes, so the frame needs no hand-off queue of its own. Caller holds
 * nb->lock.
 */
static void nb_handle_data(struct nb_net *nb, const struct nb_frame *f)
{
	struct sk_buff *skb;

	nb->rx_outstanding = nb->rx_outstanding > f->len ?
		nb->rx_outstanding - f->len : 0;
	if (nb->rx_outstanding <= NB_RX_WINDOW_BYTES / 2u) {
		nb->rx_outstanding = NB_RX_WINDOW_BYTES;
		nb_queue_window(nb);
	}
	if (f->len < ETH_HLEN) {
		++nb->lstats.rx_length_errors;
		return;
	}

	skb = netdev_alloc_skb_ip_align(nb->netdev, f->len);
	if (!skb) {
		++nb->lstats.rx_dropped;
		return;
	}
	skb_put_data(skb, f->payload, f->len);
	skb->protocol = eth_type_trans(skb, nb->netdev);
	++nb->lstats.rx_packets;
	nb->lstats.rx_bytes += f->len;
	netif_rx(skb);
}

/** @brief Frame sink of the decoder; runs with nb->lock held. */
void nb_on_frame(void *ctx, const struct nb_frame *f)
{
	struct nb_net *nb = ctx;

	if (nb_is_stopping(nb))
		return;

	nb->last_rx = jiffies;
	++nb->rx_frames;

	switch (f->type) {
	case NB_TYPE_HELLO:
		nb_handle_hello(nb, f);
		break;
	case NB_TYPE_HELLO_ACK:
		nb_handle_hello_ack(nb, f);
		break;
	case NB_TYPE_DATA:
		if (f->chan == NB_CHAN_DATA)
			nb_handle_data(nb, f);
		break;
	case NB_TYPE_WINDOW:
		if (f->len >= 2u)
			nb->tx_credit = nb_get_u16(f->payload);
		break;
	case NB_TYPE_PING:
		if (nb_queue(nb, NB_TYPE_PONG, NB_CHAN_CONTROL, 0, f->req_id,
			     f->payload, f->len, 0))
			++nb->fifo_drops;
		break;
	case NB_TYPE_PONG:
		++nb->pongs;
		break;
	case NB_TYPE_RESET:
		__set_bit(NB_PEER_RESET, &nb->state);
		break;
	case NB_TYPE_REQ:
		/* The host answers nothing on its own; say so instead of timing the
		 * bridge out on a request nobody claims. */
		{
			static const u8 unsupported = NB_STATUS_UNSUPPORTED;

			if (nb_queue(nb, NB_TYPE_RESP, NB_CHAN_CONTROL, 0, f->req_id,
				     &unsupported, 1, 0))
				++nb->fifo_drops;
		}
		break;
	case NB_TYPE_RESP:
		nb_handle_resp(nb, f);
		break;
	case NB_TYPE_EVT:
		nb_handle_evt(nb, f);
		break;
	case NB_TYPE_LOG:
		nb_handle_log(nb, f);
		break;
	default:
		break;
	}
}

void nb_rx_bytes(struct nb_net *nb, const u8 *data, size_t len)
{
	unsigned long irqf;
	u32 crc_before, over_before, frames_before;
	bool busy;

	spin_lock_irqsave(&nb->lock, irqf);
	if (nb_is_stopping(nb)) {
		spin_unlock_irqrestore(&nb->lock, irqf);
		return;
	}

	frames_before = nb->dec.frames;
	crc_before = nb->dec.crc_errors;
	over_before = nb->dec.oversize;
	nb_decoder_feed(&nb->dec, data, len);
	nb->crc_errors = nb->dec.crc_errors;
	nb->oversize = nb->dec.oversize;
	/* A decoded frame means a reply is waiting in the slot ring, and framing
	 * errors mean the work item has to report them; both are worth a pass now
	 * instead of at the end of the idle period. */
	busy = nb->dec.frames != frames_before || nb->dec.crc_errors != crc_before ||
		nb->dec.oversize != over_before || nb->tx_count != 0u;
	spin_unlock_irqrestore(&nb->lock, irqf);

	if (busy)
		nb_kick(nb);
}

/* ---------------------------------------------------------------- link sessions */

/** @brief Drop the negotiated link without touching the line rate. */
static void nb_quiesce(struct nb_net *nb)
{
	unsigned long irqf;

	spin_lock_irqsave(&nb->lock, irqf);
	clear_bit(NB_READY, &nb->state);
	clear_bit(NB_BAUD_SETTLING, &nb->state);
	clear_bit(NB_MISMATCH_LOG, &nb->state);
	nb->tx_credit = NB_RX_WINDOW_BYTES;
	nb->rx_outstanding = NB_RX_WINDOW_BYTES;
	nb->resp_pending = false;
	nb->last_hello = 0;
	nb->last_window = 0;
	nb_flush_tx(nb);
	nb_decoder_reset(&nb->dec);
	spin_unlock_irqrestore(&nb->lock, irqf);
	wake_up(&nb->resp_wq);
}

/** @brief Tear the session down, park the line at the boot rate and log once. */
static void nb_link_down(struct nb_net *nb, const char *reason)
{
	unsigned long irqf;
	bool was_ready = test_bit(NB_READY, &nb->state);

	nb_quiesce(nb);
	nb->phy->flush(nb);

	/* A phy with no rate to change never left its boot speed, so there is no ladder
	 * position to park. */
	if (nb->phy->set_baud) {
		if (nb->baud != NB_DEFAULT_BAUD && nb_set_baud(nb, NB_DEFAULT_BAUD))
			netdev_warn(nb->netdev, "netlink: cannot return to %u baud\n",
				    NB_DEFAULT_BAUD);
		nb->baud = NB_DEFAULT_BAUD;
	}

	spin_lock_irqsave(&nb->lock, irqf);
	nb->wifi.up = false;
	nb->wifi.state = NB_WIFI_IDLE;
	nb->tier_next = 0;
	if (was_ready)
		++nb->restarts;
	clear_bit(NB_BAUD_TRIED, &nb->state);
	clear_bit(NB_CARRIER_UP, &nb->state);
	spin_unlock_irqrestore(&nb->lock, irqf);

	if (test_and_clear_bit(NB_TX_XOFF, &nb->state))
		netif_wake_queue(nb->netdev);
	netif_carrier_off(nb->netdev);

	if (was_ready) {
		nb_genl_notify(nb, NB_GENL_EVENT_LINK_DOWN);
		netdev_info(nb->netdev, "netlink: link down (%s)\n", reason);
	}
}

/**
 * @brief Drive the engine until the peer answers a heartbeat again.
 *
 * The baud ladder runs inside the work item, so the handshake it has to wait for
 * is advanced by hand here.
 */
static bool nb_wait_ready(struct nb_net *nb, unsigned int timeout_ms)
{
	unsigned long until = jiffies + msecs_to_jiffies(timeout_ms);

	while (!nb_is_stopping(nb)) {
		nb_link_tick(nb);
		nb_tx_drain(nb);
		if (nb_is_ready(nb))
			return true;
		if (time_after_eq(jiffies, until))
			return false;
		usleep_range(2000, 3000);
	}

	return false;
}

/* ----------------------------------------------------------------------- timers */

/**
 * @brief One scheduler pass of the link-layer timers.
 *
 * Queues the HELLO retries, the heartbeat and the window refresh, and takes the
 * link down when the peer has gone quiet; a pass runs in work context only, which
 * is what lets it drop the session and log here.
 */
static void nb_link_tick(struct nb_net *nb)
{
	unsigned long irqf, now = jiffies;
	bool lost = false;
	u32 token;
	u8 ping[4];

	spin_lock_irqsave(&nb->lock, irqf);
	if (nb_is_stopping(nb)) {
		spin_unlock_irqrestore(&nb->lock, irqf);
		return;
	}
	if (!nb_is_ready(nb)) {
		if (time_after_eq(now, nb->last_hello + msecs_to_jiffies(NB_HELLO_MS))) {
			nb->last_hello = now;
			nb_queue_hello(nb);
		}
	} else if (time_after_eq(now, nb->last_rx + msecs_to_jiffies(NB_SILENCE_MS))) {
		lost = true;
	} else {
		if (time_after_eq(now, nb->last_ping + msecs_to_jiffies(NB_PING_MS))) {
			token = NB_PING_TOKEN;
			nb_put_u32(ping, token);
			nb->last_ping = now;
			if (nb_queue(nb, NB_TYPE_PING, NB_CHAN_CONTROL, 0, 0, ping,
				     sizeof(ping), 0))
				++nb->fifo_drops;
		}
		if (test_and_clear_bit(NB_WINDOW_PENDING, &nb->state) ||
		    time_after_eq(now, nb->last_window + msecs_to_jiffies(NB_WINDOW_MS))) {
			nb->rx_outstanding = NB_RX_WINDOW_BYTES;
			nb->last_window = now;
			nb_queue_window(nb);
		}
	}
	spin_unlock_irqrestore(&nb->lock, irqf);

	if (lost)
		nb_link_down(nb, "peer silent");
}

/* --------------------------------------------------------------------- tx drain */

/**
 * @brief Count a drain pass where the line took nothing.
 * @return true once the line has refused the engine often enough to stop the queue.
 *
 * Whether the phy said so to a room query or in the count of a write, the scheduler has
 * the same problem, so the patience lives here rather than in the phy that reports it.
 */
static bool nb_line_stalled(struct nb_net *nb, unsigned int *stalls)
{
	++*stalls;
	if (*stalls <= NB_DRAIN_STALLS)
		return false;

	netdev_warn(nb->netdev, "netlink: %s TX stalled\n", nb->phy->name);
	if (!test_and_set_bit(NB_TX_XOFF, &nb->state))
		netif_stop_queue(nb->netdev);

	return true;
}

/**
 * @brief Hand queued frames to the line, sleeping only on the device itself.
 *
 * The slot data is copied out before the lock drops so a concurrent producer
 * cannot rewrite bytes that are mid-write.
 */
static void nb_tx_drain(struct nb_net *nb)
{
	unsigned int stalls = 0;

	for (;;) {
		unsigned long irqf;
		struct nb_slot *slot;
		size_t room, n;
		int written;
		bool wake = false;

		if (nb_is_stopping(nb))
			return;

		spin_lock_irqsave(&nb->lock, irqf);
		if (nb->tx_count == 0u) {
			wake = test_bit(NB_TX_XOFF, &nb->state);
			if (wake)
				clear_bit(NB_TX_XOFF, &nb->state);
			spin_unlock_irqrestore(&nb->lock, irqf);
			if (wake)
				netif_wake_queue(nb->netdev);
			return;
		}
		slot = &nb->txq[nb->tx_head];
		if (nb->tx_credit < slot->cost) {
			++nb->credit_stalls;
			if (!test_and_set_bit(NB_TX_XOFF, &nb->state))
				netif_stop_queue(nb->netdev);
			spin_unlock_irqrestore(&nb->lock, irqf);
			return;
		}
		if (slot->off == 0u) {
			nb->tx_credit = (u16)(nb->tx_credit - slot->cost);
			++nb->tx_frames;
			nb->lstats.tx_bytes += slot->bytes;
		}
		n = min_t(size_t, sizeof(nb->drain), (size_t)(slot->len - slot->off));
		memcpy(nb->drain, slot->data + slot->off, n);
		spin_unlock_irqrestore(&nb->lock, irqf);

		room = nb->phy->room(nb);
		if (room < n)
			n = room;

		written = nb->phy->write(nb, nb->drain, n);
		if (written <= 0) {
			if (nb_line_stalled(nb, &stalls))
				return;
			nb->phy->wait_idle(nb, HZ);
			continue;
		}
		stalls = 0;

		spin_lock_irqsave(&nb->lock, irqf);
		/* tx_head may have moved under a link reset while this write slept, so
		 * the slot is looked up again before its offsets are touched. */
		slot = &nb->txq[nb->tx_head];
		slot->off += (u16)written;
		if (slot->off >= slot->len) {
			slot->len = 0;
			slot->cost = 0;
			slot->bytes = 0;
			nb->tx_head = (u8)((nb->tx_head + 1u) % NB_TX_SLOTS);
			--nb->tx_count;
			wake = nb->tx_count < NB_TX_SLOTS - NB_TX_LOW_SLOTS &&
				test_bit(NB_TX_XOFF, &nb->state);
			if (wake)
				clear_bit(NB_TX_XOFF, &nb->state);
		}
		spin_unlock_irqrestore(&nb->lock, irqf);
		if (wake)
			netif_wake_queue(nb->netdev);
	}
}

/* ---------------------------------------------------------------------- control */

/**
 * @brief Send one request frame and wait for the matching response.
 * @return the peer status code on completion, or a negative errno when the link
 *	   or the caller went away.
 */
static int nb_request(struct nb_net *nb, u8 type, const u8 *body, u16 body_len,
		      u8 *resp, size_t *resp_len, unsigned int timeout_ms)
{
	unsigned long irqf, until;
	u16 req_id;
	size_t rlen = 0;
	int ret, status = NB_STATUS_NO_LINK;

	if (nb_is_stopping(nb))
		return -ENOLINK;

	mutex_lock(&nb->ctrl);

	spin_lock_irqsave(&nb->lock, irqf);
	if (!nb_is_ready(nb) || nb->resp_pending) {
		spin_unlock_irqrestore(&nb->lock, irqf);
		mutex_unlock(&nb->ctrl);
		return -ENOTCONN;
	}
	req_id = nb->next_req_id++;
	if (nb->next_req_id == 0u)
		nb->next_req_id = 1u;
	nb->pending_req_id = req_id;
	nb->resp_pending = true;
	nb->resp_len = 0;
	nb->resp_status = NB_STATUS_TIMEOUT;
	ret = nb_queue(nb, type, NB_CHAN_CONTROL, 0, req_id, body, body_len, 0);
	spin_unlock_irqrestore(&nb->lock, irqf);

	if (ret) {
		spin_lock_irqsave(&nb->lock, irqf);
		nb->resp_pending = false;
		spin_unlock_irqrestore(&nb->lock, irqf);
		mutex_unlock(&nb->ctrl);
		return -ENOBUFS;
	}

	until = jiffies + msecs_to_jiffies(timeout_ms);
	for (;;) {
		nb_kick(nb);
		ret = wait_event_interruptible_timeout(nb->resp_wq,
						      !READ_ONCE(nb->resp_pending),
						      msecs_to_jiffies(20));
		if (ret > 0 && !READ_ONCE(nb->resp_pending)) {
			ret = 0;
			break;
		}
		if (nb_is_stopping(nb)) {
			ret = -EINTR;
			break;
		}
		if (time_after_eq(jiffies, until)) {
			ret = -ETIMEDOUT;
			break;
		}
	}

	spin_lock_irqsave(&nb->lock, irqf);
	if (ret == 0) {
		status = nb->resp_status;
		rlen = nb->resp_len;
		if (resp && resp_len) {
			rlen = min_t(size_t, rlen, *resp_len);
			memcpy(resp, nb->resp_buf, rlen);
		} else {
			rlen = 0;
		}
	}
	nb->resp_pending = false;
	spin_unlock_irqrestore(&nb->lock, irqf);

	if (resp_len)
		*resp_len = rlen;
	mutex_unlock(&nb->ctrl);

	return ret < 0 ? ret : status;
}

int nb_control_timeout(struct nb_net *nb, u8 op, const u8 *payload, u16 len,
		       u8 *resp, size_t *resp_len, unsigned int timeout_ms)
{
	u8 body[NB_BODY_MAX];

	if (len > NB_BODY_MAX - 1u)
		return -EINVAL;
	body[0] = op;
	if (len != 0u)
		memcpy(body + 1, payload, len);

	return nb_request(nb, NB_TYPE_REQ, body, len + 1u, resp, resp_len,
			  timeout_ms);
}

int nb_control(struct nb_net *nb, u8 op, const u8 *payload, u16 len,
	       u8 *resp, size_t *resp_len)
{
	return nb_control_timeout(nb, op, payload, len, resp, resp_len,
				  NB_REQUEST_MS);
}

/** @brief Replay the stored Wi-Fi credentials onto a bridge that lost them. */
int nb_provision(struct nb_net *nb)
{
	u8 body[3u + 32u + 64u];
	u16 len;
	int st;

	if (!nb->cfg_valid)
		return -ENOENT;

	body[0] = nb->cfg_ssid_len;
	memcpy(body + 1, nb->cfg_ssid, nb->cfg_ssid_len);
	body[1 + nb->cfg_ssid_len] = nb->cfg_pass_len;
	if (nb->cfg_pass_len)
		memcpy(body + 2 + nb->cfg_ssid_len, nb->cfg_pass, nb->cfg_pass_len);
	body[2 + nb->cfg_ssid_len + nb->cfg_pass_len] = NB_WIFI_SAVE;
	len = 3u + nb->cfg_ssid_len + nb->cfg_pass_len;

	st = nb_control(nb, NB_OP_WIFI_CONFIG, body, len, NULL, NULL);
	memzero_explicit(body, sizeof(body));

	if (st == NB_STATUS_UNSUPPORTED)
		netdev_warn(nb->netdev,
			    "netlink: bridge does not accept Wi-Fi config, leaving it "
			    "unprovisioned\n");
	else if (st < 0 || st != NB_STATUS_OK)
		netdev_warn(nb->netdev, "netlink: bridge rejected Wi-Fi config (%d)\n",
			    st);

	return st;
}

int nb_store_credentials(struct nb_net *nb, const char *ssid, size_t ssid_len,
			 const char *pass, size_t pass_len)
{
	if (ssid_len == 0u || ssid_len > sizeof(nb->cfg_ssid) - 1u ||
	    pass_len > sizeof(nb->cfg_pass) - 1u)
		return -EINVAL;

	memcpy(nb->cfg_ssid, ssid, ssid_len);
	nb->cfg_ssid[ssid_len] = '\0';
	memcpy(nb->cfg_pass, pass, pass_len);
	nb->cfg_pass[pass_len] = '\0';
	nb->cfg_ssid_len = (u8)ssid_len;
	nb->cfg_pass_len = (u8)pass_len;
	nb->cfg_valid = true;

	return 0;
}

/**
 * @brief Fold a WIFI_STATUS reply into the association the driver publishes.
 *
 * The unsolicited EVT UP carries everything except the address the bridge got from
 * DHCP, so a status query is the only place the interface IP becomes known. The
 * carrier effects stay recorded as state bits: the work item, not the caller, still
 * decides when the netdev and the userspace notification follow.
 */
void nb_link_wifi_status(struct nb_net *nb, const u8 *body, size_t len)
{
	const struct nb_wifi_status_reply *st = (const struct nb_wifi_status_reply *)body;
	unsigned long irqf;
	bool connected;
	u8 n;

	if (len < sizeof(*st))
		return;

	spin_lock_irqsave(&nb->lock, irqf);
	connected = st->state == NB_WIFI_CONNECTED;
	if (connected != nb->wifi.up)
		__set_bit(connected ? NB_CARRIER_UP : NB_CARRIER_DOWN, &nb->state);
	nb->wifi.state = st->state;
	nb->wifi.up = connected;
	nb->wifi.rssi = st->rssi;
	memcpy(nb->wifi.bssid, st->bssid, ETH_ALEN);
	n = min_t(u8, st->ssid_len, (u8)(sizeof(nb->wifi.ssid) - 1u));
	memcpy(nb->wifi.ssid, st->ssid, n);
	nb->wifi.ssid[n] = '\0';
	memcpy(nb->wifi.ip, st->ip, sizeof(nb->wifi.ip));
	nb->wifi.ip[sizeof(nb->wifi.ip) - 1u] = '\0';
	spin_unlock_irqrestore(&nb->lock, irqf);
	nb_kick(nb);
}

/* ------------------------------------------------------------------ baud ladder */

/**
 * @brief Ask the line for a rate and report whether it delivered exactly it.
 *
 * A phy with no set_baud() has one rate and nothing to probe, so that answer comes
 * from here rather than from each caller.
 */
static int nb_set_baud(struct nb_net *nb, u32 rate)
{
	if (!nb->phy->set_baud)
		return -EOPNOTSUPP;

	return nb->phy->set_baud(nb, rate);
}

/**
 * @brief Keep only the ladder tiers this line can actually generate.
 *
 * The ladder rates are exact divisors of the bridge-side 42 MHz USART clock. A
 * 24 MHz Allwinner clock tops out a tier lower, and asking for a rate the serial
 * core clamps would leave the two ends speaking different speeds, so the rate the
 * phy reports back decides which tiers are usable before the peer is involved.
 */
static void nb_baud_tiers(struct nb_net *nb)
{
	const u32 *ladder = nb_baud_ladder();
	unsigned int i;

	nb->tier_count = 0;
	for (i = 0; i < NB_BAUD_LADDER_COUNT; ++i) {
		if (nb_set_baud(nb, ladder[i]))
			continue;
		nb->tier[nb->tier_count++] = (u8)i;
	}
	nb->baud = NB_DEFAULT_BAUD;
	nb_set_baud(nb, NB_DEFAULT_BAUD);

	if (nb->tier_count == 0u) {
		netdev_info(nb->netdev, "netlink: line rate stays at %u baud\n",
			    NB_DEFAULT_BAUD);
		return;
	}
	netdev_info(nb->netdev, "netlink: fastest usable tier is %u baud\n",
		    ladder[nb->tier[nb->tier_count - 1u]]);
}

/**
 * @brief Prove a rate with a burst of large PING/PONG round trips.
 *
 * Every frame lost or corrupted in either direction shows up as a missing PONG, so
 * this exercises the signal path instead of only the idle heartbeat.
 */
static bool nb_probe_rate(struct nb_net *nb, u32 rate)
{
	u8 payload[NB_PROBE_BYTES];
	unsigned int i, sent = 0, acked;
	unsigned long slot;
	u32 pongs0, crc0, over0;
	bool quiet, enough;

	for (i = 0; i < NB_PROBE_BYTES; ++i)
		payload[i] = (u8)(i * 31u + 7u);

	pongs0 = nb->pongs;
	crc0 = nb->dec.crc_errors;
	over0 = nb->dec.oversize;

	for (i = 0; i < NB_PROBE_FRAMES && nb_is_ready(nb); ++i) {
		if (nb_send(nb, NB_TYPE_PING, NB_CHAN_CONTROL, 0, (u16)i,
			    payload, NB_PROBE_BYTES, 0) == 0)
			++sent;
		slot = jiffies;
		while (time_before(jiffies, slot + msecs_to_jiffies(NB_PROBE_SLOT_MS))) {
			nb_tx_drain(nb);
			usleep_range(1000, 1500);
		}
	}
	slot = jiffies;
	while (time_before(jiffies, slot + msecs_to_jiffies(NB_PROBE_TAIL_MS)) &&
	       nb->pongs - pongs0 < sent) {
		nb_tx_drain(nb);
		usleep_range(2000, 2500);
	}

	acked = nb->pongs - pongs0;
	quiet = nb->dec.crc_errors == crc0 && nb->dec.oversize == over0;
	enough = sent >= NB_PROBE_FRAMES * 3u / 4u && acked * 10u >= sent * 9u;
	if (!nb_is_ready(nb) || !quiet || !enough)
		netdev_warn(nb->netdev, "netlink: %u baud probe: %u/%u pongs, %u crc, %s\n",
			    rate, acked, sent, nb->dec.crc_errors - crc0,
			    quiet ? "quiet" : "noisy");

	return nb_is_ready(nb) && quiet && enough;
}

enum nb_switch_result {
	NB_SWITCH_REFUSED,
	NB_SWITCH_LOST,
	NB_SWITCH_READY,
};

static enum nb_switch_result nb_switch_baud(struct nb_net *nb, u32 rate)
{
	u8 req[4];
	int st;

	nb_put_u32(req, rate);
	st = nb_request(nb, NB_TYPE_BAUD, req, sizeof(req), NULL, NULL,
			NB_REQUEST_MS);
	if (st != NB_STATUS_OK)
		return st < 0 ? NB_SWITCH_LOST : NB_SWITCH_REFUSED;

	/* The bridge fully transmits its response before switching, so both ends
	 * change the rate now and meet again in a fresh handshake. */
	msleep(10);
	nb_quiesce(nb);
	if (nb_set_baud(nb, rate)) {
		nb_set_baud(nb, NB_DEFAULT_BAUD);
		return NB_SWITCH_LOST;
	}

	return nb_wait_ready(nb, NB_HANDSHAKE_MS) ? NB_SWITCH_READY : NB_SWITCH_LOST;
}

/** @brief Re-handshake at the boot rate after a tier failed. */
static bool nb_recover_default(struct nb_net *nb)
{
	nb_quiesce(nb);
	/* The peer still sits on the failed rate and hears only noise here; its own
	 * timers bring it back to the default rate. */
	if (nb_set_baud(nb, NB_DEFAULT_BAUD))
		return false;

	return nb_wait_ready(nb, NB_RECOVER_MS);
}

/** @brief Walk the ladder from the fastest tier the line can generate. */
static void nb_baud_walk(struct nb_net *nb)
{
	unsigned int i;

	if (!nb->auto_baud || !nb_is_ready(nb) ||
	    (nb->peer_features & NB_FEATURE_BAUD) == 0u || nb->tier_count == 0u)
		return;

	for (i = nb->tier_next; i < nb->tier_count; ++i) {
		const u32 rate = nb_baud_ladder()[nb->tier[i]];
		unsigned long irqf;
		bool verified = false;

		switch (nb_switch_baud(nb, rate)) {
		case NB_SWITCH_REFUSED:
			netdev_warn(nb->netdev, "netlink: peer refused %u baud\n", rate);
			nb->tier_next = (u8)(i + 1u);
			if (nb_is_ready(nb))
				continue;
			if (!nb_recover_default(nb))
				goto lost;
			continue;
		case NB_SWITCH_READY:
			verified = nb_probe_rate(nb, rate);
			if (!verified)
				netdev_warn(nb->netdev,
					    "netlink: %u baud failed the integrity probe\n",
					    rate);
			break;
		case NB_SWITCH_LOST:
			netdev_warn(nb->netdev, "netlink: %u baud handshake failed\n",
				    rate);
			break;
		}

		if (verified) {
			spin_lock_irqsave(&nb->lock, irqf);
			nb->tier_next = (u8)i;
			nb->settle_crc = nb->dec.crc_errors;
			nb->settle_over = nb->dec.oversize;
			nb->settle_until = jiffies +
				msecs_to_jiffies(NB_BAUD_SETTLE_MS);
			__set_bit(NB_BAUD_SETTLING, &nb->state);
			spin_unlock_irqrestore(&nb->lock, irqf);
			netdev_info(nb->netdev, "netlink: %u baud verified\n", rate);
			return;
		}

		nb->tier_next = (u8)(i + 1u);
		if (!nb_recover_default(nb))
			goto lost;
	}
	return;

lost:
	netdev_warn(nb->netdev, "netlink: link lost while recovering to %u\n",
		    NB_DEFAULT_BAUD);
}

/** @brief One tier down after a verified rate turned out to be noisy. */
static void nb_baud_demote(struct nb_net *nb)
{
	unsigned long irqf;

	spin_lock_irqsave(&nb->lock, irqf);
	if (nb->tier_next < nb->tier_count)
		++nb->tier_next;
	clear_bit(NB_BAUD_SETTLING, &nb->state);
	spin_unlock_irqrestore(&nb->lock, irqf);

	if (!nb_is_ready(nb))
		return;	/* the silence path already parked the line at the boot rate */

	nb_quiesce(nb);
	nb_set_baud(nb, NB_DEFAULT_BAUD);
}

/**
 * @brief Carry out the rate a control request asked for and report the verdict.
 *
 * The switch belongs to the work item: it sleeps through the handshake and owns the
 * tier bookkeeping the automatic walk depends on. The caller only watches the state
 * bit this function clears when it is done.
 */
static void nb_baud_manual(struct nb_net *nb)
{
	unsigned long irqf;
	const u32 *ladder = nb_baud_ladder();
	enum nb_switch_result res;
	unsigned int i;
	u32 rate;

	spin_lock_irqsave(&nb->lock, irqf);
	rate = nb->baud_want;
	clear_bit(NB_BAUD_SETTLING, &nb->state);
	spin_unlock_irqrestore(&nb->lock, irqf);

	if (!nb_is_ready(nb)) {
		nb->baud_result = -ENOTCONN;
		goto done;
	}
	if ((nb->peer_features & NB_FEATURE_BAUD) == 0u) {
		nb->baud_result = -EOPNOTSUPP;
		goto done;
	}

	res = nb_switch_baud(nb, rate);
	if (res != NB_SWITCH_READY || !nb_probe_rate(nb, rate)) {
		nb->baud_result = res == NB_SWITCH_REFUSED ? -EOPNOTSUPP : -EIO;
		if (!nb_recover_default(nb))
			netdev_warn(nb->netdev,
				    "netlink: link lost recovering from %u baud\n", rate);
		goto done;
	}

	/* Park the walk on the tier just chosen so a noisy line demotes one step down
	 * from there rather than replaying the tiers already proven good. */
	for (i = 0; i < nb->tier_count; ++i) {
		if (ladder[nb->tier[i]] == rate)
			nb->tier_next = (u8)i;
	}
	spin_lock_irqsave(&nb->lock, irqf);
	nb->settle_crc = nb->dec.crc_errors;
	nb->settle_over = nb->dec.oversize;
	nb->settle_until = jiffies + msecs_to_jiffies(NB_BAUD_SETTLE_MS);
	__set_bit(NB_BAUD_SETTLING, &nb->state);
	spin_unlock_irqrestore(&nb->lock, irqf);
	nb->baud_result = 0;
	netdev_info(nb->netdev, "netlink: %u baud selected by request\n", rate);

done:
	clear_bit(NB_BAUD_MANUAL, &nb->state);
}

/**
 * @brief Ask the scheduler to move the line to @p rate and wait for the outcome.
 * @return 0 once both ends run at the rate, -EOPNOTSUPP on a line with no rate to
 *	   change, another negative errno otherwise.
 */
int nb_link_baud_request(struct nb_net *nb, u32 rate)
{
	unsigned long until;

	if (nb_is_stopping(nb))
		return -ENOLINK;
	if (!nb->phy->set_baud)
		return -EOPNOTSUPP;
	if (!nb_is_link_baud(rate))
		return -ERANGE;

	nb->baud_want = rate;
	nb->baud_result = -EINPROGRESS;
	if (test_and_set_bit(NB_BAUD_MANUAL, &nb->state))
		return -EBUSY;
	nb_kick(nb);

	until = jiffies + msecs_to_jiffies(NB_BAUD_WAIT_MS);
	while (test_bit(NB_BAUD_MANUAL, &nb->state)) {
		if (nb_is_stopping(nb)) {
			clear_bit(NB_BAUD_MANUAL, &nb->state);
			return -EINTR;
		}
		if (time_after_eq(jiffies, until))
			return -ETIMEDOUT;
		msleep(20);
	}

	return nb->baud_result;
}

/** @brief true while a freshly verified tier keeps producing framing errors. */
static bool nb_baud_settled(struct nb_net *nb)
{
	unsigned long irqf;
	bool noisy = false;

	spin_lock_irqsave(&nb->lock, irqf);
	if (nb->dec.crc_errors != nb->settle_crc ||
	    nb->dec.oversize != nb->settle_over) {
		clear_bit(NB_BAUD_SETTLING, &nb->state);
		noisy = true;
	} else if (time_after_eq(jiffies, nb->settle_until)) {
		clear_bit(NB_BAUD_SETTLING, &nb->state);
	}
	spin_unlock_irqrestore(&nb->lock, irqf);

	return noisy;
}

/** @brief Schedule the ladder and keep a verified tier under observation. */
static void nb_baud_service(struct nb_net *nb)
{
	unsigned long irqf;
	bool due = false;

	if (test_bit(NB_BAUD_MANUAL, &nb->state)) {
		nb_baud_manual(nb);
		return;
	}
	if (test_bit(NB_BAUD_SETTLING, &nb->state)) {
		if (nb_baud_settled(nb))
			nb_baud_demote(nb);
		return;
	}
	if (!nb_is_ready(nb))
		return;

	spin_lock_irqsave(&nb->lock, irqf);
	if (!test_bit(NB_BAUD_TRIED, &nb->state) &&
	    time_after_eq(jiffies, nb->ready_at + msecs_to_jiffies(NB_BAUD_AFTER_MS))) {
		__set_bit(NB_BAUD_TRIED, &nb->state);
		due = true;
	}
	spin_unlock_irqrestore(&nb->lock, irqf);

	if (due)
		nb_baud_walk(nb);
}

/* --------------------------------------------------------------------- effects */

/** @brief Print the peer log lines staged by the receive callback. */
static void nb_drain_logs(struct nb_net *nb)
{
	unsigned long irqf;

	for (;;) {
		struct nb_logline line;

		spin_lock_irqsave(&nb->lock, irqf);
		if (nb->log_head == nb->log_tail) {
			spin_unlock_irqrestore(&nb->lock, irqf);
			return;
		}
		line = nb->logq[nb->log_tail % NB_LOG_SLOTS];
		nb->log_tail = (u8)(nb->log_tail + 1u);
		spin_unlock_irqrestore(&nb->lock, irqf);

		line.text[line.len] = '\0';
		switch (line.level) {
		case NB_PLOG_ERROR:
		case NB_PLOG_WARN:
			netdev_warn(nb->netdev, "bridge: %s\n", line.text);
			break;
		default:
			netdev_info(nb->netdev, "bridge: %s\n", line.text);
			break;
		}
	}
}

/** @brief Log the framing errors counted since the last report, rate limited. */
static void nb_log_framing(struct nb_net *nb)
{
	unsigned long irqf;
	u32 crc = 0, over = 0;

	spin_lock_irqsave(&nb->lock, irqf);
	if ((nb->crc_errors != nb->last_crc || nb->oversize != nb->last_oversize) &&
	    time_after_eq(jiffies, nb->last_err_log + msecs_to_jiffies(NB_ERR_LOG_MS))) {
		crc = nb->crc_errors - nb->last_crc;
		over = nb->oversize - nb->last_oversize;
		nb->last_crc = nb->crc_errors;
		nb->last_oversize = nb->oversize;
		nb->last_err_log = jiffies;
	}
	spin_unlock_irqrestore(&nb->lock, irqf);

	if (crc != 0u)
		netdev_warn(nb->netdev, "netlink: %u bad frames (%u total)\n",
			    crc, nb->crc_errors);
	if (over != 0u)
		netdev_warn(nb->netdev, "netlink: %u oversize frames\n", over);
}

/** @brief Report an incompatible peer once per handshake attempt. */
static void nb_log_mismatch(struct nb_net *nb)
{
	unsigned long irqf;
	u8 version, reason;

	if (!test_and_clear_bit(NB_MISMATCH_LOG, &nb->state))
		return;

	spin_lock_irqsave(&nb->lock, irqf);
	version = nb->peer_proto_version;
	reason = nb->mismatch_reason;
	spin_unlock_irqrestore(&nb->lock, irqf);

	if (reason == 2u)
		netdev_warn(nb->netdev,
			    "netlink: peer is on the %s link, this driver is on %s\n",
			    nb->phy->spi ? "UART" : "SPI", nb->phy->name);
	else
		netdev_warn(nb->netdev, "netlink: peer version %u, expected %u\n",
			    version, NB_VERSION);
}

/** @brief Apply the netdev and userspace effects the RX path recorded. */
static void nb_apply_state(struct nb_net *nb)
{
	unsigned long irqf;
	u8 mac[ETH_ALEN];
	bool carrier_up, carrier_down;

	if (test_and_clear_bit(NB_PEER_RESET, &nb->state)) {
		netdev_warn(nb->netdev, "netlink: peer requested a link reset\n");
		nb_link_down(nb, "peer requested reset");
	}

	if (test_and_clear_bit(NB_LINK_LOG, &nb->state)) {
		if (test_bit(NB_PEER_INITIATED, &nb->state))
			netdev_info(nb->netdev, "netlink: peer ready (peer-initiated hello)\n");
		else
			netdev_info(nb->netdev, "netlink: bridge fw %u.%u.%u ready\n",
				    (nb->peer_fw >> 16) & 0xFFu, (nb->peer_fw >> 8) & 0xFFu,
				    nb->peer_fw & 0xFFu);
		nb_genl_notify(nb, NB_GENL_EVENT_LINK_UP);
		if (nb->needs_provisioning != 0u) {
			netdev_info(nb->netdev,
				    "netlink: bridge has no Wi-Fi credentials; run "
				    "\"nbctl provision\"\n");
			nb_genl_notify(nb, NB_GENL_EVENT_PROVISION);
		}
	}

	carrier_up = test_and_clear_bit(NB_CARRIER_UP, &nb->state);
	carrier_down = test_and_clear_bit(NB_CARRIER_DOWN, &nb->state);
	if (carrier_up) {
		spin_lock_irqsave(&nb->lock, irqf);
		memcpy(mac, nb->wifi.sta_mac, ETH_ALEN);
		spin_unlock_irqrestore(&nb->lock, irqf);

		netif_carrier_on(nb->netdev);
		nb_net_adopt_mac(nb, mac);
		nb_genl_notify(nb, NB_GENL_EVENT_WIFI_UP);
		netdev_info(nb->netdev, "netlink: Wi-Fi up on \"%s\" rssi %d ch %u mac %pM\n",
			    nb->wifi.ssid, nb->wifi.rssi, nb->wifi.channel, mac);
	}
	if (carrier_down) {
		netif_carrier_off(nb->netdev);
		nb_genl_notify(nb, NB_GENL_EVENT_WIFI_DOWN);
		netdev_info(nb->netdev, "netlink: Wi-Fi down (reason %u)\n",
			    nb->wifi.reason);
	}

	if (test_and_clear_bit(NB_PEER_RESTART, &nb->state)) {
		/* The bridge kept its credentials only in RAM, so hand them back and let
		 * it reconnect instead of leaving the interface dark. */
		if (nb->cfg_valid && nb_provision(nb) >= 0) {
			netdev_info(nb->netdev, "netlink: re-provisioned after bridge restart\n");
			nb->needs_provisioning = 0;
		}
	}
}

/**
 * @brief How long the work item may sleep before its next pass.
 *
 * Producers kick the work as soon as they queue a frame, so the period only has to
 * bound the handshake, heartbeat and window timers, none of which is critical
 * below half a second. A slot ring that has not reached the line is the one case
 * that needs the very next pass.
 */
static unsigned long nb_link_next_delay(struct nb_net *nb)
{
	unsigned long irqf;
	unsigned long delay = msecs_to_jiffies(NB_TICK_MS);

	spin_lock_irqsave(&nb->lock, irqf);
	if (nb->tx_count != 0u)
		delay = 0;
	spin_unlock_irqrestore(&nb->lock, irqf);

	return delay;
}

/**
 * @brief Re-arm the periodic pass with the delay the timers now need.
 *
 * Called at the end of every pass, so the scheduler keeps its own rhythm and never
 * queues onto a workqueue teardown has already taken away.
 */
void nb_link_reschedule(struct nb_net *nb)
{
	unsigned long irqf;
	unsigned long delay = nb_link_next_delay(nb);

	spin_lock_irqsave(&nb->lock, irqf);
	if (nb->wq && !nb_is_stopping(nb))
		queue_delayed_work(nb->wq, &nb->dwork, delay);
	spin_unlock_irqrestore(&nb->lock, irqf);
}

/**
 * @brief The delayed work body: effects, timers, rate ladder, then the line.
 *
 * Runs only in the module workqueue, the single context that may sleep, log or
 * touch the phy. nb_link_reschedule() requeues it with the next delay.
 */
void nb_link_service(struct nb_net *nb)
{
	if (!test_bit(NB_TIERS_DONE, &nb->state)) {
		__set_bit(NB_TIERS_DONE, &nb->state);
		if (nb->phy->set_baud)
			nb_baud_tiers(nb);
	}

	nb_apply_state(nb);
	nb_log_framing(nb);
	nb_log_mismatch(nb);
	nb_link_tick(nb);
	nb_baud_service(nb);
	nb_tx_drain(nb);
	nb_drain_logs(nb);
}
