// SPDX-License-Identifier: MIT
/**
 * @file nb_genl.c
 * @brief Generic netlink family: what the userspace host does from its options and
 *        its console, the kernel host does over one administratively controlled
 *        socket.
 *
 * The commands cover the control operations the bridge understands (provision,
 * connect, scan, status, stats, line rate) and carry the payload shapes defined by
 * the wire contract, so nbctl needs no shared file with the driver. The "events"
 * multicast group replaces the lines a running daemon would print: association,
 * loss and an unprovisioned bridge are reported as they happen.
 */

#include <linux/errno.h>
#include <linux/etherdevice.h>
#include <linux/if_ether.h>
#include <linux/module.h>
#include <linux/netdevice.h>
#include <linux/skbuff.h>
#include <linux/string.h>
#include <net/genetlink.h>
#include <net/net_namespace.h>
#include <net/netlink.h>

#include "netbridge.h"
#include "nb_uapi.h"

static const struct nla_policy nb_genl_policy[NB_A_MAX + 1] = {
	[NB_A_IFINDEX]		= { .type = NLA_U32 },
	[NB_A_OP]		= { .type = NLA_U8 },
	[NB_A_BAUD]		= { .type = NLA_U32 },
	/* The credentials arrive as the bytes themselves, not as C strings, so they are
	 * bounded by length rather than required to be terminated. */
	[NB_A_SSID]		= { .type = NLA_STRING, .len = NB_SSID_MAX },
	[NB_A_PASS]		= { .type = NLA_STRING, .len = NB_PASS_MAX },
};

/**
 * @brief Bytes a scan reply can need: a count and one record per access point.
 *
 * The bridge caps both the record count and the SSID length, so the reply is bounded by
 * the contract rather than by the frame size; nb_control() truncates anything beyond it,
 * which leaves a shorter list instead of a 1.5 KB stack frame on a 32-bit kernel.
 */
#define NB_SCAN_RESP_MAX	(1u + NB_SCAN_MAX_AP * (2u + NB_SSID_MAX))

static struct genl_family nb_genl_family;

static const struct genl_multicast_group nb_genl_mcgrps[] = {
	{ .name = NB_GENL_MCGROUP },
};

/* --------------------------------------------------------------------- helpers */

/**
 * @brief Resolve the interface a command names and start its reply.
 *
 * The returned netdev carries a reference for as long as the command runs, which is
 * what keeps the private data alive across a control request that sleeps: the driver
 * teardown cannot get past unregister_netdev() until the reference is dropped.
 */
static struct net_device *nb_dev_from_info(struct genl_info *info,
					   struct sk_buff **msg, void **hdr)
{
	struct net_device *dev;
	struct nb_net *nb;
	int ifindex;

	if (!info->attrs[NB_A_IFINDEX])
		return ERR_PTR(-EINVAL);
	ifindex = (int)nla_get_u32(info->attrs[NB_A_IFINDEX]);

	dev = dev_get_by_index(&init_net, ifindex);
	if (!dev)
		return ERR_PTR(-ENODEV);
	if (dev->netdev_ops != &nb_netdev_ops)
		goto put;
	nb = netdev_priv(dev);
	if (nb_is_stopping(nb))
		goto put;

	*msg = genlmsg_new(NLMSG_DEFAULT_SIZE, GFP_KERNEL);
	if (!*msg)
		goto put;
	*hdr = genlmsg_put(*msg, info->snd_portid, info->snd_seq,
			   &nb_genl_family, 0, info->genlhdr->cmd);
	if (!*hdr) {
		nlmsg_free(*msg);
		goto put;
	}

	return dev;

put:
	dev_put(dev);

	return ERR_PTR(-EINVAL);
}

/** @brief End a reply, releasing the interface reference the command holds. */
static int nb_reply(struct genl_info *info, struct sk_buff *msg, void *hdr, int ret,
		    struct net_device *dev)
{
	dev_put(dev);
	if (ret) {
		nlmsg_free(msg);
		return ret;
	}
	genlmsg_end(msg, hdr);

	return genlmsg_reply(msg, info);
}

/**
 * @brief Turn a link-layer result into the errno a netlink reply carries.
 *
 * A positive value is a status the bridge itself chose, which the caller sees as a
 * protocol error; the internal errnos say whether the link or the buffer was at
 * fault, and both matter to whoever is provisioning a device.
 */
static int nb_status_errno(int st)
{
	if (st >= 0)
		return st == NB_STATUS_OK ? 0 : -EPROTO;
	if (st == -ENOTCONN || st == -ENOLINK)
		return -ENETDOWN;

	return st;
}

/** @brief Put the association view, which only the bridge knows. */
static int nb_put_wifi(struct sk_buff *msg, struct nb_net *nb)
{
	unsigned long irqf;
	u8 bssid[ETH_ALEN], state, channel;
	s8 rssi;
	u8 reason;
	char ssid[sizeof(nb->wifi.ssid)];
	char ip[sizeof(nb->wifi.ip)];

	spin_lock_irqsave(&nb->lock, irqf);
	state = nb->wifi.state;
	rssi = nb->wifi.rssi;
	channel = nb->wifi.channel;
	reason = nb->wifi.reason;
	memcpy(ssid, nb->wifi.ssid, sizeof(ssid));
	memcpy(ip, nb->wifi.ip, sizeof(ip));
	memcpy(bssid, nb->wifi.bssid, sizeof(bssid));
	spin_unlock_irqrestore(&nb->lock, irqf);

	if (nla_put_u8(msg, NB_A_WIFI_STATE, state) ||
	    nla_put_u8(msg, NB_A_RSSI, (u8)rssi) ||
	    nla_put_u8(msg, NB_A_CHANNEL, channel) ||
	    nla_put_u8(msg, NB_A_WIFI_REASON, reason) ||
	    nla_put(msg, NB_A_BSSID, ETH_ALEN, bssid))
		return -EMSGSIZE;

	return nla_put_string(msg, NB_A_SSID, ssid) ||
	       nla_put_string(msg, NB_A_IP, ip);
}

/** @brief Put the local link picture of one device into a message. */
static int nb_put_status(struct sk_buff *msg, struct nb_net *nb)
{
	unsigned long irqf;
	struct net_device *dev = nb->netdev;
	u32 rx_frames, tx_frames, pongs, crc, over, fifo, logdrops, stalls;
	u32 restarts, peer_fw, baud;
	u16 credit, peer_features;
	u8 ready, needs_provision, req_pending, mac[ETH_ALEN];

	spin_lock_irqsave(&nb->lock, irqf);
	ready = nb_is_ready(nb) ? 1u : 0u;
	rx_frames = nb->rx_frames;
	tx_frames = nb->tx_frames;
	pongs = nb->pongs;
	crc = nb->crc_errors;
	over = nb->oversize;
	fifo = nb->fifo_drops;
	logdrops = nb->log_drops;
	stalls = nb->credit_stalls;
	restarts = nb->restarts;
	credit = nb->tx_credit;
	peer_features = nb->peer_features;
	peer_fw = nb->peer_fw;
	needs_provision = nb->needs_provisioning;
	req_pending = nb->resp_pending ? 1u : 0u;
	memcpy(mac, dev->dev_addr, sizeof(mac));
	spin_unlock_irqrestore(&nb->lock, irqf);
	baud = nb->baud;

	if (nla_put_u8(msg, NB_A_READY, ready) ||
	    nla_put_u8(msg, NB_A_FIXED_MAC, nb->has_fixed_mac ? 1u : 0u) ||
	    nla_put_u8(msg, NB_A_AUTO_BAUD, nb->auto_baud ? 1u : 0u) ||
	    nla_put_u8(msg, NB_A_NEEDS_PROVISION, needs_provision) ||
	    nla_put_u8(msg, NB_A_REQ_PENDING, req_pending) ||
	    nla_put_string(msg, NB_A_TRANSPORT, nb->phy->name) ||
	    nla_put_u32(msg, NB_A_BAUD, baud) ||
	    nla_put_u32(msg, NB_A_PEER_FW, peer_fw) ||
	    nla_put_u16(msg, NB_A_PEER_FEATURES, peer_features) ||
	    nla_put_u16(msg, NB_A_TX_CREDIT, credit) ||
	    nla_put(msg, NB_A_MAC, ETH_ALEN, mac) ||
	    nla_put_u32(msg, NB_A_RX_FRAMES, rx_frames) ||
	    nla_put_u32(msg, NB_A_TX_FRAMES, tx_frames) ||
	    nla_put_u32(msg, NB_A_PONGS, pongs) ||
	    nla_put_u32(msg, NB_A_CRC_ERRORS, crc) ||
	    nla_put_u32(msg, NB_A_OVERSIZE, over) ||
	    nla_put_u32(msg, NB_A_FIFO_DROPS, fifo) ||
	    nla_put_u32(msg, NB_A_LOG_DROPS, logdrops) ||
	    nla_put_u32(msg, NB_A_CREDIT_STALLS, stalls) ||
	    nla_put_u32(msg, NB_A_RESTARTS, restarts))
		return -EMSGSIZE;

	return nb_put_wifi(msg, nb);
}

/* -------------------------------------------------------------------- commands */

static int nb_cmd_status(struct sk_buff *skb, struct genl_info *info)
{
	struct sk_buff *msg;
	struct net_device *dev;
	void *hdr;
	int ret;

	dev = nb_dev_from_info(info, &msg, &hdr);
	if (IS_ERR(dev))
		return PTR_ERR(dev);

	ret = nla_put_u32(msg, NB_A_IFINDEX, dev->ifindex) ||
		nla_put_string(msg, NB_A_IFNAME, dev->name) ||
		nb_put_status(msg, netdev_priv(dev));

	return nb_reply(info, msg, hdr, ret, dev);
}

/** @brief Fetch the peer's own counters so both ends of the link can be compared. */
static int nb_cmd_stats(struct sk_buff *skb, struct genl_info *info)
{
	struct sk_buff *msg;
	struct net_device *dev;
	struct nb_net *nb;
	void *hdr;
	u8 resp[sizeof(struct nb_link_stats)];
	size_t len = sizeof(resp);
	int ret;

	dev = nb_dev_from_info(info, &msg, &hdr);
	if (IS_ERR(dev))
		return PTR_ERR(dev);
	nb = netdev_priv(dev);

	ret = nb_control(nb, NB_OP_STATS, NULL, 0, resp, &len);
	ret = nb_status_errno(ret);
	if (!ret) {
		if (len < sizeof(struct nb_link_stats)) {
			ret = -EBADMSG;
		} else {
			ret = nla_put_u32(msg, NB_A_IFINDEX, dev->ifindex) ||
			      nla_put(msg, NB_A_PEER_STATS,
				      sizeof(struct nb_link_stats), resp);
		}
	}

	return nb_reply(info, msg, hdr, ret, dev);
}

/**
 * @brief Run one of the Wi-Fi operations and answer with the association.
 *
 * A status query also folds the reply into what the driver publishes: it is the only
 * place the bridge's DHCP address becomes known, and it confirms the state after a
 * connect or disconnect request the bridge answers without a body.
 */
static int nb_cmd_wifi(struct sk_buff *skb, struct genl_info *info)
{
	struct sk_buff *msg;
	struct net_device *dev;
	struct nb_net *nb;
	void *hdr;
	u8 resp[sizeof(struct nb_wifi_status_reply)];
	size_t len = sizeof(resp);
	u8 op = NB_GENL_WIFI_STATUS;
	int ret;

	dev = nb_dev_from_info(info, &msg, &hdr);
	if (IS_ERR(dev))
		return PTR_ERR(dev);
	nb = netdev_priv(dev);

	if (info->attrs[NB_A_OP])
		op = nla_get_u8(info->attrs[NB_A_OP]);

	switch (op) {
	case NB_GENL_WIFI_STATUS:
		ret = nb_control(nb, NB_OP_WIFI_STATUS, NULL, 0, resp, &len);
		if (ret == NB_STATUS_OK)
			nb_link_wifi_status(nb, resp, len);
		break;
	case NB_GENL_WIFI_CONNECT:
		ret = nb_control(nb, NB_OP_WIFI_CONNECT, NULL, 0, NULL, NULL);
		break;
	case NB_GENL_WIFI_DISCONNECT:
		ret = nb_control(nb, NB_OP_WIFI_DISCONNECT, NULL, 0, NULL, NULL);
		break;
	default:
		dev_put(dev);
		nlmsg_free(msg);
		return -EINVAL;
	}
	ret = nb_status_errno(ret);
	if (ret)
		goto out;

	ret = nla_put_u32(msg, NB_A_IFINDEX, dev->ifindex) ||
		nla_put_string(msg, NB_A_IFNAME, dev->name) ||
		nb_put_wifi(msg, nb);

out:
	return nb_reply(info, msg, hdr, ret, dev);
}

/**
 * @brief Ask the bridge for its scan and unpack the variable-length records.
 *
 * The bridge scans with the radio turned around synchronously, which takes longer
 * than any other control operation, so this is the one request given a patience
 * beyond the ordinary reply window.
 */
static int nb_cmd_scan(struct sk_buff *skb, struct genl_info *info)
{
	struct sk_buff *msg;
	struct net_device *dev;
	struct nb_net *nb;
	const u8 *p, *end;
	void *hdr, *ap;
	unsigned int count = 0;
	u8 resp[NB_SCAN_RESP_MAX];
	size_t len = sizeof(resp);
	int ret;

	dev = nb_dev_from_info(info, &msg, &hdr);
	if (IS_ERR(dev))
		return PTR_ERR(dev);
	nb = netdev_priv(dev);

	ret = nb_control_timeout(nb, NB_OP_WIFI_SCAN, NULL, 0, resp, &len, NB_SCAN_MS);
	ret = nb_status_errno(ret);
	if (ret)
		goto out;
	if (len < 1u) {
		ret = -EBADMSG;
		goto out;
	}

	/* Each record is an rssi byte, an ssid length byte and the ssid itself, which
	 * is what the bridge packs; it becomes one nested attribute per network. */
	p = &resp[1];
	end = resp + len;
	while (p + 2u <= end && count < NB_SCAN_MAX_AP) {
		const u8 *rssi = p++;
		u8 n = *p++;

		if (n > (size_t)(end - p))
			break;
		ap = nla_nest_start(msg, NB_A_SCAN_AP);
		if (!ap) {
			ret = -EMSGSIZE;
			break;
		}
		if (nla_put_u8(msg, NB_A_RSSI, *rssi) ||
		    nla_put(msg, NB_A_SSID, n, p)) {
			nla_nest_cancel(msg, ap);
			ret = -EMSGSIZE;
			break;
		}
		nla_nest_end(msg, ap);
		p += n;
		++count;
	}
	if (!ret)
		ret = nla_put_u32(msg, NB_A_IFINDEX, dev->ifindex) ||
		      nla_put_string(msg, NB_A_IFNAME, dev->name) ||
		      nla_put_u32(msg, NB_A_SCAN_COUNT, count);

out:
	return nb_reply(info, msg, hdr, ret, dev);
}

/**
 * @brief Store credentials in the driver and push them to the bridge.
 *
 * The password arrives in this message and nowhere else: it is copied into the
 * device, handed to the bridge once, and the driver's copy is cleared when the
 * interface goes away. Nothing here prints it and no reply attribute could carry it
 * back out.
 */
static int nb_cmd_provision(struct sk_buff *skb, struct genl_info *info)
{
	struct nlattr *nla_ssid = info->attrs[NB_A_SSID];
	struct nlattr *nla_pass = info->attrs[NB_A_PASS];
	struct sk_buff *msg;
	struct net_device *dev;
	struct nb_net *nb;
	void *hdr;
	unsigned long irqf;
	size_t ssid_len, pass_len;
	int ret;

	if (!nla_ssid)
		return -EINVAL;
	ssid_len = nla_len(nla_ssid);
	pass_len = nla_pass ? nla_len(nla_pass) : 0u;
	if (ssid_len == 0u || ssid_len > NB_SSID_MAX || pass_len > NB_PASS_MAX)
		return -EINVAL;

	dev = nb_dev_from_info(info, &msg, &hdr);
	if (IS_ERR(dev))
		return PTR_ERR(dev);
	nb = netdev_priv(dev);

	ret = nb_store_credentials(nb, nla_data(nla_ssid), ssid_len,
				   nla_pass ? nla_data(nla_pass) : NULL, pass_len);
	if (ret)
		goto out;
	ret = nb_status_errno(nb_provision(nb));
	if (ret)
		goto out;

	spin_lock_irqsave(&nb->lock, irqf);
	nb->needs_provisioning = 0;
	spin_unlock_irqrestore(&nb->lock, irqf);

	ret = nla_put_u32(msg, NB_A_IFINDEX, dev->ifindex) ||
		nla_put_string(msg, NB_A_IFNAME, dev->name) ||
		nb_put_wifi(msg, nb);

out:
	return nb_reply(info, msg, hdr, ret, dev);
}

/** @brief Move the line to a rate from the ladder without waiting for the ladder. */
static int nb_cmd_baud(struct sk_buff *skb, struct genl_info *info)
{
	struct sk_buff *msg;
	struct net_device *dev;
	struct nb_net *nb;
	void *hdr;
	u32 rate;
	int ret;

	if (!info->attrs[NB_A_BAUD])
		return -EINVAL;
	rate = nla_get_u32(info->attrs[NB_A_BAUD]);

	dev = nb_dev_from_info(info, &msg, &hdr);
	if (IS_ERR(dev))
		return PTR_ERR(dev);
	nb = netdev_priv(dev);

	ret = nb_status_errno(nb_link_baud_request(nb, rate));
	if (!ret)
		ret = nla_put_u32(msg, NB_A_IFINDEX, dev->ifindex) ||
		      nla_put_string(msg, NB_A_IFNAME, dev->name) ||
		      nla_put_u32(msg, NB_A_BAUD, nb->baud);

	return nb_reply(info, msg, hdr, ret, dev);
}

static const struct genl_ops nb_genl_ops[] = {
	{
		.cmd = NB_GENL_CMD_STATUS,
		.doit = nb_cmd_status,
	},
	{
		.cmd = NB_GENL_CMD_STATS,
		.doit = nb_cmd_stats,
		.flags = GENL_ADMIN_PERM,
	},
	{
		.cmd = NB_GENL_CMD_WIFI,
		.doit = nb_cmd_wifi,
		.flags = GENL_ADMIN_PERM,
	},
	{
		.cmd = NB_GENL_CMD_SCAN,
		.doit = nb_cmd_scan,
		.flags = GENL_ADMIN_PERM,
	},
	{
		.cmd = NB_GENL_CMD_PROVISION,
		.doit = nb_cmd_provision,
		.flags = GENL_ADMIN_PERM,
	},
	{
		.cmd = NB_GENL_CMD_BAUD,
		.doit = nb_cmd_baud,
		.flags = GENL_ADMIN_PERM,
	},
};

static struct genl_family nb_genl_family = {
	.name = NB_GENL_FAMILY_NAME,
	.version = NB_GENL_VERSION,
	.maxattr = NB_A_MAX,
	.policy = nb_genl_policy,
	.ops = nb_genl_ops,
	.n_ops = ARRAY_SIZE(nb_genl_ops),
	.mcgrps = nb_genl_mcgrps,
	.n_mcgrps = ARRAY_SIZE(nb_genl_mcgrps),
	.module = THIS_MODULE,
};

/* ---------------------------------------------------------------------- events */

void nb_genl_notify(struct nb_net *nb, enum nb_genl_event event)
{
	struct sk_buff *msg;
	void *hdr;
	int ret;

	msg = genlmsg_new(NLMSG_DEFAULT_SIZE, GFP_KERNEL);
	if (!msg)
		return;
	hdr = genlmsg_put(msg, 0, 0, &nb_genl_family, 0, NB_GENL_CMD_EVENT);
	if (!hdr)
		goto free;

	ret = nla_put_u32(msg, NB_A_IFINDEX, nb->netdev->ifindex) ||
		nla_put_string(msg, NB_A_IFNAME, nb->netdev->name) ||
		nla_put_u8(msg, NB_A_EVENT, (u8)event);
	if (!ret && (event == NB_GENL_EVENT_WIFI_UP || event == NB_GENL_EVENT_WIFI_DOWN))
		ret = nb_put_wifi(msg, nb);
	if (ret)
		goto free;

	genlmsg_end(msg, hdr);
	genlmsg_multicast(&nb_genl_family, msg, 0, 0, GFP_KERNEL);

	return;

free:
	nlmsg_free(msg);
}

int nb_genl_register(void)
{
	return genl_register_family(&nb_genl_family);
}

void nb_genl_unregister(void)
{
	genl_unregister_family(&nb_genl_family);
}
