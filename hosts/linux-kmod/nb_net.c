// SPDX-License-Identifier: MIT
/**
 * @file nb_net.c
 * @brief Ethernet netdev, link lifecycle and module bindings for the kernel host.
 *
 * One nb0-style interface appears per bridge line the device tree describes, whether
 * that line is a serdev UART (nb_serdev.c) or an SPI target (nb_spi.c). The interface
 * is ordinary Ethernet: the bridge forwards whatever the access point gives its
 * station, so the netdev carries IP, ARP and everything else unchanged, and the only
 * difference to the userspace host is that received frames arrive through netif_rx()
 * instead of a TAP read.
 */

#include <linux/err.h>
#include <linux/etherdevice.h>
#include <linux/module.h>
#include <linux/netdevice.h>
#include <linux/of.h>
#include <linux/rtnetlink.h>
#include <linux/skbuff.h>
#include <linux/string.h>

#include "netbridge.h"

static bool baud_auto = true;
module_param(baud_auto, bool, 0644);
MODULE_PARM_DESC(baud_auto,
		 "Raise the line rate to the fastest the wiring survives (default: on)");

/* dev_set_mac_address() widened its address argument from struct sockaddr to
 * struct sockaddr_storage in 6.16. The address a driver copies begins at the same
 * offset in both, so one union serves either kernel.
 */
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 16, 0)
#define NB_MAC_ARG(addr)	&((addr)->ss)
#else
#define NB_MAC_ARG(addr)	((struct sockaddr *)(addr))
#endif

static void nb_net_setup(struct net_device *dev)
{
	ether_setup(dev);

	dev->netdev_ops = &nb_netdev_ops;
	dev->min_mtu = ETH_MIN_MTU;
	/* A full-size Ethernet frame plus one VLAN tag is the largest payload the
	 * wire contract carries, and nothing may ask the engine to fragment it. */
	dev->max_mtu = NB_MAX_PAYLOAD - ETH_HLEN;
}

static int nb_open(struct net_device *dev)
{
	struct nb_net *nb = netdev_priv(dev);
	unsigned long irqf;

	spin_lock_irqsave(&nb->lock, irqf);
	clear_bit(NB_TX_XOFF, &nb->state);
	spin_unlock_irqrestore(&nb->lock, irqf);
	netif_start_queue(dev);
	nb_kick(nb);
	if (nb->wifi.up)
		netif_carrier_on(dev);
	else
		netif_carrier_off(dev);

	return 0;
}

static int nb_stop(struct net_device *dev)
{
	struct nb_net *nb = netdev_priv(dev);

	netif_tx_disable(dev);
	netif_carrier_off(dev);
	nb_kick(nb);

	return 0;
}

/**
 * @brief Hand one Ethernet frame to the engine.
 *
 * A full slot ring stops the queue and lets the qdisc requeue the packet instead of
 * dropping it: the line, not the host, is the bottleneck here, and the drain wakes
 * the queue again as soon as a slot frees.
 */
static netdev_tx_t nb_start_xmit(struct sk_buff *skb, struct net_device *dev)
{
	struct nb_net *nb = netdev_priv(dev);
	unsigned long irqf;
	int ret;

	if (skb_is_nonlinear(skb) && skb_linearize(skb))
		goto drop;
	if (skb->len > NB_MAX_PAYLOAD)
		goto drop;

	ret = nb_send(nb, NB_TYPE_DATA, NB_CHAN_DATA, 0, 0, skb->data,
		      (u16)skb->len, (u16)skb->len);
	if (ret) {
		spin_lock_irqsave(&nb->lock, irqf);
		if (!test_and_set_bit(NB_TX_XOFF, &nb->state))
			netif_stop_queue(dev);
		spin_unlock_irqrestore(&nb->lock, irqf);
		return NETDEV_TX_BUSY;
	}

	netif_trans_update(dev);

	return NETDEV_TX_OK;

drop:
	spin_lock_irqsave(&nb->lock, irqf);
	++nb->lstats.tx_dropped;
	spin_unlock_irqrestore(&nb->lock, irqf);
	dev_kfree_skb_any(skb);

	return NETDEV_TX_OK;
}

static void nb_get_stats64(struct net_device *dev, struct rtnl_link_stats64 *dst)
{
	struct nb_net *nb = netdev_priv(dev);
	unsigned long irqf;

	spin_lock_irqsave(&nb->lock, irqf);
	memcpy(dst, &nb->lstats, sizeof(*dst));
	spin_unlock_irqrestore(&nb->lock, irqf);
}

/** @brief Accept an explicit address unless the device tree pinned one. */
static int nb_set_mac_address(struct net_device *dev, void *addr)
{
	struct nb_net *nb = netdev_priv(dev);

	if (nb->has_fixed_mac) {
		netdev_info(dev, "netlink: address is fixed by the device tree\n");
		return -EBUSY;
	}

	return eth_mac_addr(dev, addr);
}

const struct net_device_ops nb_netdev_ops = {
	.ndo_open = nb_open,
	.ndo_stop = nb_stop,
	.ndo_start_xmit = nb_start_xmit,
	.ndo_get_stats64 = nb_get_stats64,
	.ndo_set_mac_address = nb_set_mac_address,
};

/**
 * @brief Take the bridge station address as our own while the interface is idle.
 *
 * The address the access point associates with is the one the wireless medium
 * already knows this host by, so adopting it keeps the bridge from learning two
 * addresses for one station. The change is skipped rather than queued: the RTNL is
 * held by whoever is reconfiguring the network, and the next association report
 * offers the address again.
 */
void nb_net_adopt_mac(struct nb_net *nb, const u8 *mac)
{
	struct net_device *dev = nb->netdev;
	union {
		struct sockaddr sa;
		struct sockaddr_storage ss;
	} addr;

	if (nb->has_fixed_mac || !is_valid_ether_addr(mac) ||
	    ether_addr_equal(dev->dev_addr, mac))
		return;

	memcpy(addr.sa.sa_data, mac, ETH_ALEN);
	if (!rtnl_trylock())
		return;
	if (!netif_running(dev) && dev_set_mac_address(dev, NB_MAC_ARG(&addr), NULL))
		netdev_dbg(dev, "netlink: cannot adopt %pM\n", mac);
	rtnl_unlock();
}


/* ------------------------------------------------------- link instances */

/** @brief Read the address the device tree pinned for this link, if any. */
static void nb_read_fixed_mac(struct nb_net *nb, const struct device_node *np)
{
	const void *prop;
	int len;

	if (!np)
		return;

	prop = of_get_property(np, "local-mac-address", &len);
	if (!prop || len != ETH_ALEN)
		prop = of_get_property(np, "mac-address", &len);
	if (!prop || len != ETH_ALEN)
		return;

	memcpy(nb->fixed_mac, prop, ETH_ALEN);
	if (!is_valid_ether_addr(nb->fixed_mac))
		return;
	nb->has_fixed_mac = true;
}

static void nb_service_work(struct work_struct *work)
{
	struct nb_net *nb = container_of(to_delayed_work(work), struct nb_net, dwork);

	nb_link_service(nb);
	nb_link_reschedule(nb);
}

/**
 * @brief Build the interface and the engine, before the line itself is running.
 * @param parent	Bus device the interface belongs to, for the device tree and sysfs.
 * @param wq_name	Name suffix of the per-device work queue.
 * @param phy		Transport the engine will drive.
 * @param phy_priv	The binding's own state, which the engine hands straight back.
 *
 * Both bindings come through here, so the netdev, the scheduler and the credential
 * store exist once. What a phy may do to the line is decided from its operations, not
 * from the board: an SPI target advertises the SPI feature instead of the baud one and
 * has no ladder to walk. Returns an error pointer so a probe() can pass it on.
 */
struct nb_net *nb_net_alloc(struct device *parent, const char *wq_name,
			    const struct nb_phy_ops *phy, void *phy_priv)
{
	struct net_device *netdev;
	struct nb_net *nb;

	netdev = alloc_netdev(sizeof(*nb), NB_IF_TEMPLATE, NET_NAME_ENUM, nb_net_setup);
	if (!netdev)
		return ERR_PTR(-ENOMEM);

	nb = netdev_priv(netdev);
	nb->netdev = netdev;
	nb->phy = phy;
	nb->phy_priv = phy_priv;
	nb->baud = phy->rate;
	nb->auto_baud = baud_auto && phy->set_baud != NULL;
	nb->features = NB_FEATURE_LOG | NB_FEATURE_STATS;
	nb->features |= phy->spi ? NB_FEATURE_SPI : NB_FEATURE_BAUD;
	nb->tx_credit = NB_RX_WINDOW_BYTES;
	nb->rx_outstanding = NB_RX_WINDOW_BYTES;
	nb->next_req_id = 1u;
	nb->dec.cb = nb_on_frame;
	nb->dec.cb_ctx = nb;
	spin_lock_init(&nb->lock);
	mutex_init(&nb->ctrl);
	init_waitqueue_head(&nb->resp_wq);
	INIT_DELAYED_WORK(&nb->dwork, nb_service_work);

	nb->wq = alloc_ordered_workqueue("netbridge-%s", WQ_MEM_RECLAIM, wq_name);
	if (!nb->wq) {
		free_netdev(netdev);
		return ERR_PTR(-ENOMEM);
	}

	SET_NETDEV_DEV(netdev, parent);
	nb_read_fixed_mac(nb, parent->of_node);
	if (nb->has_fixed_mac)
		eth_hw_addr_set(netdev, nb->fixed_mac);
	else
		eth_hw_addr_random(netdev);
	netif_carrier_off(netdev);

	return nb;
}

/** @brief Publish the interface and let the scheduler start handshaking. */
int nb_net_register(struct nb_net *nb)
{
	int ret = register_netdev(nb->netdev);

	if (!ret)
		queue_delayed_work(nb->wq, &nb->dwork, 0);

	return ret;
}

/**
 * @brief Stop the engine and take the interface away, leaving the line to the phy.
 *
 * The order is what makes the teardown safe. Setting %NB_STOPPING first turns every
 * later entry point into a no-op, and because the scheduler tests that bit under the
 * same lock it uses to requeue, cancelling the work afterwards proves nothing will
 * touch the line again. Unregistering waits for the generic netlink commands that
 * still hold a reference to the netdev, so nb_net_release() can only run once no path
 * can reach the phy any more.
 */
void nb_net_quiesce(struct nb_net *nb)
{
	unsigned long irqf;

	spin_lock_irqsave(&nb->lock, irqf);
	__set_bit(NB_STOPPING, &nb->state);
	spin_unlock_irqrestore(&nb->lock, irqf);
	wake_up(&nb->resp_wq);

	cancel_delayed_work_sync(&nb->dwork);
	unregister_netdev(nb->netdev);
}

/** @brief Release what nb_net_alloc() created, once the phy has given the line back. */
void nb_net_release(struct nb_net *nb)
{
	destroy_workqueue(nb->wq);
	nb->wq = NULL;

	memzero_explicit(nb->cfg_pass, sizeof(nb->cfg_pass));
	nb->cfg_pass_len = 0;
	nb->cfg_valid = false;
	free_netdev(nb->netdev);
}

/* ---------------------------------------------------------------------- module */

/* Both bindings match the same compatible; the bus the node hangs under decides which
 * one claims it, so a board describes a UART or an SPI slave and never both. */
const struct of_device_id nb_of_match[] = {
	{ .compatible = NB_OF_COMPATIBLE },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, nb_of_match);

static int __init nb_init(void)
{
	int ret;

	nb_crc32c_build();

	ret = nb_genl_register();
	if (ret)
		return ret;

	ret = nb_serdev_register();
	if (ret)
		goto err_genl;

	ret = nb_spi_register();
	if (ret)
		goto err_serdev;

	return 0;

err_serdev:
	nb_serdev_unregister();
err_genl:
	nb_genl_unregister();

	return ret;
}

static void __exit nb_exit(void)
{
	nb_spi_unregister();
	nb_serdev_unregister();
	nb_genl_unregister();
}

module_init(nb_init);
module_exit(nb_exit);

MODULE_AUTHOR("netbridge contributors");
MODULE_DESCRIPTION("Linux kernel host for an STM32 <-> ESP32-C3 netlink bridge");
MODULE_LICENSE("GPL");
