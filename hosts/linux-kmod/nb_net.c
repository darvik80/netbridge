// SPDX-License-Identifier: MIT
/**
 * @file nb_net.c
 * @brief Ethernet netdev and serdev binding for the kernel netlink host.
 *
 * One nb0-style interface appears per serdev slave the device tree describes. The
 * interface is ordinary Ethernet: the bridge forwards whatever the access point
 * gives its station, so the netdev carries IP, ARP and everything else unchanged,
 * and the only difference to the userspace host is that received frames arrive
 * through netif_rx() instead of a TAP read.
 */

#include <linux/etherdevice.h>
#include <linux/module.h>
#include <linux/netdevice.h>
#include <linux/of.h>
#include <linux/rtnetlink.h>
#include <linux/serdev.h>
#include <linux/skbuff.h>
#include <linux/string.h>

#include "netbridge.h"

static bool baud_auto = true;
module_param(baud_auto, bool, 0644);
MODULE_PARM_DESC(baud_auto,
		 "Raise the line rate to the fastest the wiring survives (default: on)");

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
static int nb_set_mac_address(struct net_device *dev, void *addr,
			      struct netlink_ext_ack *extack)
{
	struct nb_net *nb = netdev_priv(dev);

	if (nb->has_fixed_mac) {
		NL_SET_ERR_MSG(extack, "address fixed by the device tree");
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
	struct sockaddr sa;

	if (nb->has_fixed_mac || !is_valid_ether_addr(mac) ||
	    ether_addr_equal(dev->dev_addr, mac))
		return;

	memcpy(sa.sa_data, mac, ETH_ALEN);
	if (!rtnl_trylock())
		return;
	if (!netif_running(dev) && dev_set_mac_address(dev, &sa, NULL))
		netdev_dbg(dev, "netlink: cannot adopt %pM\n", mac);
	rtnl_unlock();
}

/* ----------------------------------------------------------------------- serdev */

static void nb_receive_buf(struct serdev_device *sdev, const u8 *data, size_t len)
{
	nb_rx_bytes(serdev_device_get_drvdata(sdev), data, len);
}

static const struct serdev_device_ops nb_serdev_ops = {
	.write_buf = serdev_device_write_buf,
	.write_room = serdev_device_write_room,
	.wait_until_sent = serdev_device_wait_until_sent,
	.receive_buf = nb_receive_buf,
};

/** @brief Read the address the device tree pinned for this link, if any. */
static void nb_read_fixed_mac(struct nb_net *nb)
{
	const struct device_node *np = nb->sdev->dev.of_node;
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

static int nb_serdev_probe(struct serdev_device *sdev)
{
	struct net_device *netdev;
	struct nb_net *nb;
	int ret;

	netdev = alloc_netdev(sizeof(*nb), NB_IF_TEMPLATE, NET_NAME_ENUM, nb_net_setup);
	if (!netdev)
		return -ENOMEM;

	nb = netdev_priv(netdev);
	nb->netdev = netdev;
	nb->sdev = sdev;
	nb->baud = NB_DEFAULT_BAUD;
	nb->auto_baud = baud_auto;
	nb->features = NB_FEATURE_BAUD | NB_FEATURE_LOG | NB_FEATURE_STATS;
	nb->tx_credit = NB_RX_WINDOW_BYTES;
	nb->rx_outstanding = NB_RX_WINDOW_BYTES;
	nb->next_req_id = 1u;
	nb->dec.cb = nb_on_frame;
	nb->dec.cb_ctx = nb;
	spin_lock_init(&nb->lock);
	mutex_init(&nb->ctrl);
	init_waitqueue_head(&nb->resp_wq);
	INIT_DELAYED_WORK(&nb->dwork, nb_service_work);

	nb->wq = alloc_ordered_workqueue("netbridge-%s", WQ_MEM_RECLAIM,
					 dev_name(&sdev->dev));
	if (!nb->wq) {
		ret = -ENOMEM;
		goto err_free;
	}

	SET_NETDEV_DEV(netdev, &sdev->dev);
	serdev_device_set_drvdata(sdev, nb);
	serdev_device_set_client_ops(sdev, &nb_serdev_ops);

	ret = serdev_device_open(sdev);
	if (ret)
		goto err_wq;
	serdev_device_set_baudrate(sdev, NB_DEFAULT_BAUD);
	serdev_device_set_flow_control(sdev, false);

	nb_read_fixed_mac(nb);
	if (nb->has_fixed_mac)
		eth_hw_addr_set(netdev, nb->fixed_mac);
	else
		eth_hw_addr_random(netdev);
	netif_carrier_off(netdev);

	ret = register_netdev(netdev);
	if (ret)
		goto err_close;

	queue_delayed_work(nb->wq, &nb->dwork, 0);
	netdev_info(netdev, "netlink: netbridge host on %s at %u baud, mac %pM\n",
		    dev_name(&sdev->dev), nb->baud, netdev->dev_addr);

	return 0;

err_close:
	serdev_device_close(sdev);
err_wq:
	destroy_workqueue(nb->wq);
err_free:
	free_netdev(netdev);

	return ret;
}

/**
 * @brief Take the interface away without leaving anything running behind it.
 *
 * The order is what makes the teardown safe. Stopping first turns every later entry
 * point into a no-op, cancelling the work proves the scheduler is off the line, and
 * unregistering waits for the generic netlink commands that still hold a reference to
 * the netdev, so the workqueue and the credentials can only be released once no path
 * can reach the UART any more.
 */
static void nb_serdev_remove(struct serdev_device *sdev)
{
	struct nb_net *nb = serdev_device_get_drvdata(sdev);
	struct workqueue_struct *wq;
	unsigned long irqf;

	spin_lock_irqsave(&nb->lock, irqf);
	__set_bit(NB_STOPPING, &nb->state);
	wq = nb->wq;
	nb->wq = NULL;
	spin_unlock_irqrestore(&nb->lock, irqf);
	wake_up(&nb->resp_wq);

	cancel_delayed_work_sync(&nb->dwork);
	unregister_netdev(nb->netdev);
	serdev_device_close(sdev);
	destroy_workqueue(wq);

	memzero_explicit(nb->cfg_pass, sizeof(nb->cfg_pass));
	nb->cfg_pass_len = 0;
	nb->cfg_valid = false;
	free_netdev(nb->netdev);
}

static const struct of_device_id nb_of_match[] = {
	{ .compatible = NB_OF_COMPATIBLE },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, nb_of_match);

static struct serdev_driver nb_driver = {
	.driver = {
		.name = NB_DRV_NAME,
		.of_match_table = nb_of_match,
	},
	.probe = nb_serdev_probe,
	.remove = nb_serdev_remove,
};

static int __init nb_init(void)
{
	int ret;

	nb_crc32c_build();

	ret = nb_genl_register();
	if (ret)
		return ret;

	ret = serdev_driver_register(&nb_driver);
	if (ret)
		nb_genl_unregister();

	return ret;
}

static void __exit nb_exit(void)
{
	serdev_driver_unregister(&nb_driver);
	nb_genl_unregister();
}

module_init(nb_init);
module_exit(nb_exit);

MODULE_AUTHOR("netbridge contributors");
MODULE_DESCRIPTION("Linux kernel host for an STM32 <-> ESP32-C3 netlink bridge");
MODULE_LICENSE("GPL");
