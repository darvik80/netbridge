// SPDX-License-Identifier: MIT
/**
 * @file nb_serdev.c
 * @brief UART binding of the kernel host: the serdev slave the engine drives.
 *
 * The device tree hangs a netbridge node under a UART controller, which the serial core
 * registers as a serdev slave, and this file is everything that is specific to talking
 * over that line: opening it at the boot rate, feeding the decoder from the tty drain,
 * and answering the rate changes the baud ladder asks for. The interface itself, the
 * scheduler and the credentials come from nb_net.c, so the SPI binding can offer the
 * same link without repeating any of it.
 */

#include <linux/serdev.h>

#include "netbridge.h"

#if !IS_ENABLED(CONFIG_SERIAL_DEV_CTRL_TTYPORT)
#error "the netbridge UART host needs CONFIG_SERIAL_DEV_CTRL_TTYPORT"
#endif

/**
 * @brief Return type of the serdev receive callback.
 *
 * The callback counts the bytes it took. That count was an int until 6.8, a ssize_t in
 * 6.8 and has been a size_t since 6.9, so the driver's signature follows the kernel it
 * is built against rather than the other way round.
 */
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 9, 0)
#define NB_RX_RET	size_t
#elif LINUX_VERSION_CODE >= KERNEL_VERSION(6, 8, 0)
#define NB_RX_RET	ssize_t
#else
#define NB_RX_RET	int
#endif

/* ------------------------------------------------------------------ line access */

/**
 * @brief Bytes the line can take without waiting.
 *
 * The serdev room query was removed in 6.15 with no in-tree user left. Nothing is lost
 * by it here: tty_write() clamps the copy to the space it has and reports the shorter
 * count, which the drain already treats as the line being busy, so a newer kernel is
 * simply told that no write the engine can build is too large for the line.
 */
static size_t nb_uart_room(struct nb_net *nb)
{
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 15, 0)
	return ARRAY_SIZE(nb->drain);
#else
	int room = serdev_device_write_room(nb->phy_priv);

	return room > 0 ? (size_t)room : 0;
#endif
}

static ssize_t nb_uart_write(struct nb_net *nb, const u8 *data, size_t len)
{
	return serdev_device_write_buf(nb->phy_priv, data, len);
}

static void nb_uart_wait_idle(struct nb_net *nb, unsigned long timeout)
{
	serdev_device_wait_until_sent(nb->phy_priv, (long)timeout);
}

static void nb_uart_flush(struct nb_net *nb)
{
	serdev_device_write_flush(nb->phy_priv);
}

/**
 * @brief Move the line to @p rate and report whether the serial core delivered it.
 *
 * serdev_device_set_baudrate() returns the rate the UART actually ended up with, which
 * is how the ladder learns that a controller with a 24 MHz clock cannot generate the
 * 42 MHz divisors the bridge side uses.
 */
static int nb_uart_set_baud(struct nb_net *nb, u32 rate)
{
	unsigned int got = serdev_device_set_baudrate(nb->phy_priv, rate);

	nb->baud = got;

	return got == rate ? 0 : -ERANGE;
}

static const struct nb_phy_ops nb_uart_phy = {
	.name		= "UART",
	.spi		= false,
	.rate		= NB_DEFAULT_BAUD,
	.room		= nb_uart_room,
	.write		= nb_uart_write,
	.wait_idle	= nb_uart_wait_idle,
	.flush		= nb_uart_flush,
	.set_baud	= nb_uart_set_baud,
};

/* ------------------------------------------------------------------ serdev glue */

/**
 * @brief Feed the decoder with everything the line delivered.
 *
 * The count returned is the whole buffer: the decoder keeps what it cannot yet
 * assemble, and reporting less would make the tty discard the tail of a frame. This is
 * the drain context, so nothing here may sleep or take the RTNL.
 */
static NB_RX_RET nb_receive_buf(struct serdev_device *sdev, const u8 *data, size_t len)
{
	nb_rx_bytes(serdev_device_get_drvdata(sdev), data, len);

	return len;
}

/** @brief The line has room again, so the pending slots can go now. */
static void nb_write_wakeup(struct serdev_device *sdev)
{
	nb_kick(serdev_device_get_drvdata(sdev));
}

static const struct serdev_device_ops nb_serdev_ops = {
	.receive_buf	= nb_receive_buf,
	.write_wakeup	= nb_write_wakeup,
};

static int nb_serdev_probe(struct serdev_device *sdev)
{
	struct nb_net *nb;
	int ret;

	nb = nb_net_alloc(&sdev->dev, dev_name(&sdev->dev), &nb_uart_phy, sdev);
	if (IS_ERR(nb))
		return PTR_ERR(nb);

	serdev_device_set_drvdata(sdev, nb);
	serdev_device_set_client_ops(sdev, &nb_serdev_ops);

	ret = serdev_device_open(sdev);
	if (ret)
		goto err_release;

	serdev_device_set_baudrate(sdev, NB_DEFAULT_BAUD);
	serdev_device_set_flow_control(sdev, false);

	ret = nb_net_register(nb);
	if (ret)
		goto err_close;

	netdev_info(nb->netdev, "netlink: netbridge host on %s at %u baud, mac %pM\n",
		    dev_name(&sdev->dev), nb->baud, nb->netdev->dev_addr);

	return 0;

err_close:
	serdev_device_close(sdev);
err_release:
	nb_net_release(nb);

	return ret;
}

/**
 * @brief Give the line back in the order the engine expects.
 *
 * The shared teardown stops the scheduler and removes the interface; only closing the
 * device is the UART's own, and it has to happen after that, while nothing can reach
 * the transmit queue any more.
 */
static void nb_serdev_remove(struct serdev_device *sdev)
{
	struct nb_net *nb = serdev_device_get_drvdata(sdev);

	nb_net_quiesce(nb);
	serdev_device_close(sdev);
	nb_net_release(nb);
}

static struct serdev_device_driver nb_serdev_driver = {
	.probe		= nb_serdev_probe,
	.remove		= nb_serdev_remove,
	.driver	= {
		.name		= NB_DRV_NAME,
		.of_match_table	= nb_of_match,
	},
};

int nb_serdev_register(void)
{
	return serdev_device_driver_register(&nb_serdev_driver);
}

void nb_serdev_unregister(void)
{
	serdev_device_driver_unregister(&nb_serdev_driver);
}
