// SPDX-License-Identifier: MIT
/**
 * @file nb_spi.c
 * @brief SPI target binding of the kernel host: the bridge clocks, this side answers.
 *
 * The line keeps the contract the userspace host holds over a slave spidev: the bridge is
 * the master, owns clock and chip select, and opens one frame of NB_SPI_CHUNK bytes at
 * NB_SPI_SCK_HZ, so the host must have a transfer armed before the first clock edge
 * arrives. One message therefore stays outstanding at all times. When it completes, the
 * chunk the master wrote goes straight to the decoder and the next chunk is filled from the
 * transmit ring and re-armed in the same breath, from the completion context of the
 * controller; nothing here waits for the master to show up.
 *
 * READY, an optional GPIO, is the flow control the master reads: it clocks while the line
 * is high and probes at its idle interval while it is low, so a board that leaves the pin
 * unwired still works, only later.
 */

#include <linux/completion.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/jiffies.h>
#include <linux/kfifo.h>
#include <linux/module.h>
#include <linux/spi/spi.h>
#include <linux/string.h>
#include <linux/wait.h>

#include "netbridge.h"

/** @brief Patience for one abort pass of the teardown, and how often it is retried. */
#define NB_SPI_ABORT_MS		1000u
#define NB_SPI_ABORT_PASSES	3u

/** @brief One SPI line: the chunk in flight and the bytes queued behind it. */
struct nb_spi {
	struct spi_device	*spi;
	struct gpio_desc	*ready;	/**< NULL when the board does not wire the pin. */
	struct spi_message	msg;
	struct spi_transfer	xfer;
	u8			*tx;	/**< NB_SPI_CHUNK bytes the master reads next. */
	u8			*rx;	/**< NB_SPI_CHUNK bytes the master just wrote. */
	struct kfifo		queue;	/**< encoded frames waiting for a chunk slot. */
	wait_queue_head_t	space;
	struct completion	drained;
	spinlock_t		lock;	/**< queue, stopping, armed */
	bool			stopping;
	bool			armed;	/**< a chunk is, or is about to be, outstanding. */
};

/* ------------------------------------------------------------------ line access */

/** @brief Tell the master whether a chunk is waiting behind the armed one. */
static void nb_spi_signal(struct nb_spi *ns, bool queued)
{
	gpiod_set_value(ns->ready, queued);
}

static size_t nb_spi_room(struct nb_net *nb)
{
	struct nb_spi *ns = nb->phy_priv;
	unsigned long irqf;
	size_t room;

	spin_lock_irqsave(&ns->lock, irqf);
	room = kfifo_avail(&ns->queue);
	spin_unlock_irqrestore(&ns->lock, irqf);

	return room;
}

/**
 * @brief Queue bytes for the next chunk.
 *
 * READY goes up here rather than only when the chunk is refilled: the armed transfer is
 * already clocked out empty, so without this the master would sit on its idle probe while
 * bytes wait in the ring.
 */
static ssize_t nb_spi_write(struct nb_net *nb, const u8 *data, size_t len)
{
	struct nb_spi *ns = nb->phy_priv;
	unsigned long irqf;
	size_t taken;

	spin_lock_irqsave(&ns->lock, irqf);
	taken = kfifo_in(&ns->queue, data, len);
	spin_unlock_irqrestore(&ns->lock, irqf);

	if (taken != 0u)
		nb_spi_signal(ns, true);

	return (ssize_t)taken;
}

/** @brief true once the ring has reached the line or the binding is coming down. */
static bool nb_spi_drained(struct nb_spi *ns)
{
	unsigned long irqf;
	bool empty;

	spin_lock_irqsave(&ns->lock, irqf);
	empty = kfifo_is_empty(&ns->queue) || ns->stopping;
	spin_unlock_irqrestore(&ns->lock, irqf);

	return empty;
}

static void nb_spi_wait_idle(struct nb_net *nb, unsigned long timeout)
{
	struct nb_spi *ns = nb->phy_priv;

	wait_event_timeout(ns->space, nb_spi_drained(ns), timeout);
}

/**
 * @brief Drop everything the ring still holds.
 *
 * The chunk already armed keeps its content and can still be clocked out; those bytes are
 * past the point of recall, as they are on a UART write in flight.
 */
static void nb_spi_flush(struct nb_net *nb)
{
	struct nb_spi *ns = nb->phy_priv;
	unsigned long irqf;

	spin_lock_irqsave(&ns->lock, irqf);
	kfifo_reset(&ns->queue);
	spin_unlock_irqrestore(&ns->lock, irqf);

	nb_spi_signal(ns, false);
	wake_up(&ns->space);
}

static const struct nb_phy_ops nb_spi_phy = {
	.name		= "SPI",
	.spi		= true,
	.rate		= NB_SPI_SCK_HZ,
	.room		= nb_spi_room,
	.write		= nb_spi_write,
	.wait_idle	= nb_spi_wait_idle,
	.flush		= nb_spi_flush,
	/* No set_baud: a target takes the clock its master gives it, and the bridge side
	 * of this link runs its SPI from a fixed prescaler, so there is no ladder. */
};

/* ----------------------------------------------------------------------- the pump */

/**
 * @brief Load the next chunk and hand it to the controller.
 *
 * A short chunk is zero-padded, which the decoder reads as delimiters, exactly as the
 * userspace host pads the tail of its frame. Claiming the armed flag under the lock before
 * queueing is what lets remove() tell a chunk that is still to come from one that is over.
 */
static void nb_spi_refill(struct nb_spi *ns)
{
	struct nb_net *nb = spi_get_drvdata(ns->spi);
	unsigned long irqf;
	size_t n, left;
	int ret;

	spin_lock_irqsave(&ns->lock, irqf);
	if (ns->stopping) {
		ns->armed = false;
		spin_unlock_irqrestore(&ns->lock, irqf);
		complete(&ns->drained);

		return;
	}
	n = kfifo_out(&ns->queue, ns->tx, NB_SPI_CHUNK);
	left = kfifo_len(&ns->queue);
	ns->armed = true;
	spin_unlock_irqrestore(&ns->lock, irqf);

	if (n < NB_SPI_CHUNK)
		memset(ns->tx + n, 0, NB_SPI_CHUNK - n);

	nb_spi_signal(ns, left != 0u);
	wake_up(&ns->space);

	ret = spi_async(ns->spi, &ns->msg);
	if (!ret)
		return;

	netdev_warn(nb->netdev, "netlink: cannot re-arm the spi chunk (%d)\n", ret);
	spin_lock_irqsave(&ns->lock, irqf);
	ns->armed = false;
	spin_unlock_irqrestore(&ns->lock, irqf);
	complete(&ns->drained);
}

/**
 * @brief End of one chunk: deliver what came in, then arm the next one.
 *
 * Runs in the context the SPI core uses to finish a message, which is why the bytes go
 * straight to nb_rx_bytes(): the decoder takes a spinlock, leaves what the scheduler has to
 * do in the state bits, and never sleeps. Re-arming from here keeps the line empty only as
 * long as the controller needs to pick the message up again.
 */
static void nb_spi_complete(void *ctx)
{
	struct nb_spi *ns = ctx;
	struct nb_net *nb = spi_get_drvdata(ns->spi);

	if (ns->msg.status) {
		if (net_ratelimit())
			netdev_warn(nb->netdev, "netlink: spi chunk failed (%d)\n",
				    ns->msg.status);
	} else {
		nb_rx_bytes(nb, ns->rx, NB_SPI_CHUNK);
	}

	nb_spi_refill(ns);
}

/* -------------------------------------------------------------------- spi binding */

static int nb_spi_probe(struct spi_device *spi)
{
	struct nb_net *nb;
	struct nb_spi *ns;
	int ret;

	if (!spi_controller_is_target(spi->controller)) {
		dev_err(&spi->dev, "netlink: the controller is a master, but the bridge owns the clock\n");
		return -EINVAL;
	}
	if (spi->mode & (SPI_CPOL | SPI_CPHA)) {
		dev_err(&spi->dev, "netlink: the bridge speaks spi mode 0, this node asks for mode %u\n",
			spi->mode);
		return -EINVAL;
	}

	ns = devm_kzalloc(&spi->dev, sizeof(*ns), GFP_KERNEL);
	if (!ns)
		return -ENOMEM;

	ns->spi = spi;
	ns->tx = devm_kzalloc(&spi->dev, NB_SPI_CHUNK, GFP_KERNEL);
	ns->rx = devm_kzalloc(&spi->dev, NB_SPI_CHUNK, GFP_KERNEL);
	if (!ns->tx || !ns->rx)
		return -ENOMEM;

	ns->ready = devm_gpiod_get_optional(&spi->dev, "ready", GPIOD_OUT_LOW);
	if (IS_ERR(ns->ready))
		return dev_err_probe(&spi->dev, PTR_ERR(ns->ready),
				     "netlink: ready-gpios is unusable\n");

	spin_lock_init(&ns->lock);
	init_waitqueue_head(&ns->space);
	init_completion(&ns->drained);

	ret = kfifo_alloc(&ns->queue, NB_SPI_TX_RING, GFP_KERNEL);
	if (ret)
		return ret;

	nb = nb_net_alloc(&spi->dev, dev_name(&spi->dev), &nb_spi_phy, ns);
	if (IS_ERR(nb)) {
		ret = PTR_ERR(nb);
		goto err_fifo;
	}
	spi_set_drvdata(spi, nb);

	spi_message_init_with_transfers(&ns->msg, &ns->xfer, 1);
	ns->xfer.tx_buf = ns->tx;
	ns->xfer.rx_buf = ns->rx;
	ns->xfer.len = NB_SPI_CHUNK;
	ns->msg.complete = nb_spi_complete;
	ns->msg.context = ns;

	/* The interface comes before the first chunk: a bridge that is already clocking
	 * would otherwise find a netdev nobody has registered. */
	ret = nb_net_register(nb);
	if (ret)
		goto err_release;

	ns->armed = true;
	ret = spi_async(spi, &ns->msg);
	if (ret) {
		ns->armed = false;
		nb_net_quiesce(nb);
		nb_net_release(nb);

		return dev_err_probe(&spi->dev, ret, "netlink: cannot arm the first chunk\n");
	}

	netdev_info(nb->netdev, "netlink: netbridge host on %s spi, %u Hz, mac %pM\n",
		    dev_name(&spi->dev), nb->baud, nb->netdev->dev_addr);

	return 0;

err_release:
	nb_net_release(nb);
err_fifo:
	kfifo_free(&ns->queue);

	return ret;
}

/**
 * @brief Stop the pump before anything the engine still needs is freed.
 *
 * A target transfer ends when the master clocks it, so remove() cannot simply wait for it:
 * it aborts the outstanding chunk, which makes the completion callback run once more, and
 * the callback refuses to re-arm while the stopping flag is up. The flag and the armed
 * claim are taken under the same lock, so a re-arm that raced past the first abort is
 * caught by the next pass.
 */
static void nb_spi_remove(struct spi_device *spi)
{
	struct nb_net *nb = spi_get_drvdata(spi);
	struct nb_spi *ns = nb->phy_priv;
	unsigned long irqf;
	unsigned int pass;
	bool armed;

	spin_lock_irqsave(&ns->lock, irqf);
	ns->stopping = true;
	armed = ns->armed;
	spin_unlock_irqrestore(&ns->lock, irqf);

	nb_spi_signal(ns, false);

	for (pass = 0; armed && pass < NB_SPI_ABORT_PASSES; ++pass) {
		spi_target_abort(spi);
		if (!wait_for_completion_timeout(&ns->drained,
						 msecs_to_jiffies(NB_SPI_ABORT_MS)))
			continue;

		spin_lock_irqsave(&ns->lock, irqf);
		armed = ns->armed;
		spin_unlock_irqrestore(&ns->lock, irqf);
	}

	if (armed)
		netdev_warn(nb->netdev, "netlink: spi chunk still armed, detaching anyway\n");

	nb_net_quiesce(nb);
	nb_net_release(nb);
	kfifo_free(&ns->queue);
}

static struct spi_driver nb_spi_driver = {
	.probe		= nb_spi_probe,
	.remove		= nb_spi_remove,
	.driver	= {
		.name		= NB_DRV_NAME "-spi",
		.of_match_table	= nb_of_match,
	},
};

int nb_spi_register(void)
{
	return spi_register_driver(&nb_spi_driver);
}

void nb_spi_unregister(void)
{
	spi_unregister_driver(&nb_spi_driver);
}
