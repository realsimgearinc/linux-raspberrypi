/*
 * rsg28-i2c.c
 *
 * RSG28 Mutlifunction Interface Driver
 *
 * Copyright (C) 2025, RealSimGear Inc
 *
 * Author: Christopher Collins <chris@realsimgear.com>
 */

/* the RSG28 contains an embedded MCU which handles the physical IO and the
 * MIPI-DCS like control channel for the integrated LCD display.
 *
 * Because these functions share an interrupt, we provide a driver to handle
 * the running the DCS transcations asychronously whilst also handling
 * interrupts and exporting the input events to a userspace endpoint (char
 * device)
 */

#include <linux/mfd/rsg28-i2c.h>
#include "rsg28-i2c-private.h"

#include <linux/kernel.h>
#include <linux/cdev.h>
#include <linux/completion.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/gpio.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/ring_buffer.h>
#include <linux/semaphore.h>
#include <linux/export.h>
#include <linux/wait.h>

/* maximum write length for a DCS transaction.  (set by the MCU firmware).
 */
#define DCS_MAX_TXN_SIZE 31
#define RSG28_GPIO_INT_NAME		"irq"

struct rsg28_i2c_data {
	struct gpio_desc *interrupt_gpio;
	int irq;
	dev_t event_dev;
	struct cdev cdev;
	/* internal state tracking */
	u8 active_intr_mask;

	/* event queue */

	/* protect the event ring buffer internals */
	struct mutex event_queue_mutex;
	/* used by enable/disable to make sure only one consumer can have the
	   event state enabled/disabled, and to enforce ordering.  */
	struct semaphore event_consumer_semaphore;
	/* append operation wait */
	struct wait_queue_head event_queue_wait;
	/* event ring size in bytes, not entries! */
	size_t event_ring_size;
	struct rsg28_event *event_ring;
	uintptr_t event_ring_head;
	uintptr_t event_ring_tail;

	struct i2c_client *client;
	struct mutex i2c_mutex;

	struct mutex dcs_mutex;
	struct completion dcs_completion;
};

#define EVT_RING_SIZE_COUNT(d) ((d)->event_ring_size/sizeof(struct rsg28_event))

struct rsg28_evt_consumer {
	struct rsg28_i2c_data *rsg28_data;
};

static struct file_operations rsg28_i2c_evt_fops;

static void rsg28_ring_append(struct rsg28_i2c_data *rsg28_data,
			      const struct rsg28_event *ring_data)
{
	mutex_lock(&rsg28_data->event_queue_mutex);

	memcpy(rsg28_data->event_ring + rsg28_data->event_ring_tail, ring_data, sizeof(*ring_data));
	rsg28_data->event_ring_tail = (rsg28_data->event_ring_tail+1)%EVT_RING_SIZE_COUNT(rsg28_data);
	if (rsg28_data->event_ring_head == rsg28_data->event_ring_tail) {
		printk(KERN_ERR "rsg28-i2c: event ringbuffer overflowed. event discarded.\n");
		rsg28_data->event_ring_head = (rsg28_data->event_ring_head+1)%EVT_RING_SIZE_COUNT(rsg28_data);
	}

	mutex_unlock(&rsg28_data->event_queue_mutex);

	/* and notify ring consumers that there's consumable data available */
	wake_up(&rsg28_data->event_queue_wait);
}

/* gets data from the event ring without blocking. */
static int rsg28_ring_get(struct rsg28_i2c_data *rsg28_data,
			  struct rsg28_event *ring_data)
{
	int rv = 0;
	rv = mutex_lock_interruptible(&rsg28_data->event_queue_mutex);
	if (rv < 0) {
		return rv;
	}
	if (rsg28_data->event_ring_head != rsg28_data->event_ring_tail) {
		rv = sizeof(*ring_data);
		memcpy(ring_data, rsg28_data->event_ring + rsg28_data->event_ring_head, sizeof(*ring_data));
		rsg28_data->event_ring_head = (rsg28_data->event_ring_head + 1) % EVT_RING_SIZE_COUNT(rsg28_data);
	} else {
		rv = -EAGAIN;
	}
	mutex_unlock(&rsg28_data->event_queue_mutex);

	return rv;
}

static int rsg28_ring_is_empty(struct rsg28_i2c_data *rsg28_data)
{
	int rv;
	mutex_lock(&rsg28_data->event_queue_mutex);
	rv = (rsg28_data->event_ring_head == rsg28_data->event_ring_tail);
	mutex_unlock(&rsg28_data->event_queue_mutex);

	return rv;
}

static void rsg28_ring_clear(struct rsg28_i2c_data *rsg28_data)
{
	mutex_lock(&rsg28_data->event_queue_mutex);
	rsg28_data->event_ring_head = rsg28_data->event_ring_tail = 0;
	mutex_unlock(&rsg28_data->event_queue_mutex);
}

static int rsg28_i2c_do_rx(struct rsg28_i2c_data *data, uint8_t cmd_byte,
			   uint8_t *rx_data, size_t rx_size)
{
	int rv = 0;

	mutex_lock_io(&data->i2c_mutex);

	rv = i2c_master_send(data->client, &cmd_byte, sizeof(cmd_byte));
	if (rv < 0) {
		goto finish;
	}
	if (rx_size > 0) {
		rv = i2c_master_recv(data->client, rx_data, rx_size);
		if (rv < 0) {
			goto finish;
		}
	}
finish:
	mutex_unlock(&data->i2c_mutex);
	return rv;
}

static int rsg28_i2c_do_tx(struct rsg28_i2c_data *data, const uint8_t *tx_data,
			   size_t tx_size)
{
	int rv = 0;

	mutex_lock_io(&data->i2c_mutex);

	rv = i2c_master_send(data->client, tx_data, tx_size);

	mutex_unlock(&data->i2c_mutex);
	return rv;
}

/* NOTE: I screwed up when I designed the I2C protocol for this controller and
   did not include atomic mutation operations for the interrupt mask.

   Emulate that by doing the modifications on the host, and asserting the new
   state, and rolling back if the state update didn't take.

   This means that all interrupt manipulation though needs to happen through
   these helpers:  rsg28_i2c_enable_intr and rsg28_i2c_disable_intr.
*/

static int rsg28_i2c_enable_intr(struct rsg28_i2c_data *data, u8 intr_mask)
{
	int rv = 0;
	u8 old_mask;
	mutex_lock_io(&data->i2c_mutex);

	old_mask = data->active_intr_mask;
	data->active_intr_mask |= intr_mask;
	if (old_mask != data->active_intr_mask) {
		u8 cmd_buf[] = { RSG28_CMD_SET_INTERRUPT_MASK,
				 data->active_intr_mask };

		rv = i2c_master_send(data->client, cmd_buf, sizeof(cmd_buf));
		if (rv < 0) {
			data->active_intr_mask = old_mask;
		}
	}
	mutex_unlock(&data->i2c_mutex);

	return rv;
}

static int rsg28_i2c_disable_intr(struct rsg28_i2c_data *data, u8 intr_mask)
{
	int rv = 0;
	u8 old_mask;
	mutex_lock_io(&data->i2c_mutex);

	old_mask = data->active_intr_mask;
	data->active_intr_mask = data->active_intr_mask & (~intr_mask);
	if (data->active_intr_mask != old_mask) {
		u8 cmd_buf[] = { RSG28_CMD_SET_INTERRUPT_MASK,
				 data->active_intr_mask };

		rv = i2c_master_send(data->client, cmd_buf, sizeof(cmd_buf));
		if (rv < 0) {
			data->active_intr_mask = old_mask;
		}
	}

	mutex_unlock(&data->i2c_mutex);

	return rv;
}

static int rsg28_ack_irq(struct rsg28_i2c_data *data, uint8_t irq_fl)
{
	/* MIPI event has finished, stream out the ACK and release the sem. */
	const uint8_t ack_cmd[] = { RSG28_CMD_ACK_INTERRUPT,
				    irq_fl };
	return rsg28_i2c_do_tx(data, ack_cmd, sizeof(ack_cmd));
}

static irqreturn_t rsg28_irq_bh(int irq, void *dev_id)
{
	const struct device *dev = dev_id;
	struct rsg28_i2c_data *data = dev_get_drvdata(dev);
	int rv = 0;
	uint8_t ack_interrupts = 1;
	uint8_t status_buf[1];
	bool did_ack = false;

	while (ack_interrupts != 0) {
		ack_interrupts = 0;

		rv = rsg28_i2c_do_rx(data, RSG28_CMD_STATUS, status_buf,
				     sizeof(status_buf));
		if (rv < 0) {
			break;
		}

		if ((status_buf[0] & RSG28_STATUS_MIPI_COMPLETED) != 0) {
			/* MIPI event has finished, stream out the ACK and release the sem. */
			rv = rsg28_ack_irq(data, RSG28_STATUS_MIPI_COMPLETED);
			if (rv < 0) {
				goto finish;
			}
			complete(&data->dcs_completion);
			ack_interrupts |= RSG28_STATUS_MIPI_COMPLETED;
		}
		/* if we've enabled event interrupts (because the device is open)
		   drain any pending events from the embedded micro's ring buffer
		*/
		if (((data->active_intr_mask & RSG28_STATUS_EVENT_UPDATE) != 0) &&
		    ((status_buf[0] & RSG28_STATUS_EVENT_UPDATE) != 0)) {
			struct rsg28_event evtbuf;
			while ((rv = rsg28_i2c_do_rx(data, RSG28_CMD_READ_EVENT,
						     (uint8_t *)&evtbuf,
						     sizeof(evtbuf))) > 0) {
				if (evtbuf.event_flags & RSG28_EV_FL_VALID) {
					rsg28_ring_append(data, &evtbuf);
				} else {
					break;
				}
			}
			if (rv < 0) {
				printk(KERN_ERR "rsg28-i2c: got I2C error during interrupt BH\n");
			}
			ack_interrupts |= RSG28_STATUS_EVENT_UPDATE;
		}
		if (ack_interrupts != 0) {
			did_ack = true;
			rv = rsg28_ack_irq(data, ack_interrupts);
			if (rv < 0) {
				printk(KERN_ERR "rsg28-i2c: error %d whilst ACKing interrupts.\n", rv);
				break;
			}
		}
	}
finish:
	if (did_ack) {
		return IRQ_HANDLED;
	} else {
		return IRQ_NONE;
	}
}

int rsg28_i2c_set_panel_rst(struct rsg28_i2c_data *rsg28, bool assert_reset)
{
	u8 cmd_buf[] = {
		RSG28_CMD_SET_LCD_RESET,
		assert_reset?1:0,
	};
	return rsg28_i2c_do_tx(rsg28, cmd_buf, sizeof(cmd_buf));
}
EXPORT_SYMBOL(rsg28_i2c_set_panel_rst);


int rsg28_i2c_dcs_tx(struct rsg28_i2c_data *rsg28, const void *buf_start,
		     unsigned buf_len)
{
	int rv = 0;
	u8 cmd_buf[DCS_MAX_TXN_SIZE + 1] = {
		RSG28_CMD_MIPI_WRITE,
	};
	if (buf_len > DCS_MAX_TXN_SIZE) {
		return -EINVAL;
	}
	memcpy(cmd_buf + 1, buf_start, buf_len);
	/* first, attempt ot take the DCS transaction semaphore, blocking any other attempts to stack on DCS operations */
	rv = mutex_lock_interruptible(&rsg28->dcs_mutex);
	if (rv < 0) {
		return rv;
	}

	/* forcibly enable the DCS completion interrupt */
	rv = rsg28_i2c_enable_intr(rsg28, RSG28_INTERRUPT_MASK_MIPI_INT);
	if (rv < 0) {
		/* failed to set the interrupt mask - immediately release the DCS mutex */
		mutex_unlock(&rsg28->dcs_mutex);
		return rv;
	}

	rv = rsg28_i2c_do_tx(rsg28, cmd_buf, buf_len + 1);
	if (rv < 0) {
		/* failed to send the command - immediately release the DCS mutex */
		mutex_unlock(&rsg28->dcs_mutex);
		return rv;
	}

	wait_for_completion(&rsg28->dcs_completion);
	/* put the completion back into the ready to go state. */
	reinit_completion(&rsg28->dcs_completion);
	/* release the DCS operation mutex */
	mutex_unlock(&rsg28->dcs_mutex);
	return 0;
}
EXPORT_SYMBOL(rsg28_i2c_dcs_tx);

static int rsg28_evt_enable(struct rsg28_i2c_data *rsg28)
{
	int rv;
	u8 clear_events[] = {
		RSG28_CMD_CLEAR_EVENT,
	};

	printk(KERN_INFO "rsg28-i2c: Enabling Event Stream\n");
	rv = down_trylock(&rsg28->event_consumer_semaphore);
	if (rv < 0) {
		return rv;
	}
	printk(KERN_DEBUG "rsg28-i2c: Got Semaphore\n");

	/* increment ref count so we can't get unloaded whilst active. */
	get_device(&rsg28->client->dev);
	printk(KERN_DEBUG "rsg28-i2c: Got Device\n");

	/* empty the ring buffer */
	rsg28_ring_clear(rsg28);

	printk(KERN_DEBUG "rsg28-i2c: clear event ring\n");

	rv = rsg28_i2c_enable_intr(rsg28, RSG28_INTERRUPT_MASK_BUTTON_INT);
	if (rv < 0) {
		return rv;
	}
	printk(KERN_DEBUG "rsg28-i2c: unmasked event interrupt\n");

	//FIXME: get the initial buttons state and synthesize a button event if the button is held.
	rv = rsg28_i2c_do_tx(rsg28, clear_events, sizeof(clear_events));
	if (rv < 0) {
		return rv;
	}
	printk(KERN_DEBUG "rsg28-i2c: cleared device event queue\n");

	return 0;
}

static void rsg28_evt_disable(struct rsg28_i2c_data *rsg28)
{
	printk(KERN_INFO "rsg28-i2c: disabling event stream\n");

	rsg28_i2c_disable_intr(rsg28, RSG28_INTERRUPT_MASK_BUTTON_INT);

	printk(KERN_DEBUG "rsg28-i2c: maked event interrupt\n");

	up(&rsg28->event_consumer_semaphore);

	printk(KERN_DEBUG "rsg28-i2c: released device semaphore\n");

	put_device(&rsg28->client->dev);

	printk(KERN_DEBUG "rsg28-i2c: released module\n");
}

static int rsg28_i2c_evt_open(struct inode *f_inode, struct file *f_file)
{
	struct rsg28_evt_consumer *consumer = NULL;
	int rv = 0;
	struct rsg28_i2c_data *rsg28 =
		container_of(f_inode->i_cdev, struct rsg28_i2c_data, cdev);

	if (iminor(f_inode) != MINOR(rsg28->event_dev)) {
		return -ENOENT;
	}

	/* allocate the consumer object */
	consumer = devm_kzalloc(&rsg28->client->dev, sizeof(*consumer),
				GFP_KERNEL);
	if (NULL == consumer) {
		return -ENOMEM;
	}

	consumer->rsg28_data = rsg28;
	f_file->private_data = consumer;

	/* now that we've opened the device, enable the event processing */
	rv = rsg28_evt_enable(rsg28);
	if (rv < 0) {
		return rv;
	}

	return 0;
}

static int rsg28_i2c_evt_release(struct inode *f_inode, struct file *f_file)
{
	struct rsg28_i2c_data *rsg28 =
		container_of(f_inode->i_cdev, struct rsg28_i2c_data, cdev);
	/* should never happen! */
	if (f_file->private_data == NULL) {
		return -EIO;
	}

	rsg28_evt_disable(rsg28);

	/* release the memory held by the consumer structure */
	devm_kfree(&rsg28->client->dev, f_file->private_data);
	f_file->private_data = NULL;

	return 0;
}

static ssize_t rsg28_i2c_evt_read(struct file *filp, char __user *buff,
				  size_t count, loff_t *offp)
{
	struct rsg28_evt_consumer *consumer = filp->private_data;
	int rv;

	if (consumer == NULL) {
		return -EIO;
	}
	if (count == 0) {
		return 0;
	}
	while (true) {
		struct rsg28_event ev_data;
		DEFINE_WAIT(eq_wait);

		rv = rsg28_ring_get(consumer->rsg28_data, &ev_data);
		if (rv < 0 && rv != -EAGAIN) {
			/* most error conditions including signal interrupts. */
			return rv;
		} else if (rv >= 0) {
			/* successful fetch -> successful read. */
			unsigned realcount = count;
			if (count > sizeof(ev_data)) {
				realcount = sizeof(ev_data);
			}
			rv = copy_to_user(buff, &ev_data, realcount);
			if (rv >= 0) {
				return realcount - rv;
			}
			return rv;
		}
		if ((filp->f_flags & O_NONBLOCK) != 0) {
			/* if we're O_NONBLOCK, never block here, instead raise the
			   EAGAIN that would be in rv at this point. */
			return rv;
		}
		/* yield whilst we wait for the hardware to emit more events */
		rv = wait_event_interruptible(consumer->rsg28_data->event_queue_wait,
					      !rsg28_ring_is_empty(consumer->rsg28_data));

		if (rv < 0) {
			return rv;
		}
		if (signal_pending(current)) {
			return -ERESTARTSYS;
		}
	}
}

static ssize_t rsg28_i2c_evt_write(struct file *filp, const char __user *buff,
				   size_t count, loff_t *offp)
{
	struct rsg28_evt_consumer *consumer = filp->private_data;

	if (consumer == NULL) {
		return -EIO;
	}
	return -ENOSPC;
}

static unsigned int rsg28_i2c_evt_poll(struct file *filp, poll_table *wait)
{
	struct rsg28_evt_consumer *consumer = filp->private_data;
	unsigned int mask = 0;

	/* play in the internals... */
	mutex_lock(&consumer->rsg28_data->event_queue_mutex);
	poll_wait(filp, &consumer->rsg28_data->event_queue_wait, wait);
	if (consumer->rsg28_data->event_ring_head !=
	    consumer->rsg28_data->event_ring_tail) {
		mask |= POLLIN | POLLRDNORM;
	}
	mutex_unlock(&consumer->rsg28_data->event_queue_mutex);

	return mask;
}

static struct file_operations rsg28_i2c_evt_fops = {
	.owner = THIS_MODULE,
	.open = rsg28_i2c_evt_open,
	.release = rsg28_i2c_evt_release,
	.read = rsg28_i2c_evt_read,
	.write = rsg28_i2c_evt_write,
	.poll = rsg28_i2c_evt_poll,
};

static int rsg28_i2c_setup(struct device *dev)
{
	struct rsg28_i2c_data *data = dev_get_drvdata(dev);
	int rv;

	/* allocate and initialise resources */
	mutex_init(&data->event_queue_mutex);
	sema_init(&data->event_consumer_semaphore, 1);
	init_waitqueue_head(&data->event_queue_wait);
	mutex_init(&data->i2c_mutex);
	mutex_init(&data->dcs_mutex);
	init_completion(&data->dcs_completion);

	/* allocate and reset our internal ring buffer */
	data->event_ring = devm_kzalloc(dev, data->event_ring_size, GFP_KERNEL);
	if (NULL == data->event_ring) {
		return dev_err_probe(dev, -ENOMEM,
				     "Failed to allocate event ring buffer\n");
	}
	data->event_ring_head = 0;
	data->event_ring_tail = 0;

	rv = alloc_chrdev_region(&data->event_dev, 0, 1, "rsg28-i2c");
	if (rv < 0) {
		/* release prior allocations */
		devm_kfree(dev, data->event_ring);
		data->event_ring = NULL;
		return dev_err_probe(dev, rv,
				     "failed to allocate char device\n");
	}

	cdev_init(&data->cdev, &rsg28_i2c_evt_fops);
	data->cdev.owner = THIS_MODULE;

	/* configure the interrupt line */
	gpiod_set_consumer_name(data->interrupt_gpio, "RSG28 INT");
	rv = gpiod_direction_input(data->interrupt_gpio);
	if (rv < 0) {
		/* release prior allocations */
		devm_kfree(dev, data->event_ring);
		data->event_ring = NULL;
		return dev_err_probe(dev, rv, "failed to set INT direction\n");
	}
	/* map to an IRQ */
	data->irq = gpiod_to_irq(data->interrupt_gpio);
	if (data->irq < 0) {
		/* release prior allocations */
		devm_kfree(dev, data->event_ring);
		data->event_ring = NULL;
		return dev_err_probe(dev, data->irq, "failed to get INT IRQ\n");
	}
	/* attach IRQ bottom half */
	rv = devm_request_threaded_irq(dev, data->irq, NULL, rsg28_irq_bh,
				       IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
				       "rsg28-i2c", dev);
	if (rv < 0) {
		/* release prior allocations */
		devm_kfree(dev, data->event_ring);
		data->event_ring = NULL;
		return dev_err_probe(dev, rv,
				     "couldn't attach interrupt handler\n");
	}

	/* finally, add the character device */
	rv = cdev_add(&data->cdev, data->event_dev, 1);
	if (rv < 0) {
		/* release prior allocations */
		devm_free_irq(dev, data->irq, dev);
		devm_kfree(dev, data->event_ring);
		data->event_ring = NULL;
		return dev_err_probe(dev, rv,
				     "failed to add character device\n");
	}

	return 0;
}

static int rsg28_i2c_teardown(struct device *dev)
{
	struct rsg28_i2c_data *data = dev_get_drvdata(dev);

	/* disable the character device first */
	cdev_del(&data->cdev);

	/* detach the interrupt handler */
	devm_free_irq(dev, data->irq, dev);

	/* release the allocated character device nodes */
	unregister_chrdev_region(data->event_dev, 1);

	return 0;
}

static int rsg28_i2c_probe(struct i2c_client *client)
{
	struct rsg28_i2c_data *data;
	u32 ringsize = 8192;
	int rv;
	struct device_node *ofnode = NULL;

	/* not much to probe here. */
	data = devm_kzalloc(&client->dev, sizeof(*data), GFP_KERNEL);
	if (NULL == data) {
		return -ENOMEM;
	}
	dev_set_drvdata(&client->dev, (void *)data);

	/* first, do the logical setup and extract configuration information */
	data->client = client;
	data->irq = IRQ_NOTCONNECTED;
	data->interrupt_gpio =
		devm_gpiod_get_optional(&client->dev, RSG28_GPIO_INT_NAME, GPIOD_IN);
	if ((rv = PTR_ERR_OR_ZERO(data->interrupt_gpio)) != 0) {
		dev_set_drvdata(&client->dev, NULL);
		devm_kfree(&client->dev, data);
		return dev_err_probe(&client->dev, rv,
				     "failed to get INT GPIO\n");
	}

	ofnode = dev_of_node(&client->dev);
	rv = of_property_read_u32(ofnode, "ring-buffer-size", &ringsize);
	if (rv != 0) {
		ringsize = 8192;
	}
	/* make sure the ring buffer is a clean multiple of the event size */
	ringsize = (ringsize / sizeof(struct rsg28_event)) *
		   sizeof(struct rsg28_event);
	data->event_ring_size = ringsize;

	/* now that we've got all the configuration data, start the device */
	return rsg28_i2c_setup(&client->dev);
}

static void rsg28_i2c_shutdown(struct i2c_client *client)
{
	rsg28_i2c_teardown(&client->dev);
}

static const struct of_device_id rsg28_i2c_of_match[] = {
	{ .compatible = "realsimgear,rsg28-i2c" },
	{},
};
MODULE_DEVICE_TABLE(of, rsg28_i2c_of_match);

static struct i2c_driver rsg28_i2c_driver = {
	.driver = {
		.name = "rsg28-i2c",
		.of_match_table = rsg28_i2c_of_match,
		// .pm = &rsg28_i2c_pm_ops,
	},
	.probe = rsg28_i2c_probe,
	.shutdown  = rsg28_i2c_shutdown,
};
module_i2c_driver(rsg28_i2c_driver);

/** given a devicetree device, if it's implementing this function, return a valid pointer */
struct rsg28_i2c_data *get_rsg28_i2c_by_phandle(struct device_node *np, const char *phandle_name)
{
	struct i2c_client *cldev;
	struct device_node *rsg28_np;
	struct rsg28_i2c_data *rsg28;

	rsg28_np = of_parse_phandle(np, phandle_name, 0);
	if (!rsg28_np)
		return ERR_PTR(-EINVAL);

	if (!of_match_node(rsg28_i2c_driver.driver.of_match_table, rsg28_np)) {
		of_node_put(rsg28_np);
		return ERR_PTR(-EINVAL);
	}

	cldev = of_find_i2c_device_by_node(rsg28_np);
	of_node_put(rsg28_np);
	if (!cldev)
		return ERR_PTR(-ENODEV);

	rsg28 = dev_get_drvdata(&cldev->dev);
	if (!rsg28) {
		put_device(&cldev->dev);
		return ERR_PTR(-EPROBE_DEFER);
	}

	return rsg28;
}
EXPORT_SYMBOL(get_rsg28_i2c_by_phandle);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Chris Collins <chris@realsimgear.com>");
MODULE_DESCRIPTION("RSG28 MFD I2C Driver");
