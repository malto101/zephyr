/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Qualcomm inter-processor mailbox. It only rings doorbells and carries no
 * data. Each processor
 * (a "client") gets its own register frame. A channel number packs the
 * client ID in the upper 16 bits and the signal in the lower 16 bits. When
 * sending, it names the client to ring. When receiving, it names the client
 * that rang us.
 */

#define DT_DRV_COMPAT qcom_mbox

#include <zephyr/device.h>
#include <zephyr/drivers/mbox.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/spinlock.h>
#include <zephyr/sys/barrier.h>
#include <zephyr/sys/device_mmio.h>
#include <zephyr/sys/sys_io.h>

#define REG_CONFIG              0x08
#define REG_SEND_ID             0x0c
#define REG_RECV_ID             0x10
#define REG_RECV_SIGNAL_ENABLE  0x14
#define REG_RECV_SIGNAL_DISABLE 0x18
#define REG_RECV_SIGNAL_CLEAR   0x1c

#define CLEAR_ON_RECV_RD BIT(0)
#define NO_PENDING       0xffffffffU

struct mbox_qcom_rx {
	mbox_channel_id_t channel;
	mbox_callback_t cb;
	void *user_data;
};

struct mbox_qcom_config {
	DEVICE_MMIO_ROM;
	void (*irq_config)(void);
	unsigned int irq;
};

struct mbox_qcom_data {
	DEVICE_MMIO_RAM;
	const struct device *dev;
	struct k_timer recheck;
	struct k_spinlock lock;
	struct mbox_qcom_rx rx[CONFIG_MBOX_QCOM_RX_CHANNELS];
};

static struct mbox_qcom_rx *mbox_qcom_rx_find(struct mbox_qcom_data *data,
					      mbox_channel_id_t channel)
{
	for (size_t i = 0; i < ARRAY_SIZE(data->rx); i++) {
		if (data->rx[i].cb != NULL && data->rx[i].channel == channel) {
			return &data->rx[i];
		}
	}

	return NULL;
}

static int mbox_qcom_send(const struct device *dev, mbox_channel_id_t channel,
			  const struct mbox_msg *msg)
{
	if (msg != NULL && msg->size != 0) {
		return -EMSGSIZE;
	}

	/* Make our shared memory writes visible before the other side wakes up */
	barrier_dsync_fence_full();
	sys_write32(channel, DEVICE_MMIO_GET(dev) + REG_SEND_ID);

	return 0;
}

static int mbox_qcom_register_callback(const struct device *dev, mbox_channel_id_t channel,
				       mbox_callback_t cb, void *user_data)
{
	struct mbox_qcom_data *data = dev->data;
	k_spinlock_key_t key = k_spin_lock(&data->lock);
	struct mbox_qcom_rx *rx = mbox_qcom_rx_find(data, channel);
	int ret = 0;

	for (size_t i = 0; rx == NULL && i < ARRAY_SIZE(data->rx); i++) {
		if (data->rx[i].cb == NULL) {
			rx = &data->rx[i];
		}
	}

	if (rx == NULL) {
		ret = -ENOMEM;
	} else {
		rx->channel = channel;
		rx->user_data = user_data;
		rx->cb = cb;
	}

	k_spin_unlock(&data->lock, key);

	return ret;
}

static int mbox_qcom_mtu_get(const struct device *dev)
{
	ARG_UNUSED(dev);

	return 0;
}

static uint32_t mbox_qcom_max_channels_get(const struct device *dev)
{
	ARG_UNUSED(dev);

	return UINT32_MAX;
}

static int mbox_qcom_set_enabled(const struct device *dev, mbox_channel_id_t channel, bool enabled)
{
	sys_write32(channel, DEVICE_MMIO_GET(dev) +
		    (enabled ? REG_RECV_SIGNAL_ENABLE : REG_RECV_SIGNAL_DISABLE));

	return 0;
}

/*
 * Handle every pending signal until the controller reports none. A signal
 * nobody registered for was most likely left enabled by the image that ran
 * before us, so it is turned off.
 */
static void mbox_qcom_drain(const struct device *dev)
{
	struct mbox_qcom_data *data = dev->data;
	mm_reg_t base = DEVICE_MMIO_GET(dev);
	uint32_t id;

	while ((id = sys_read32(base + REG_RECV_ID)) != NO_PENDING) {
		struct mbox_qcom_rx *rx;

		sys_write32(id, base + REG_RECV_SIGNAL_CLEAR);

		rx = mbox_qcom_rx_find(data, id);
		if (rx != NULL) {
			rx->cb(dev, id, rx->user_data, NULL);
		} else {
			sys_write32(id, base + REG_RECV_SIGNAL_DISABLE);
		}
	}
}

static void mbox_qcom_isr(const struct device *dev)
{
	const struct mbox_qcom_config *cfg = dev->config;
	struct mbox_qcom_data *data = dev->data;

	mbox_qcom_drain(dev);

	/*
	 * HVM masks the line on delivery and only sees edges. A signal that
	 * arrives after the drain but before the unmask keeps the line high
	 * without a new edge, and we would never be woken again. Unmask here
	 * and drain once more to pick it up.
	 */
	irq_enable(cfg->irq);
	mbox_qcom_drain(dev);
#if CONFIG_MBOX_QCOM_RECHECK_US > 0
	k_timer_start(&data->recheck, K_USEC(CONFIG_MBOX_QCOM_RECHECK_US), K_NO_WAIT);
#else
	ARG_UNUSED(data);
#endif
}

/*
 * HVM can leave a signal latched but undelivered until some other interrupt
 * arrives. Look again shortly after each interrupt.
 */
static void mbox_qcom_recheck(struct k_timer *t)
{
	struct mbox_qcom_data *data = CONTAINER_OF(t, struct mbox_qcom_data, recheck);

	mbox_qcom_drain(data->dev);
}

static int mbox_qcom_init(const struct device *dev)
{
	const struct mbox_qcom_config *cfg = dev->config;
	struct mbox_qcom_data *data = dev->data;
	mm_reg_t base;

	DEVICE_MMIO_MAP(dev, K_MEM_CACHE_NONE);
	base = DEVICE_MMIO_GET(dev);
	data->dev = dev;
	k_timer_init(&data->recheck, mbox_qcom_recheck, NULL);

	/* We clear each signal ourselves in mbox_qcom_drain() */
	sys_write32(sys_read32(base + REG_CONFIG) & ~CLEAR_ON_RECV_RD, base + REG_CONFIG);

	/*
	 * The mailbox interrupt is level triggered, but HVM passes it to us as an
	 * edge. If the previous image left a signal pending, the line stays
	 * high and we would never see another edge. Draining first avoids that.
	 */
	mbox_qcom_drain(dev);
	cfg->irq_config();

	return 0;
}

static DEVICE_API(mbox, mbox_qcom_api) = {
	.send = mbox_qcom_send,
	.register_callback = mbox_qcom_register_callback,
	.mtu_get = mbox_qcom_mtu_get,
	.max_channels_get = mbox_qcom_max_channels_get,
	.set_enabled = mbox_qcom_set_enabled,
};

#define MBOX_QCOM_INIT(n)                                                                          \
	static void mbox_qcom_irq_config_##n(void)                                                 \
	{                                                                                          \
		IRQ_CONNECT(DT_INST_IRQN(n), 0, mbox_qcom_isr, DEVICE_DT_INST_GET(n), 0);          \
		irq_enable(DT_INST_IRQN(n));                                                       \
	}                                                                                          \
                                                                                                   \
	static const struct mbox_qcom_config mbox_qcom_config_##n = {                              \
		DEVICE_MMIO_ROM_INIT(DT_DRV_INST(n)),                                              \
		.irq_config = mbox_qcom_irq_config_##n,                                            \
		.irq = DT_INST_IRQN(n),                                                            \
	};                                                                                         \
                                                                                                   \
	static struct mbox_qcom_data mbox_qcom_data_##n;                                           \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(n, mbox_qcom_init, NULL, &mbox_qcom_data_##n, &mbox_qcom_config_##n, \
			      PRE_KERNEL_1, CONFIG_MBOX_INIT_PRIORITY, &mbox_qcom_api);

DT_INST_FOREACH_STATUS_OKAY(MBOX_QCOM_INIT)
