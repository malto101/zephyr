/*
 * Copyright (c) 2025 Ayush Singh, BeagleBoard.org
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/ring_buffer.h>
#ifdef CONFIG_RPMSG_SERVICE
#include <zephyr/ipc/rpmsg_service.h>
#endif
#ifdef CONFIG_IPC_SERVICE
#include <zephyr/ipc/ipc_service.h>
#endif

#define DT_DRV_COMPAT rpmsg_uart

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(uart_rpmsg, CONFIG_UART_LOG_LEVEL);

#define RX_BUF_SIZE CONFIG_UART_RPMSG_RX_BUF_SIZE
#define UART_RPMSG_TX_WAIT_MS 100

struct uart_rpmsg_data {
	int rpmsg_endpoint;
	uint8_t rx_rb_buf[RX_BUF_SIZE];
	struct ring_buf rx_rb;
	struct k_spinlock rx_lock;
#ifdef CONFIG_IPC_SERVICE
	struct ipc_ept ept;
	struct k_work_delayable tx_work;
	struct k_spinlock tx_lock;
	struct ring_buf tx_rb;
	uint8_t tx_rb_buf[CONFIG_UART_RPMSG_TX_BUF_SIZE];
	atomic_t bound;
	atomic_t stalled;
	atomic_t sending;
#endif
};

struct uart_rpmsg_config {
	const char *ept_name;
#ifdef CONFIG_RPMSG_SERVICE
	rpmsg_ept_cb cb;
#endif
#ifdef CONFIG_IPC_SERVICE
	const struct device *ipc;
	struct ipc_ept_cfg ept_cfg;
#endif
};

static bool uart_rpmsg_use_ipc(const struct device *dev)
{
#ifdef CONFIG_IPC_SERVICE
	const struct uart_rpmsg_config *conf = dev->config;

	return conf->ipc != NULL;
#else
	return false;
#endif
}

static void uart_rpmsg_rx(struct uart_rpmsg_data *data, const void *buf, size_t len)
{
	k_spinlock_key_t key = k_spin_lock(&data->rx_lock);
	uint32_t written = ring_buf_put(&data->rx_rb, buf, len);

	k_spin_unlock(&data->rx_lock, key);
	if (written < len) {
		LOG_WRN("Ring buffer full, drop %zd bytes", len - written);
	}
}

static int uart_rpmsg_poll_in(const struct device *dev, unsigned char *p_char)
{
	struct uart_rpmsg_data *data = dev->data;
	k_spinlock_key_t key;
	uint32_t read;

	key = k_spin_lock(&data->rx_lock);
	read = ring_buf_get(&data->rx_rb, p_char, 1);
	k_spin_unlock(&data->rx_lock, key);

	return (read > 0) ? 0 : 1;
}

#ifdef CONFIG_IPC_SERVICE
static K_THREAD_STACK_DEFINE(uart_rpmsg_tx_stack, CONFIG_UART_RPMSG_TX_STACK_SIZE);
static struct k_work_q uart_rpmsg_tx_q;

/*
 * Send the buffered output, as large as the remote accepts. Returns false if
 * output is left, or another context is sending.
 */
static bool uart_rpmsg_flush(struct uart_rpmsg_data *data)
{
	bool done = true;
	uint8_t *buf;
	uint32_t len;

	if (!atomic_cas(&data->sending, 0, 1)) {
		return false;
	}

	while (atomic_get(&data->bound) != 0 &&
	       (len = ring_buf_get_ptr(&data->tx_rb, &buf, 0)) != 0U) {
		int max = ipc_service_get_tx_buffer_size(&data->ept);

		if (max > 0) {
			len = MIN(len, (uint32_t)max);
		}
		if (ipc_service_send(&data->ept, buf, len) < 0) {
			/* No free remote buffer yet */
			done = false;
			break;
		}
		ring_buf_consume(&data->tx_rb, len);
	}

	if (ring_buf_is_empty(&data->tx_rb)) {
		atomic_set(&data->stalled, 0);
	}
	atomic_clear(&data->sending);

	return done;
}

static void uart_rpmsg_tx_work(struct k_work *work)
{
	struct k_work_delayable *dwork = k_work_delayable_from_work(work);
	struct uart_rpmsg_data *data = CONTAINER_OF(dwork, struct uart_rpmsg_data, tx_work);

	if (!uart_rpmsg_flush(data)) {
		k_work_schedule_for_queue(&uart_rpmsg_tx_q, dwork, K_MSEC(1));
	}
}

/* Waiting for buffer space is only safe in a thread that is not the sender */
static bool uart_rpmsg_can_wait(struct uart_rpmsg_data *data)
{
	return atomic_get(&data->bound) != 0 && atomic_get(&data->stalled) == 0 &&
	       !k_is_in_isr() && !k_is_pre_kernel() &&
	       k_current_get() != k_work_queue_thread_get(&uart_rpmsg_tx_q);
}

static void uart_rpmsg_ipc_poll_out(struct uart_rpmsg_data *data, unsigned char c)
{
	k_spinlock_key_t key;
	uint32_t used;

	for (int i = 0;; i++) {
		uint32_t put;

		key = k_spin_lock(&data->tx_lock);
		put = ring_buf_put(&data->tx_rb, &c, 1);
		used = ring_buf_size_get(&data->tx_rb);
		k_spin_unlock(&data->tx_lock, key);

		if (put != 0U || !uart_rpmsg_can_wait(data)) {
			break;
		}
		if (i == UART_RPMSG_TX_WAIT_MS) {
			/* The remote stopped reading, drop output until it drains */
			atomic_set(&data->stalled, 1);
			break;
		}
		if (!uart_rpmsg_flush(data)) {
			k_sleep(K_MSEC(1));
		}
	}

	if (atomic_get(&data->bound) == 0) {
		/* Sent once bound */
		return;
	}

	/*
	 * Send complete lines from the caller, so that no thread switch is
	 * needed. Partial lines wait for the tx thread.
	 */
	if ((c == '\n' || used >= sizeof(data->tx_rb_buf) / 2U) && uart_rpmsg_flush(data)) {
		return;
	}
	k_work_schedule_for_queue(&uart_rpmsg_tx_q, &data->tx_work, K_MSEC(1));
}

static void uart_rpmsg_bound(void *priv)
{
	struct uart_rpmsg_data *data = priv;

	atomic_set(&data->bound, 1);
	k_work_reschedule_for_queue(&uart_rpmsg_tx_q, &data->tx_work, K_NO_WAIT);
}

static void uart_rpmsg_unbound(void *priv)
{
	struct uart_rpmsg_data *data = priv;

	atomic_set(&data->bound, 0);
}

static void uart_rpmsg_received(const void *buf, size_t len, void *priv)
{
	uart_rpmsg_rx(priv, buf, len);
}

static int uart_rpmsg_ipc_init(const struct device *dev)
{
	const struct uart_rpmsg_config *conf = dev->config;
	struct uart_rpmsg_data *data = dev->data;
	int ret;

	static bool tx_q_started;

	if (!tx_q_started) {
		k_work_queue_start(&uart_rpmsg_tx_q, uart_rpmsg_tx_stack,
				   K_THREAD_STACK_SIZEOF(uart_rpmsg_tx_stack),
				   K_LOWEST_APPLICATION_THREAD_PRIO, NULL);
		k_thread_name_set(k_work_queue_thread_get(&uart_rpmsg_tx_q), "uart_rpmsg_tx");
		tx_q_started = true;
	}
	k_work_init_delayable(&data->tx_work, uart_rpmsg_tx_work);
	ring_buf_init(&data->tx_rb, sizeof(data->tx_rb_buf), data->tx_rb_buf);

	ret = ipc_service_open_instance(conf->ipc);
	if (ret < 0 && ret != -EALREADY) {
		return ret;
	}

	return ipc_service_register_endpoint(conf->ipc, &data->ept, &conf->ept_cfg);
}
#endif /* CONFIG_IPC_SERVICE */

static void uart_rpmsg_poll_out(const struct device *dev, unsigned char c)
{
	struct uart_rpmsg_data *data = dev->data;

#ifdef CONFIG_IPC_SERVICE
	if (uart_rpmsg_use_ipc(dev)) {
		uart_rpmsg_ipc_poll_out(data, c);
		return;
	}
#endif
#ifdef CONFIG_RPMSG_SERVICE
	rpmsg_service_send(data->rpmsg_endpoint, &c, sizeof(c));
#endif
}

static DEVICE_API(uart, uart_rpmsg_driver_api) = {
	.poll_in = uart_rpmsg_poll_in,
	.poll_out = uart_rpmsg_poll_out,
};

static int uart_rpmsg_init(const struct device *dev)
{
	const struct uart_rpmsg_config *conf = dev->config;
	struct uart_rpmsg_data *data = dev->data;
	int ret = -ENOTSUP;

	ring_buf_init(&data->rx_rb, sizeof(data->rx_rb_buf), data->rx_rb_buf);

#ifdef CONFIG_IPC_SERVICE
	if (uart_rpmsg_use_ipc(dev)) {
		return uart_rpmsg_ipc_init(dev);
	}
#endif
#ifdef CONFIG_RPMSG_SERVICE
	ret = rpmsg_service_register_endpoint(conf->ept_name, conf->cb);
	if (ret < 0) {
		return ret;
	}

	data->rpmsg_endpoint = ret;
	ret = 0;
#endif

	ARG_UNUSED(conf);
	return ret;
}

#ifdef CONFIG_RPMSG_SERVICE
#define UART_RPMSG_SERVICE_CB(n)                                                                   \
	static int rpmsg_recv_tty_callback_##n(struct rpmsg_endpoint *ept, void *data, size_t len, \
					       uint32_t src, void *priv)                           \
	{                                                                                          \
		ARG_UNUSED(priv);                                                                  \
		ARG_UNUSED(ept);                                                                   \
		ARG_UNUSED(src);                                                                   \
                                                                                                   \
		uart_rpmsg_rx(&uart_rpmsg_data_##n, data, len);                                    \
                                                                                                   \
		return RPMSG_SUCCESS;                                                              \
	}
#define UART_RPMSG_SERVICE_CFG(n) .cb = rpmsg_recv_tty_callback_##n,
#else
#define UART_RPMSG_SERVICE_CB(n)
#define UART_RPMSG_SERVICE_CFG(n)
#endif

#ifdef CONFIG_IPC_SERVICE
#define UART_RPMSG_IPC_CFG(n)                                                                      \
	.ipc = DEVICE_DT_GET_OR_NULL(DT_INST_PHANDLE(n, ipc)),                                     \
	.ept_cfg = {                                                                               \
		.name = DT_INST_PROP(n, ept_name),                                                 \
		.cb = {                                                                            \
			.bound = uart_rpmsg_bound,                                                 \
			.unbound = uart_rpmsg_unbound,                                             \
			.received = uart_rpmsg_received,                                           \
		},                                                                                 \
		.priv = &uart_rpmsg_data_##n,                                                      \
	},
#else
#define UART_RPMSG_IPC_CFG(n)
#endif

#define UART_RPMSG_INIT(n)                                                                         \
	BUILD_ASSERT(IS_ENABLED(CONFIG_IPC_SERVICE) || !DT_INST_NODE_HAS_PROP(n, ipc),             \
		     "rpmsg-uart with an ipc instance needs CONFIG_IPC_SERVICE");                  \
	BUILD_ASSERT(IS_ENABLED(CONFIG_RPMSG_SERVICE) || DT_INST_NODE_HAS_PROP(n, ipc),            \
		     "rpmsg-uart without an ipc instance needs CONFIG_RPMSG_SERVICE");             \
                                                                                                   \
	static struct uart_rpmsg_data uart_rpmsg_data_##n;                                         \
                                                                                                   \
	UART_RPMSG_SERVICE_CB(n)                                                                   \
                                                                                                   \
	static const struct uart_rpmsg_config uart_rpmsg_config_##n = {                            \
		.ept_name = DT_INST_PROP(n, ept_name),                                             \
		UART_RPMSG_SERVICE_CFG(n)                                                          \
		UART_RPMSG_IPC_CFG(n)                                                              \
	};                                                                                         \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(n, uart_rpmsg_init, NULL, &uart_rpmsg_data_##n,                      \
			      &uart_rpmsg_config_##n, POST_KERNEL,                                 \
			      CONFIG_UART_RPMSG_INIT_PRIORITY, &uart_rpmsg_driver_api)

DT_INST_FOREACH_STATUS_OKAY(UART_RPMSG_INIT)
