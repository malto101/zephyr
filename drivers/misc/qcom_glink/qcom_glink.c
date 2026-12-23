/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * IPC service backend for Qualcomm GLINK over SMEM. GLINK is the message
 * protocol that the host uses for RPMsg with its remote processors. Each
 * side writes commands into its own ring buffer in SMEM and rings a mailbox
 * doorbell. Each endpoint is one channel, opened under the endpoint name.
 *
 * Only a minimal subset is implemented: we send into the receive buffers
 * (intents) the host announces, and announce QCOM_GLINK_RX_INTENTS reusable
 * intents of our own per channel. Messages are handled one at a time, in
 * ring order, so all of them share one buffer; the intents are only credits
 * that let the host queue several messages. Commands we do not need are
 * parsed only to skip them.
 */

#define DT_DRV_COMPAT qcom_glink_smem

#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/mbox.h>
#include <zephyr/drivers/misc/qcom_smem.h>
#include <zephyr/ipc/ipc_service_backend.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/barrier.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(qcom_glink, CONFIG_QCOM_GLINK_LOG_LEVEL);

/* SMEM items: the shared indices, then one ring buffer per side */
#define ITEM_DESC  478U
#define ITEM_FIFO0 479U
#define DESC_SIZE  32U

/* Each side owns a read and a write index, in that order */
#define IDX_READ  0x0U
#define IDX_WRITE 0x4U
#define IDX_SIZE  0x8U

/* Commands are 8-byte aligned and start with this header */
#define CMD_HDR_SIZE  8U
#define CMD_ALIGN     8U

#define CMD_VERSION        0U
#define CMD_VERSION_ACK    1U
#define CMD_OPEN           2U
#define CMD_CLOSE          3U
#define CMD_OPEN_ACK       4U
#define CMD_INTENT         5U
#define CMD_RX_DONE        6U
#define CMD_INTENT_REQ     7U
#define CMD_INTENT_REQ_ACK 8U
#define CMD_TX_DATA        9U
#define CMD_CLOSE_ACK      11U
#define CMD_TX_DATA_CONT   12U
#define CMD_READ_NOTIF     13U
#define CMD_RX_DONE_REUSE  14U

#define GLINK_VERSION        1U
#define GLINK_FEATURE_REUSE  BIT(0)
#define OPEN_NAME_LEN        GENMASK(15, 0)
#define GLINK_NAME_LEN       32U
/* Never fill the ring completely, so full and empty look different */
#define FIFO_RESERVE         16U

struct glink_cmd {
	uint16_t cmd;
	uint16_t param1;
	uint32_t param2;
};

struct glink_data_hdr {
	struct glink_cmd hdr;
	uint32_t chunk;
	uint32_t left;
};

struct glink_intent {
	uint32_t id;
	uint32_t size;
	bool valid;
	bool busy;
};

struct glink_channel {
	const char *name;
	struct ipc_service_cb cb;
	void *priv;
	uint16_t lcid;
	uint16_t rcid;
	bool open_sent;
	bool open_acked;
	bool remote_open;
	bool bound;
	bool rx_drop;
	size_t rx_len;
	uint32_t rx_iid;
	struct glink_intent intents[CONFIG_QCOM_GLINK_REMOTE_INTENTS];
	uint8_t rx_buf[CONFIG_QCOM_GLINK_RX_SIZE];
};

struct glink_config {
	const struct device *smem;
	uint16_t local_host;
	uint16_t remote_host;
	struct mbox_dt_spec tx;
	struct mbox_dt_spec rx;
};

struct glink_data {
	const struct device *dev;
	struct k_work work;
	/* Protects the TX ring and the channel state */
	struct k_spinlock lock;

	mm_reg_t tx_idx;
	mm_reg_t rx_idx;
	mm_reg_t tx_fifo;
	mm_reg_t rx_fifo;
	size_t tx_size;
	size_t rx_size;
	uint16_t rx_item;

	atomic_t rx_ready;
	bool link_up;
	struct glink_channel ch[CONFIG_QCOM_GLINK_CHANNELS];
};

/*
 * The FIFOs are uncached: copy them a word at a time, libc memcpy may go
 * byte by byte. FIFO offsets are word aligned, the local buffer may not be.
 */
static void io_read(void *dst, mm_reg_t src, size_t len)
{
	uint8_t *d = dst;

	for (; len >= 4U; len -= 4U, src += 4U, d += 4U) {
		sys_put_le32(sys_read32(src), d);
	}
	for (; len > 0U; len--) {
		*d++ = sys_read8(src++);
	}
}

static void io_write(mm_reg_t dst, const void *src, size_t len)
{
	const uint8_t *s = src;

	for (; len >= 4U; len -= 4U, dst += 4U, s += 4U) {
		sys_write32(sys_get_le32(s), dst);
	}
	for (; len > 0U; len--) {
		sys_write8(*s++, dst++);
	}
}

static void fifo_read(struct glink_data *data, uint32_t off, void *dst, size_t len)
{
	size_t first;

	off %= data->rx_size;
	first = MIN(len, data->rx_size - off);
	io_read(dst, data->rx_fifo + off, first);
	io_read((uint8_t *)dst + first, data->rx_fifo, len - first);
}

static size_t rx_avail(struct glink_data *data)
{
	const struct glink_config *cfg = data->dev->config;
	uint32_t head, tail;

	if (data->rx_fifo == 0) {
		data->rx_fifo = qcom_smem_get(cfg->smem, cfg->remote_host, data->rx_item,
					      &data->rx_size);
		if (data->rx_fifo == 0 || data->rx_size == 0) {
			data->rx_fifo = 0;
			return 0;
		}
	}

	head = sys_read32(data->rx_idx + IDX_WRITE);
	tail = sys_read32(data->rx_idx + IDX_READ);
	if (head >= data->rx_size || tail >= data->rx_size) {
		return 0;
	}
	/* Read the data only after the index that covers it */
	barrier_dmem_fence_full();

	return head >= tail ? head - tail : data->rx_size - tail + head;
}

static void rx_advance(struct glink_data *data, size_t len)
{
	uint32_t tail = sys_read32(data->rx_idx + IDX_READ) + len;

	sys_write32(tail % data->rx_size, data->rx_idx + IDX_READ);
}

static size_t tx_avail(struct glink_data *data)
{
	uint32_t head = sys_read32(data->tx_idx + IDX_WRITE);
	uint32_t tail = sys_read32(data->tx_idx + IDX_READ);
	size_t avail;

	if (tail >= data->tx_size) {
		return 0;
	}
	avail = tail <= head ? data->tx_size - head + tail : tail - head;

	return avail > FIFO_RESERVE ? avail - FIFO_RESERVE : 0;
}

static void fifo_write(struct glink_data *data, uint32_t *head, const void *src, size_t len)
{
	size_t first = MIN(len, data->tx_size - *head);

	io_write(data->tx_fifo + *head, src, first);
	io_write(data->tx_fifo, (const uint8_t *)src + first, len - first);
	*head = (*head + len) % data->tx_size;
}

/* Queue one command, with optional payload. Returns false if it does not fit. */
static bool tx_cmd(struct glink_data *data, const void *hdr, size_t hlen, const void *payload,
		   size_t plen)
{
	size_t len = ROUND_UP(hlen + plen, CMD_ALIGN);
	uint32_t head = sys_read32(data->tx_idx + IDX_WRITE);

	if (tx_avail(data) < len) {
		return false;
	}

	fifo_write(data, &head, hdr, hlen);
	if (plen != 0U) {
		fifo_write(data, &head, payload, plen);
	}
	head = ROUND_UP(head, CMD_ALIGN) % data->tx_size;

	/* The host must see the command before the index that covers it */
	barrier_dmem_fence_full();
	sys_write32(head, data->tx_idx + IDX_WRITE);

	return true;
}


static void tx_simple(struct glink_data *data, uint16_t cmd, uint16_t param1, uint32_t param2)
{
	struct glink_cmd c = {.cmd = cmd, .param1 = param1, .param2 = param2};

	if (!tx_cmd(data, &c, sizeof(c), NULL, 0)) {
		LOG_ERR("tx full, cmd %u dropped", cmd);
	}
}

static void tx_open(struct glink_data *data, struct glink_channel *ch)
{
	size_t name_len = strlen(ch->name) + 1U;
	struct glink_cmd c = {.cmd = CMD_OPEN, .param1 = ch->lcid, .param2 = name_len};

	ch->open_sent = tx_cmd(data, &c, sizeof(c), ch->name, name_len);
}

/* Announce our receive intents, IDs 1..N */
static void tx_intent(struct glink_data *data, struct glink_channel *ch)
{
	struct glink_cmd c = {.cmd = CMD_INTENT, .param1 = ch->lcid,
			      .param2 = CONFIG_QCOM_GLINK_RX_INTENTS};
	uint32_t pair[CONFIG_QCOM_GLINK_RX_INTENTS][2];

	for (uint32_t i = 0; i < ARRAY_SIZE(pair); i++) {
		pair[i][0] = sizeof(ch->rx_buf);
		pair[i][1] = i + 1U;
	}

	if (!tx_cmd(data, &c, sizeof(c), pair, sizeof(pair))) {
		LOG_ERR("tx full, intent dropped");
	}
}

static struct glink_channel *ch_by_lcid(struct glink_data *data, uint32_t lcid)
{
	if (lcid == 0U || lcid > ARRAY_SIZE(data->ch) || data->ch[lcid - 1U].name == NULL) {
		return NULL;
	}

	return &data->ch[lcid - 1U];
}

static struct glink_channel *ch_by_rcid(struct glink_data *data, uint32_t rcid)
{
	for (size_t i = 0; i < ARRAY_SIZE(data->ch); i++) {
		if (data->ch[i].remote_open && data->ch[i].rcid == rcid) {
			return &data->ch[i];
		}
	}

	return NULL;
}

static void intents_add(struct glink_channel *ch, uint32_t id, uint32_t size)
{
	for (size_t i = 0; i < ARRAY_SIZE(ch->intents); i++) {
		struct glink_intent *in = &ch->intents[i];

		if (!in->valid) {
			*in = (struct glink_intent){.id = id, .size = size, .valid = true};
			return;
		}
	}
}

static void intents_done(struct glink_channel *ch, uint32_t id, bool reuse)
{
	for (size_t i = 0; i < ARRAY_SIZE(ch->intents); i++) {
		struct glink_intent *in = &ch->intents[i];

		if (in->valid && in->id == id) {
			in->busy = false;
			in->valid = reuse;
			return;
		}
	}
}

static struct glink_intent *intents_get(struct glink_channel *ch, size_t len)
{
	for (size_t i = 0; i < ARRAY_SIZE(ch->intents); i++) {
		struct glink_intent *in = &ch->intents[i];

		if (in->valid && !in->busy && in->size >= len) {
			return in;
		}
	}

	return NULL;
}

/* Copy one data chunk into the channel's buffer. Returns true when complete. */
static bool rx_data(struct glink_data *data, const struct glink_data_hdr *d)
{
	struct glink_channel *ch = ch_by_rcid(data, d->hdr.param1);

	if (ch == NULL) {
		return false;
	}

	if (ch->rx_len == 0U) {
		ch->rx_iid = d->hdr.param2;
	} else if (d->hdr.param2 != ch->rx_iid) {
		/* Interleaved messages on one channel: not supported */
		ch->rx_drop = true;
	}

	if (ch->rx_len + d->chunk > sizeof(ch->rx_buf)) {
		ch->rx_drop = true;
	} else {
		fifo_read(data, sys_read32(data->rx_idx + IDX_READ) + sizeof(*d),
			  ch->rx_buf + ch->rx_len, d->chunk);
		ch->rx_len += d->chunk;
	}

	return d->left == 0U;
}

/*
 * Handle the command at the read index. Returns its length, or 0 if it is
 * not complete in the ring yet. *rx is set when a channel received a whole
 * message.
 */
static size_t rx_cmd(struct glink_data *data, size_t avail, bool *kick,
		     struct glink_channel **rx)
{
	struct glink_channel *ch;
	struct glink_cmd c;
	size_t len = CMD_HDR_SIZE;

	fifo_read(data, sys_read32(data->rx_idx + IDX_READ), &c, sizeof(c));

	switch (c.cmd) {
	case CMD_VERSION:
		tx_simple(data, CMD_VERSION_ACK, GLINK_VERSION, c.param2 & GLINK_FEATURE_REUSE);
		data->link_up = true;
		for (size_t i = 0; i < ARRAY_SIZE(data->ch); i++) {
			if (data->ch[i].name != NULL && !data->ch[i].open_sent) {
				tx_open(data, &data->ch[i]);
			}
		}
		*kick = true;
		break;
	case CMD_OPEN: {
		char name[GLINK_NAME_LEN] = {0};
		size_t name_len = FIELD_GET(OPEN_NAME_LEN, c.param2);

		len += ROUND_UP(name_len, CMD_ALIGN);
		if (avail < len) {
			return 0;
		}
		fifo_read(data, sys_read32(data->rx_idx + IDX_READ) + CMD_HDR_SIZE, name,
			  MIN(name_len, GLINK_NAME_LEN - 1U));
		for (size_t i = 0; i < ARRAY_SIZE(data->ch); i++) {
			ch = &data->ch[i];
			if (ch->name != NULL && strcmp(name, ch->name) == 0) {
				ch->rcid = c.param1;
				ch->remote_open = true;
				ch->rx_len = 0;
				ch->rx_drop = false;
				tx_simple(data, CMD_OPEN_ACK, c.param1, 0);
				tx_intent(data, ch);
				*kick = true;
				break;
			}
		}
		break;
	}
	case CMD_OPEN_ACK:
		ch = ch_by_lcid(data, c.param1);
		if (ch != NULL) {
			ch->open_acked = true;
		}
		break;
	case CMD_CLOSE:
		ch = ch_by_rcid(data, c.param1);
		if (ch != NULL) {
			ch->remote_open = false;
			memset(ch->intents, 0, sizeof(ch->intents));
		}
		tx_simple(data, CMD_CLOSE_ACK, c.param1, 0);
		*kick = true;
		break;
	case CMD_INTENT:
		len += c.param2 * 8U;
		if (avail < len) {
			return 0;
		}
		ch = ch_by_rcid(data, c.param1);
		for (uint32_t i = 0; ch != NULL && i < c.param2; i++) {
			uint32_t pair[2];

			fifo_read(data,
				  sys_read32(data->rx_idx + IDX_READ) + CMD_HDR_SIZE + i * 8U,
				  pair, sizeof(pair));
			intents_add(ch, pair[1], pair[0]);
		}
		break;
	case CMD_RX_DONE:
	case CMD_RX_DONE_REUSE:
		ch = ch_by_lcid(data, c.param1);
		if (ch != NULL) {
			intents_done(ch, c.param2, c.cmd == CMD_RX_DONE_REUSE);
		}
		break;
	case CMD_INTENT_REQ:
		/*
		 * The host asks while all our intents are in flight. Any data
		 * sent before this request is handled and released by now, so
		 * grant it and release one intent again to wake the host up.
		 */
		ch = ch_by_rcid(data, c.param1);
		if (ch != NULL) {
			bool fits = c.param2 <= sizeof(ch->rx_buf);

			tx_simple(data, CMD_INTENT_REQ_ACK, ch->lcid, fits);
			if (fits) {
				tx_simple(data, CMD_RX_DONE_REUSE, ch->lcid, 1U);
			}
			*kick = true;
		}
		break;
	case CMD_TX_DATA:
	case CMD_TX_DATA_CONT: {
		struct glink_data_hdr d;

		if (avail < sizeof(d)) {
			return 0;
		}
		fifo_read(data, sys_read32(data->rx_idx + IDX_READ), &d, sizeof(d));
		len = ROUND_UP(sizeof(d) + d.chunk, CMD_ALIGN);
		if (avail < len) {
			return 0;
		}
		if (rx_data(data, &d)) {
			*rx = ch_by_rcid(data, d.hdr.param1);
		}
		break;
	}
	case CMD_READ_NOTIF:
		*kick = true;
		break;
	default:
		/* VERSION_ACK, CLOSE_ACK, INTENT_REQ_ACK, SIGNALS */
		break;
	}

	return len;
}

/* Tell users about channels that came up or went down */
static void notify(struct glink_data *data)
{
	for (size_t i = 0; i < ARRAY_SIZE(data->ch); i++) {
		struct glink_channel *ch = &data->ch[i];
		k_spinlock_key_t key = k_spin_lock(&data->lock);
		bool up = ch->name != NULL && ch->open_acked && ch->remote_open;
		bool changed = up != ch->bound;

		ch->bound = up;
		k_spin_unlock(&data->lock, key);

		if (changed && up && ch->cb.bound != NULL) {
			ch->cb.bound(ch->priv);
		} else if (changed && !up && ch->cb.unbound != NULL) {
			ch->cb.unbound(ch->priv);
		}
	}
}

static void glink_work(struct k_work *work)
{
	struct glink_data *data = CONTAINER_OF(work, struct glink_data, work);
	const struct glink_config *cfg = data->dev->config;
	bool kick = false;

	/* The host indices are stale until the host rings us the first time */
	if (atomic_get(&data->rx_ready) == 0) {
		return;
	}

	for (;;) {
		struct glink_channel *rx = NULL;
		k_spinlock_key_t key = k_spin_lock(&data->lock);
		/* Under the lock: the ISR consumes RX_DONEs from the same ring */
		size_t avail = rx_avail(data);
		size_t len = avail >= CMD_HDR_SIZE ? rx_cmd(data, avail, &kick, &rx) : 0U;

		if (len != 0U) {
			rx_advance(data, len);
		}
		k_spin_unlock(&data->lock, key);
		if (len == 0U) {
			break;
		}

		if (rx != NULL) {
			notify(data);
			if (!rx->rx_drop && rx->cb.received != NULL) {
				rx->cb.received(rx->rx_buf, rx->rx_len, rx->priv);
			}
			key = k_spin_lock(&data->lock);
			rx->rx_len = 0;
			rx->rx_drop = false;
			tx_simple(data, CMD_RX_DONE_REUSE, rx->lcid, rx->rx_iid);
			k_spin_unlock(&data->lock, key);
			kick = true;
		}
	}

	if (kick) {
		(void)mbox_send_dt(&cfg->tx, NULL);
	}

	notify(data);
}

/*
 * Consume buffer releases in the interrupt, so that a busy sender is not
 * preempted by the work queue for each message. Returns false if a command
 * that needs the work queue is pending.
 */
static bool rx_done_isr(struct glink_data *data)
{
	struct glink_channel *ch;
	struct glink_cmd c;

	if (data->rx_fifo == 0) {
		return false;
	}

	while (rx_avail(data) >= CMD_HDR_SIZE) {
		fifo_read(data, sys_read32(data->rx_idx + IDX_READ), &c, sizeof(c));
		if (c.cmd != CMD_RX_DONE && c.cmd != CMD_RX_DONE_REUSE) {
			return false;
		}
		ch = ch_by_lcid(data, c.param1);
		if (ch != NULL) {
			intents_done(ch, c.param2, c.cmd == CMD_RX_DONE_REUSE);
		}
		rx_advance(data, CMD_HDR_SIZE);
	}

	return true;
}

/*
 * Endpoint users may block the system workqueue on a reply, as the
 * Bluetooth host does during bt_enable(). The reply arrives here.
 */
static struct k_work_q glink_workq;
static K_THREAD_STACK_DEFINE(glink_workq_stack, CONFIG_QCOM_GLINK_WORKQ_STACK_SIZE);

static void glink_rx(const struct device *mbox, mbox_channel_id_t channel, void *user_data,
		     struct mbox_msg *msg)
{
	struct glink_data *data = user_data;
	k_spinlock_key_t key;
	bool done;

	atomic_set(&data->rx_ready, 1);

	key = k_spin_lock(&data->lock);
	done = rx_done_isr(data);
	k_spin_unlock(&data->lock, key);

	if (!done) {
		k_work_submit_to_queue(&glink_workq, &data->work);
	}
}

static int glink_open_instance(const struct device *dev)
{
	return 0;
}

static int glink_register_endpoint(const struct device *dev, void **token,
				   const struct ipc_ept_cfg *cfg)
{
	const struct glink_config *config = dev->config;
	struct glink_data *data = dev->data;
	struct glink_channel *ch = NULL;
	bool kick = false;
	k_spinlock_key_t key;

	if (cfg->name == NULL || strlen(cfg->name) >= GLINK_NAME_LEN) {
		return -EINVAL;
	}

	key = k_spin_lock(&data->lock);
	for (size_t i = 0; i < ARRAY_SIZE(data->ch); i++) {
		if (data->ch[i].name == NULL) {
			ch = &data->ch[i];
			break;
		}
	}
	if (ch != NULL) {
		*ch = (struct glink_channel){
			.name = cfg->name,
			.cb = cfg->cb,
			.priv = cfg->priv,
			.lcid = ARRAY_INDEX(data->ch, ch) + 1U,
		};
		if (data->link_up) {
			tx_open(data, ch);
			kick = true;
		}
	}
	k_spin_unlock(&data->lock, key);

	if (ch == NULL) {
		return -ENOMEM;
	}
	if (kick) {
		(void)mbox_send_dt(&config->tx, NULL);
	}
	*token = ch;

	return 0;
}

static int glink_send(const struct device *dev, void *token, const void *msg, size_t len)
{
	const struct glink_config *cfg = dev->config;
	struct glink_data *data = dev->data;
	struct glink_channel *ch = token;
	struct glink_data_hdr d = {.hdr.cmd = CMD_TX_DATA, .chunk = len};
	struct glink_intent *in;
	k_spinlock_key_t key;
	int ret = len;

	if (len == 0U) {
		return -EBADMSG;
	}

	key = k_spin_lock(&data->lock);
	in = ch->bound ? intents_get(ch, len) : NULL;
	if (!ch->bound) {
		ret = -EBUSY;
	} else if (in == NULL || tx_avail(data) < ROUND_UP(sizeof(d) + len, CMD_ALIGN)) {
		ret = -ENOMEM;
	} else {
		d.hdr.param1 = ch->lcid;
		d.hdr.param2 = in->id;
		in->busy = true;
		(void)tx_cmd(data, &d, sizeof(d), msg, len);
	}
	k_spin_unlock(&data->lock, key);

	if (ret > 0) {
		(void)mbox_send_dt(&cfg->tx, NULL);
	}

	return ret;
}

/* Largest buffer the host announced, free or not */
static int glink_get_tx_buffer_size(const struct device *dev, void *token)
{
	struct glink_data *data = dev->data;
	struct glink_channel *ch = token;
	k_spinlock_key_t key = k_spin_lock(&data->lock);
	uint32_t size = 0;

	for (size_t i = 0; i < ARRAY_SIZE(ch->intents); i++) {
		if (ch->intents[i].valid) {
			size = MAX(size, ch->intents[i].size);
		}
	}
	k_spin_unlock(&data->lock, key);

	return size != 0U ? (int)size : -ENOMEM;
}

static int glink_workq_init(void)
{
	const struct k_work_queue_config cfg = {.name = "glink"};

	k_work_queue_start(&glink_workq, glink_workq_stack,
			   K_THREAD_STACK_SIZEOF(glink_workq_stack),
			   CONFIG_QCOM_GLINK_WORKQ_PRIORITY, &cfg);
	return 0;
}

SYS_INIT(glink_workq_init, POST_KERNEL, 0);

static int glink_init(const struct device *dev)
{
	const struct glink_config *cfg = dev->config;
	struct glink_data *data = dev->data;
	/* Index 0 belongs to the side with the lower host ID */
	uint32_t local = cfg->local_host < cfg->remote_host ? 0U : 1U;
	mm_reg_t desc;
	int ret;

	if (!device_is_ready(cfg->smem) || !device_is_ready(cfg->tx.dev) ||
	    !device_is_ready(cfg->rx.dev)) {
		return -ENODEV;
	}

	data->dev = dev;
	k_work_init(&data->work, glink_work);

	desc = qcom_smem_alloc(cfg->smem, cfg->remote_host, ITEM_DESC, DESC_SIZE);
	if (desc == 0 || qcom_smem_alloc(cfg->smem, cfg->remote_host, ITEM_FIFO0 + local,
					 CONFIG_QCOM_GLINK_FIFO_SIZE) == 0) {
		return -ENOMEM;
	}
	data->tx_fifo = qcom_smem_get(cfg->smem, cfg->remote_host, ITEM_FIFO0 + local,
				      &data->tx_size);
	data->rx_item = ITEM_FIFO0 + (local ^ 1U);
	data->tx_idx = desc + local * IDX_SIZE;
	data->rx_idx = desc + (local ^ 1U) * IDX_SIZE;

	/*
	 * Start our own indices from 0. The host resets its indices when it
	 * connects, which is only after we report ready.
	 */
	sys_write32(0, data->tx_idx + IDX_WRITE);
	sys_write32(0, data->rx_idx + IDX_READ);

	ret = mbox_register_callback_dt(&cfg->rx, glink_rx, data);
	if (ret == 0) {
		ret = mbox_set_enabled_dt(&cfg->rx, true);
	}

	return ret;
}

static const struct ipc_service_backend glink_backend = {
	.open_instance = glink_open_instance,
	.register_endpoint = glink_register_endpoint,
	.send = glink_send,
	.get_tx_buffer_size = glink_get_tx_buffer_size,
};

#define GLINK_INIT(n)                                                                              \
	static const struct glink_config glink_config_##n = {                                      \
		.smem = DEVICE_DT_GET(DT_COMPAT_GET_ANY_STATUS_OKAY(qcom_smem)),                   \
		.local_host = DT_INST_PROP(n, qcom_local_host),                                    \
		.remote_host = DT_INST_PROP(n, qcom_remote_host),                                  \
		.tx = MBOX_DT_SPEC_INST_GET(n, tx),                                                \
		.rx = MBOX_DT_SPEC_INST_GET(n, rx),                                                \
	};                                                                                         \
	static struct glink_data glink_data_##n;                                                   \
	DEVICE_DT_INST_DEFINE(n, glink_init, NULL, &glink_data_##n, &glink_config_##n,             \
			      POST_KERNEL, CONFIG_QCOM_GLINK_INIT_PRIORITY, &glink_backend);

DT_INST_FOREACH_STATUS_OKAY(GLINK_INIT)
