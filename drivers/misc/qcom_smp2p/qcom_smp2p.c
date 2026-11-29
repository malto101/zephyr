/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Qualcomm shared memory point-to-point (SMP2P). Two processors share a few
 * named 32-bit state words through SMEM. Each side writes only its own SMEM
 * item and rings a mailbox doorbell when a word changes.
 *
 * Every child node in the devicetree is one entry. Outbound entries are
 * ours and live in our item. Inbound entries are marked qcom,inbound and
 * live in the item of the other processor.
 */

#define DT_DRV_COMPAT qcom_smp2p

#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/mbox.h>
#include <zephyr/logging/log.h>
#include <zephyr/spinlock.h>
#include <zephyr/sys/barrier.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

#include <zephyr/drivers/misc/qcom_smem.h>
#include <zephyr/drivers/misc/qcom_smp2p.h>

LOG_MODULE_REGISTER(qcom_smp2p, CONFIG_QCOM_SMP2P_LOG_LEVEL);

/* Each SMP2P item starts with this header */
#define SMP2P_MAGIC   0x504d5324U /* "$SMP" */
#define SMP2P_VERSION 1U
#define HDR_MAGIC     0x00U
#define HDR_FEATURES  0x04U
#define HDR_HOSTS     0x08U
#define HDR_ENTRIES   0x0cU
#define HDR_FLAGS     0x10U
#define HDR_SIZE      0x14U

#define FEATURES_VERSION GENMASK(7, 0)
#define HOSTS_LOCAL      GENMASK(15, 0)
#define HOSTS_REMOTE     GENMASK(31, 16)
#define ENTRIES_TOTAL    GENMASK(15, 0)
#define ENTRIES_VALID    GENMASK(31, 16)

/* The header is followed by entries, each a fixed size name and a value */
#define MAX_ENTRIES 16U
#define NAME_LEN    16U
#define WORD_SIZE   sizeof(uint32_t)
#define ENTRY_SIZE  (NAME_LEN + WORD_SIZE)
#define ITEM_SIZE   (HDR_SIZE + MAX_ENTRIES * ENTRY_SIZE)

/*
 * Entry names, indexed by the qcom,entry enum. The other side finds entries
 * by name, so these bytes are fixed by the protocol (coding guideline A.2
 * exception for external specifications).
 */
static const char *const smp2p_wire_names[] = {
	"slave-kernel",  /* remote-state */
	"master-kernel", /* host-request */
};

struct smp2p_entry_config {
	const char *name;
	bool inbound;
};

struct smp2p_entry_data {
	mm_reg_t value;
	uint32_t last;
	qcom_smp2p_callback_t cb;
	void *user_data;
};

struct smp2p_config {
	const struct device *smem;
	uint16_t local_host;
	uint16_t remote_host;
	uint16_t out_item;
	uint16_t in_item;
	struct mbox_dt_spec tx;
	struct mbox_dt_spec rx;
	const struct smp2p_entry_config *entries;
	uint8_t num_entries;
};

struct smp2p_data {
	struct k_spinlock lock;
	mm_reg_t out;
	mm_reg_t in;
	struct smp2p_entry_data *entries;
};

static void smp2p_write_name(mm_reg_t dst, const char *name)
{
	uint32_t w[NAME_LEN / WORD_SIZE] = {0};

	memcpy(w, name, MIN(strlen(name), NAME_LEN - 1U));
	for (size_t i = 0; i < ARRAY_SIZE(w); i++) {
		sys_write32(w[i], dst + i * WORD_SIZE);
	}
}

static bool smp2p_name_eq(mm_reg_t src, const char *name)
{
	char buf[NAME_LEN];

	for (size_t i = 0; i < NAME_LEN; i += WORD_SIZE) {
		uint32_t w = sys_read32(src + i);

		memcpy(&buf[i], &w, WORD_SIZE);
	}
	buf[NAME_LEN - 1U] = '\0';

	return strcmp(buf, name) == 0;
}

static uint32_t smp2p_valid_entries(mm_reg_t item)
{
	if (sys_read32(item + HDR_MAGIC) != SMP2P_MAGIC) {
		return 0;
	}

	return MIN(FIELD_GET(ENTRIES_VALID, sys_read32(item + HDR_ENTRIES)), MAX_ENTRIES);
}

/* Return the address of the value of entry @p name in @p item, or 0 */
static mm_reg_t smp2p_find(mm_reg_t item, const char *name)
{
	uint32_t n = smp2p_valid_entries(item);

	for (uint32_t i = 0; i < n; i++) {
		mm_reg_t e = item + HDR_SIZE + i * ENTRY_SIZE;

		if (smp2p_name_eq(e, name)) {
			return e + NAME_LEN;
		}
	}

	return 0;
}

/*
 * Add the outbound entry @p name. If an earlier boot left an item behind,
 * its header and entries are kept as they are. The other side may have
 * cached the address of each entry, and it only looks for new entries past
 * the count it has already seen.
 */
static mm_reg_t smp2p_add(const struct smp2p_config *cfg, mm_reg_t out, const char *name)
{
	uint32_t n = smp2p_valid_entries(out);
	mm_reg_t e;

	if (n == MAX_ENTRIES) {
		return 0;
	}
	if (sys_read32(out + HDR_MAGIC) != SMP2P_MAGIC) {
		sys_write32(FIELD_PREP(HOSTS_LOCAL, cfg->local_host) |
				    FIELD_PREP(HOSTS_REMOTE, cfg->remote_host),
			    out + HDR_HOSTS);
		sys_write32(FIELD_PREP(ENTRIES_TOTAL, MAX_ENTRIES), out + HDR_ENTRIES);
		sys_write32(0, out + HDR_FLAGS);
		sys_write32(FIELD_PREP(FEATURES_VERSION, SMP2P_VERSION), out + HDR_FEATURES);
	}

	e = out + HDR_SIZE + n * ENTRY_SIZE;
	sys_write32(0, e + NAME_LEN);
	smp2p_write_name(e, name);
	/* The entry has to be complete before we count it as valid */
	barrier_dmem_fence_full();
	sys_write32(FIELD_PREP(ENTRIES_TOTAL, MAX_ENTRIES) | FIELD_PREP(ENTRIES_VALID, n + 1U),
		    out + HDR_ENTRIES);
	sys_write32(SMP2P_MAGIC, out + HDR_MAGIC);

	return e + NAME_LEN;
}

/*
 * Look up the inbound entries that the other side may have added since we
 * last checked. The caller holds the lock.
 */
static void smp2p_resolve_inbound(const struct device *dev)
{
	const struct smp2p_config *cfg = dev->config;
	struct smp2p_data *data = dev->data;

	if (data->in == 0) {
		data->in = qcom_smem_get(cfg->smem, cfg->remote_host, cfg->in_item, NULL);
		if (data->in == 0) {
			return;
		}
	}

	for (uint8_t i = 0; i < cfg->num_entries; i++) {
		if (cfg->entries[i].inbound && data->entries[i].value == 0) {
			data->entries[i].value = smp2p_find(data->in, cfg->entries[i].name);
		}
	}
}

static void smp2p_rx(const struct device *mbox, mbox_channel_id_t channel, void *user_data,
		     struct mbox_msg *msg)
{
	const struct device *dev = user_data;
	const struct smp2p_config *cfg = dev->config;
	struct smp2p_data *data = dev->data;
	k_spinlock_key_t key = k_spin_lock(&data->lock);

	smp2p_resolve_inbound(dev);

	for (uint8_t i = 0; i < cfg->num_entries; i++) {
		struct smp2p_entry_data *e = &data->entries[i];
		uint32_t value, changed;

		if (!cfg->entries[i].inbound || e->value == 0) {
			continue;
		}
		value = sys_read32(e->value);
		changed = value ^ e->last;
		e->last = value;
		if (changed != 0U && e->cb != NULL) {
			struct qcom_smp2p_entry entry = {.dev = dev, .idx = i};

			k_spin_unlock(&data->lock, key);
			e->cb(&entry, value, changed, e->user_data);
			key = k_spin_lock(&data->lock);
		}
	}

	k_spin_unlock(&data->lock, key);
}

int qcom_smp2p_update(const struct qcom_smp2p_entry *entry, uint32_t mask, uint32_t value)
{
	const struct smp2p_config *cfg = entry->dev->config;
	struct smp2p_data *data = entry->dev->data;
	mm_reg_t reg = data->entries[entry->idx].value;
	k_spinlock_key_t key;

	if (cfg->entries[entry->idx].inbound) {
		return -EINVAL;
	}
	if (reg == 0) {
		return -ENODEV;
	}

	key = k_spin_lock(&data->lock);
	sys_write32((sys_read32(reg) & ~mask) | (value & mask), reg);
	k_spin_unlock(&data->lock, key);

	return mbox_send_dt(&cfg->tx, NULL);
}

int qcom_smp2p_get(const struct qcom_smp2p_entry *entry, uint32_t *value)
{
	struct smp2p_data *data = entry->dev->data;
	k_spinlock_key_t key = k_spin_lock(&data->lock);
	mm_reg_t reg;

	smp2p_resolve_inbound(entry->dev);
	reg = data->entries[entry->idx].value;
	if (reg != 0) {
		*value = sys_read32(reg);
	}
	k_spin_unlock(&data->lock, key);

	return reg != 0 ? 0 : -ENOENT;
}

int qcom_smp2p_set_callback(const struct qcom_smp2p_entry *entry, qcom_smp2p_callback_t cb,
			    void *user_data)
{
	const struct smp2p_config *cfg = entry->dev->config;
	struct smp2p_data *data = entry->dev->data;
	struct smp2p_entry_data *e = &data->entries[entry->idx];
	k_spinlock_key_t key;

	if (!cfg->entries[entry->idx].inbound) {
		return -EINVAL;
	}

	key = k_spin_lock(&data->lock);
	e->cb = cb;
	e->user_data = user_data;
	k_spin_unlock(&data->lock, key);

	return 0;
}

static int smp2p_init(const struct device *dev)
{
	const struct smp2p_config *cfg = dev->config;
	struct smp2p_data *data = dev->data;
	int ret;

	if (!device_is_ready(cfg->smem) || !device_is_ready(cfg->tx.dev) ||
	    !device_is_ready(cfg->rx.dev)) {
		return -ENODEV;
	}

	data->out = qcom_smem_alloc(cfg->smem, cfg->remote_host, cfg->out_item, ITEM_SIZE);
	if (data->out == 0) {
		return -ENOMEM;
	}

	for (uint8_t i = 0; i < cfg->num_entries; i++) {
		const char *name = cfg->entries[i].name;
		mm_reg_t e;

		if (cfg->entries[i].inbound) {
			continue;
		}
		e = smp2p_find(data->out, name);
		if (e == 0) {
			e = smp2p_add(cfg, data->out, name);
		}
		if (e == 0) {
			LOG_ERR("item %u full", cfg->out_item);
			return -ENOMEM;
		}
		data->entries[i].value = e;
	}

	ret = mbox_register_callback_dt(&cfg->rx, smp2p_rx, (void *)dev);
	if (ret == 0) {
		ret = mbox_set_enabled_dt(&cfg->rx, true);
	}

	return ret;
}

#define SMP2P_ENTRY_CONFIG(node_id)                                                                \
	{                                                                                          \
		.name = smp2p_wire_names[DT_ENUM_IDX(node_id, qcom_entry)],                        \
		.inbound = DT_PROP(node_id, qcom_inbound),                                         \
	},

#define SMP2P_INIT(n)                                                                              \
	static const struct smp2p_entry_config smp2p_entries_##n[] = {                             \
		DT_INST_FOREACH_CHILD(n, SMP2P_ENTRY_CONFIG)};                                     \
	static struct smp2p_entry_data smp2p_entry_data_##n[ARRAY_SIZE(smp2p_entries_##n)];        \
	static const struct smp2p_config smp2p_config_##n = {                                      \
		.smem = DEVICE_DT_GET(DT_COMPAT_GET_ANY_STATUS_OKAY(qcom_smem)),                   \
		.local_host = DT_INST_PROP(n, qcom_local_host),                                    \
		.remote_host = DT_INST_PROP(n, qcom_remote_host),                                  \
		.out_item = DT_INST_PROP(n, qcom_tx_item),                                         \
		.in_item = DT_INST_PROP(n, qcom_rx_item),                                          \
		.tx = MBOX_DT_SPEC_INST_GET(n, tx),                                                \
		.rx = MBOX_DT_SPEC_INST_GET(n, rx),                                                \
		.entries = smp2p_entries_##n,                                                      \
		.num_entries = ARRAY_SIZE(smp2p_entries_##n),                                      \
	};                                                                                         \
	static struct smp2p_data smp2p_data_##n = {                                                \
		.entries = smp2p_entry_data_##n,                                                   \
	};                                                                                         \
	DEVICE_DT_INST_DEFINE(n, smp2p_init, NULL, &smp2p_data_##n, &smp2p_config_##n,             \
			      POST_KERNEL, CONFIG_QCOM_SMP2P_INIT_PRIORITY, NULL);

DT_INST_FOREACH_STATUS_OKAY(SMP2P_INIT)
