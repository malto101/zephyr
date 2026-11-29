/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Qualcomm shared memory (SMEM). SMEM is a DDR region that the boot loader
 * splits into partitions, one per pair of processors. Each partition holds
 * numbered items. A global partition is shared by all hosts. This driver
 * handles these partitions, not the legacy item table. It can look up an
 * item and allocate a new one from the uncached area.
 */

#define DT_DRV_COMPAT qcom_smem

#include <zephyr/device.h>
#include <zephyr/drivers/hwspinlock.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/barrier.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

#include <zephyr/drivers/misc/qcom_smem.h>

LOG_MODULE_REGISTER(qcom_smem, CONFIG_QCOM_SMEM_LOG_LEVEL);

/* The table of contents sits in the last 4K of the region */
#define TOC_SIZE        0x1000U
#define TOC_MAGIC       0x434f5424U /* "$TOC" */
#define TOC_NUM_ENTRIES 0x08U
#define TOC_ENTRIES     0x20U
#define TOC_ENTRY_SIZE  0x30U
#define TOC_E_OFFSET    0x00U
#define TOC_E_SIZE      0x04U
#define TOC_E_HOSTS     0x0cU

/* A partition belongs to two hosts, packed into one word */
#define HOSTS_FIRST  GENMASK(15, 0)
#define HOSTS_SECOND GENMASK(31, 16)

/* Partition header */
#define PRT_MAGIC    0x54525024U /* "$PRT" */
#define PRT_HOSTS    0x04U
#define PRT_FREE_UNC 0x0cU
#define PRT_FREE_C   0x10U
#define PRT_HDR_SIZE 0x20U

/* Every uncached item starts with this header */
#define ITEM_TAG         0x00U
#define ITEM_SIZE        0x04U
#define ITEM_PADDING     0x08U
#define ITEM_RESERVED    0x0cU
#define ITEM_HDR_SIZE    0x10U
#define ITEM_TAG_CANARY  GENMASK(15, 0)
#define ITEM_TAG_ID      GENMASK(31, 16)
#define ITEM_PAD_DATA    GENMASK(15, 0)
#define ITEM_PAD_HDR     GENMASK(31, 16)
#define ITEM_CANARY      0xa5a5U
#define ITEM_ALIGN       8U

struct smem_config {
	DEVICE_MMIO_ROM;
	size_t size;
	uint16_t local_host;
	struct hwspinlock_dt_spec lock;
};

struct smem_data {
	DEVICE_MMIO_RAM;
};

static bool smem_hosts_match(const struct smem_config *cfg, uint32_t hosts, uint16_t host)
{
	uint16_t h0 = FIELD_GET(HOSTS_FIRST, hosts);
	uint16_t h1 = FIELD_GET(HOSTS_SECOND, hosts);

	if (host == QCOM_SMEM_HOST_GLOBAL) {
		return h0 == QCOM_SMEM_HOST_GLOBAL && h1 == QCOM_SMEM_HOST_GLOBAL;
	}

	return (h0 == cfg->local_host && h1 == host) || (h0 == host && h1 == cfg->local_host);
}

static mm_reg_t smem_partition(const struct device *dev, uint16_t host)
{
	const struct smem_config *cfg = dev->config;
	mm_reg_t base = DEVICE_MMIO_GET(dev);
	mm_reg_t toc = base + cfg->size - TOC_SIZE;
	uint32_t count;

	if (sys_read32(toc) != TOC_MAGIC) {
		return 0;
	}

	count = MIN(sys_read32(toc + TOC_NUM_ENTRIES), (TOC_SIZE - TOC_ENTRIES) / TOC_ENTRY_SIZE);

	for (uint32_t i = 0; i < count; i++) {
		mm_reg_t e = toc + TOC_ENTRIES + i * TOC_ENTRY_SIZE;
		uint32_t off = sys_read32(e + TOC_E_OFFSET);
		uint32_t size = sys_read32(e + TOC_E_SIZE);
		mm_reg_t prt = base + off;

		if (!smem_hosts_match(cfg, sys_read32(e + TOC_E_HOSTS), host) || size == 0U ||
		    off > cfg->size || size > cfg->size - off) {
			continue;
		}
		if (sys_read32(prt) == PRT_MAGIC &&
		    smem_hosts_match(cfg, sys_read32(prt + PRT_HOSTS), host)) {
			return prt;
		}
	}

	LOG_ERR("no partition for hosts %u/%u", cfg->local_host, host);

	return 0;
}

/*
 * Walk the uncached items looking for @p item. If it is not there, return 0
 * and set @p end to where the free space starts, or to 0 if the list looks
 * broken.
 */
static mm_reg_t smem_find(mm_reg_t prt, uint16_t item, uint32_t *end, size_t *size)
{
	uint32_t free_unc = sys_read32(prt + PRT_FREE_UNC);
	uint32_t off = PRT_HDR_SIZE;

	while (off < free_unc) {
		mm_reg_t e = prt + off;
		uint32_t tag = sys_read32(e + ITEM_TAG);
		uint32_t pad_hdr = FIELD_GET(ITEM_PAD_HDR, sys_read32(e + ITEM_PADDING));

		if (FIELD_GET(ITEM_TAG_CANARY, tag) != ITEM_CANARY) {
			LOG_ERR("bad canary at %#x", off);
			*end = 0;
			return 0;
		}
		if (FIELD_GET(ITEM_TAG_ID, tag) == item) {
			if (size != NULL) {
				*size = sys_read32(e + ITEM_SIZE) -
					FIELD_GET(ITEM_PAD_DATA, sys_read32(e + ITEM_PADDING));
			}
			return e + ITEM_HDR_SIZE + pad_hdr;
		}
		off += ITEM_HDR_SIZE + pad_hdr + sys_read32(e + ITEM_SIZE);
	}
	*end = off == free_unc ? off : 0;

	return 0;
}

mm_reg_t qcom_smem_get(const struct device *dev, uint16_t host, uint16_t item, size_t *size)
{
	mm_reg_t prt = smem_partition(dev, host);
	uint32_t end;

	return prt != 0 ? smem_find(prt, item, &end, size) : 0;
}

mm_reg_t qcom_smem_alloc(const struct device *dev, uint16_t host, uint16_t item, size_t size)
{
	const struct smem_config *cfg = dev->config;
	uint32_t asize = ROUND_UP(size, ITEM_ALIGN);
	mm_reg_t prt = smem_partition(dev, host);
	mm_reg_t e = 0;
	k_spinlock_key_t key;
	uint32_t off;

	if (prt == 0) {
		return 0;
	}

	key = hw_spin_lock(cfg->lock.dev, cfg->lock.id);

	e = smem_find(prt, item, &off, NULL);
	if (e != 0 || off == 0U) {
		goto out;
	}
	if (off + ITEM_HDR_SIZE + asize > sys_read32(prt + PRT_FREE_C)) {
		LOG_ERR("no room for item %u", item);
		goto out;
	}

	e = prt + off;
	sys_write32(FIELD_PREP(ITEM_TAG_CANARY, ITEM_CANARY) | FIELD_PREP(ITEM_TAG_ID, item),
		    e + ITEM_TAG);
	sys_write32(asize, e + ITEM_SIZE);
	sys_write32(FIELD_PREP(ITEM_PAD_DATA, asize - size), e + ITEM_PADDING);
	sys_write32(0, e + ITEM_RESERVED);
	/* The header has to be complete before other hosts can see the item */
	barrier_dmem_fence_full();
	sys_write32(off + ITEM_HDR_SIZE + asize, prt + PRT_FREE_UNC);
	e += ITEM_HDR_SIZE;

out:
	hw_spin_unlock(cfg->lock.dev, cfg->lock.id, key);

	return e;
}

static int smem_init(const struct device *dev)
{
	const struct smem_config *cfg = dev->config;

	if (!device_is_ready(cfg->lock.dev)) {
		return -ENODEV;
	}

	DEVICE_MMIO_MAP(dev, K_MEM_CACHE_NONE | K_MEM_DIRECT_MAP);

	return 0;
}

#define SMEM_INIT(n)                                                                               \
	static const struct smem_config smem_config_##n = {                                        \
		DEVICE_MMIO_ROM_INIT(DT_DRV_INST(n)),                                              \
		.size = DT_INST_REG_SIZE(n),                                                       \
		.local_host = DT_INST_PROP(n, qcom_local_host),                                    \
		.lock = HWSPINLOCK_DT_SPEC_INST_GET(n),                                            \
	};                                                                                         \
	static struct smem_data smem_data_##n;                                                     \
	DEVICE_DT_INST_DEFINE(n, smem_init, NULL, &smem_data_##n, &smem_config_##n, POST_KERNEL,   \
			      CONFIG_QCOM_SMEM_INIT_PRIORITY, NULL);

DT_INST_FOREACH_STATUS_OKAY(SMEM_INIT)
