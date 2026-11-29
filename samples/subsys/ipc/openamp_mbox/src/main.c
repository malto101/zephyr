/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * RPMsg ping-pong over OpenAMP between two processors that share memory and
 * a mailbox. The zephyr,openamp-mbox-sample node names:
 *
 *   mboxes, mbox-names  "tx" kicks the peer, "rx" is the peer kicking us
 *   memory-region       a fixed shared region, mapped uncached, or
 *   smem, smem-host,    a Qualcomm SMEM item allocated at runtime in the
 *   smem-item,          partition shared with smem-host
 *   smem-size
 *
 * Layout: virtio status at 0, buffer pool from 0x400, then the two vrings
 * at the end.
 */

#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/mbox.h>
#include <zephyr/sys/device_mmio.h>
#include <zephyr/sys/sys_io.h>
#include <openamp/open_amp.h>

#define USER DT_INST(0, zephyr_openamp_mbox_sample)

#if DT_NODE_HAS_PROP(USER, smem)
#include <zephyr/drivers/misc/qcom_smem.h>
#define SHM_SIZE DT_PROP(USER, smem_size)
#else
#define SHM_NODE DT_PHANDLE(USER, memory_region)
#define SHM_SIZE DT_REG_SIZE(SHM_NODE)
#endif

#define HOST   IS_ENABLED(CONFIG_SAMPLE_OPENAMP_HOST)
#define NDESC  CONFIG_SAMPLE_OPENAMP_NUM_DESCS
#define ROUNDS CONFIG_SAMPLE_OPENAMP_ROUNDS
#define STATUS 0x0
#define POOL   0x400
#define VR_ALIGN 4
#define VR_SIZE  ROUND_UP(sizeof(struct vring_desc) * NDESC + \
			  sizeof(uint16_t) * (3 + NDESC) + \
			  sizeof(struct vring_used_elem) * NDESC + 8, 64)
#define VR0    (SHM_SIZE - 2 * VR_SIZE)
#define VR1    (SHM_SIZE - VR_SIZE)

BUILD_ASSERT(VR0 > POOL + 2 * RPMSG_BUFFER_SIZE, "shared memory too small");

static const struct mbox_dt_spec tx = MBOX_DT_SPEC_GET(USER, tx);
static const struct mbox_dt_spec rx = MBOX_DT_SPEC_GET(USER, rx);
static mm_reg_t shm;
static K_SEM_DEFINE(kick, 0, 1);
static K_SEM_DEFINE(bound, 0, 1);
static struct virtqueue *vq[2];
static struct rpmsg_endpoint ept;
static volatile uint32_t rx_val, rx_cnt;
static uint32_t kicks_in;

static unsigned char get_status(struct virtio_device *d)
{
	return HOST ? VIRTIO_CONFIG_STATUS_DRIVER_OK : sys_read8(shm + STATUS);
}

static void set_status(struct virtio_device *d, unsigned char s)
{
	sys_write8(s, shm + STATUS);
}

static uint32_t get_features(struct virtio_device *d)
{
	return BIT(VIRTIO_RPMSG_F_NS);
}

static void set_features(struct virtio_device *d, uint32_t f)
{
}

static void notify(struct virtqueue *q)
{
	mbox_send_dt(&tx, NULL);
}

static const struct virtio_dispatch dispatch = {
	.get_status = get_status,
	.set_status = set_status,
	.get_features = get_features,
	.set_features = set_features,
	.notify = notify,
};

static void mbox_cb(const struct device *d, mbox_channel_id_t ch, void *u, struct mbox_msg *m)
{
	kicks_in++;
	k_sem_give(&kick);
}

static int ept_cb(struct rpmsg_endpoint *e, void *data, size_t len, uint32_t src, void *priv)
{
	rx_val = *(uint32_t *)data;
	rx_cnt++;
	return RPMSG_SUCCESS;
}

static void unbind(struct rpmsg_endpoint *e)
{
	rpmsg_destroy_ept(e);
}

static void ns_bind(struct rpmsg_device *rdev, const char *name, uint32_t dest)
{
	int ret = rpmsg_create_ept(&ept, rdev, name, RPMSG_ADDR_ANY, dest, ept_cb, unbind);

	printk("ns bind %s dest %u: %d\n", name, dest, ret);
	k_sem_give(&bound);
}

/* Process kicks until @p cnt messages have arrived */
static int wait_rx(uint32_t cnt, k_timeout_t to)
{
	while (rx_cnt < cnt) {
		if (k_sem_take(&kick, to) != 0) {
			return -ETIMEDOUT;
		}
		virtqueue_notification(vq[HOST ? 0 : 1]);
	}
	return 0;
}

static mm_reg_t shm_get(void)
{
	mm_reg_t va;

#if DT_NODE_HAS_PROP(USER, smem)
	va = qcom_smem_alloc(DEVICE_DT_GET(DT_PHANDLE(USER, smem)), DT_PROP(USER, smem_host),
			     DT_PROP(USER, smem_item), SHM_SIZE);
#else
	device_map(&va, DT_REG_ADDR(SHM_NODE), SHM_SIZE, K_MEM_CACHE_NONE);
#endif
	return va;
}

static int rpmsg_start(struct rpmsg_virtio_device *rvdev)
{
	struct metal_init_params mp = METAL_INIT_DEFAULTS;
	static metal_phys_addr_t physmap[1];
	static struct metal_io_region io;
	static struct virtio_vring_info vrings[2];
	static struct virtio_device vdev;
	static struct rpmsg_virtio_shm_pool pool;
	int ret;

	ret = metal_init(&mp);
	if (ret != 0) {
		return ret;
	}
	physmap[0] = shm;
	metal_io_init(&io, (void *)shm, physmap, SHM_SIZE, -1, 0, NULL);

	for (int i = 0; i < 2; i++) {
		vq[i] = virtqueue_allocate(NDESC);
		if (vq[i] == NULL) {
			return -ENOMEM;
		}
		vrings[i].io = &io;
		vrings[i].info.vaddr = (void *)(shm + (i == 0 ? VR0 : VR1));
		vrings[i].info.num_descs = NDESC;
		vrings[i].info.align = VR_ALIGN;
		vrings[i].vq = vq[i];
	}
	vdev.role = HOST ? RPMSG_HOST : RPMSG_REMOTE;
	vdev.vrings_num = 2;
	vdev.func = (struct virtio_dispatch *)&dispatch;
	vdev.vrings_info = vrings;

	if (!HOST) {
		/* Blocks until the host writes DRIVER_OK */
		ret = rpmsg_init_vdev(rvdev, &vdev, NULL, &io, NULL);
		if (ret != 0) {
			return ret;
		}
		return rpmsg_create_ept(&ept, rpmsg_virtio_get_rpmsg_device(rvdev), "ampping",
					RPMSG_ADDR_ANY, RPMSG_ADDR_ANY, ept_cb, unbind);
	}

	rpmsg_virtio_init_shm_pool(&pool, (void *)(shm + POOL), VR0 - POOL);
	ret = rpmsg_init_vdev(rvdev, &vdev, ns_bind, &io, &pool);
	if (ret != 0) {
		return ret;
	}
	printk("waiting for remote\n");
	/* The remote announces its endpoint through the name service */
	while (k_sem_take(&bound, K_NO_WAIT) != 0) {
		if (k_sem_take(&kick, K_SECONDS(60)) != 0) {
			return -ETIMEDOUT;
		}
		virtqueue_notification(vq[0]);
	}
	return 0;
}

int main(void)
{
	static struct rpmsg_virtio_device rvdev;
	uint32_t bad = 0;
	uint32_t t0;
	uint32_t us;
	int ret;

	/* Give the console's host side time to connect */
	k_msleep(2000);
	printk("openamp %s on %s\n", HOST ? "host" : "remote", CONFIG_BOARD_TARGET);

	shm = shm_get();
	printk("shm %#lx size %#x\n", (unsigned long)shm, (unsigned int)SHM_SIZE);
	if (shm == 0) {
		return 0;
	}
	if (HOST) {
		/* The remote must not see a stale DRIVER_OK, it waits for ours */
		memset((void *)shm, 0, SHM_SIZE);
	}

	ret = mbox_register_callback_dt(&rx, mbox_cb, NULL);
	if (ret == 0) {
		ret = mbox_set_enabled_dt(&rx, true);
	}
	if (ret != 0) {
		printk("mbox %d\n", ret);
		return 0;
	}

	ret = rpmsg_start(&rvdev);
	printk("rpmsg %d\n", ret);
	if (ret != 0) {
		return 0;
	}

	t0 = k_cycle_get_32();
	for (uint32_t i = 0; i < ROUNDS; i++) {
		uint32_t v = HOST ? 2U * i : 2U * i + 1U;

		if (!HOST) {
			if (wait_rx(i + 1, K_SECONDS(10)) != 0) {
				printk("timeout at %u\n", i);
				break;
			}
			if (rx_val != v - 1U) {
				bad++;
			}
		}
		ret = rpmsg_send(&ept, &v, sizeof(v));
		if (ret < 0) {
			printk("send %u: %d\n", i, ret);
			break;
		}
		if (HOST) {
			if (wait_rx(i + 1, K_SECONDS(10)) != 0) {
				printk("timeout at %u\n", i);
				break;
			}
			if (rx_val != v + 1U) {
				bad++;
			}
		}
	}
	us = k_cyc_to_us_floor32(k_cycle_get_32() - t0);

	printk("done rx %u bad %u kicks %u, %u us (%u us/round)\n", rx_cnt, bad, kicks_in, us,
	       rx_cnt != 0U ? us / rx_cnt : 0U);
	return 0;
}
