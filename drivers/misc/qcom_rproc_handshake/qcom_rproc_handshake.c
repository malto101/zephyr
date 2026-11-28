/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Boot handshake with the host that loads and starts this processor. Once
 * we are up, we tell the host that we are ready and that it can hand over
 * the resources it held for us. When the host asks us to stop, we
 * acknowledge it. Both directions go over SMP2P entries.
 */

#define DT_DRV_COMPAT qcom_rproc_handshake

#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include <zephyr/drivers/misc/qcom_smp2p.h>

LOG_MODULE_REGISTER(qcom_rproc_handshake, CONFIG_QCOM_RPROC_HANDSHAKE_LOG_LEVEL);

/* Bits we report in our state entry */
#define RPROC_STATE_FATAL    BIT(0)
#define RPROC_STATE_READY    BIT(1)
#define RPROC_STATE_HANDOVER BIT(2)
#define RPROC_STATE_STOP_ACK BIT(3)

/* Bits the host sets in its request entry */
#define RPROC_REQUEST_STOP BIT(0)

struct handshake_config {
	struct qcom_smp2p_entry state;
	struct qcom_smp2p_entry request;
};

static void handshake_request(const struct qcom_smp2p_entry *entry, uint32_t value,
			      uint32_t changed, void *user_data)
{
	const struct handshake_config *cfg = user_data;

	if ((changed & value & RPROC_REQUEST_STOP) != 0U) {
		qcom_smp2p_update(&cfg->state, RPROC_STATE_STOP_ACK, RPROC_STATE_STOP_ACK);
	}
}

static int handshake_init(const struct device *dev)
{
	const struct handshake_config *cfg = dev->config;
	int ret;

	if (!device_is_ready(cfg->state.dev) || !device_is_ready(cfg->request.dev)) {
		return -ENODEV;
	}

	ret = qcom_smp2p_set_callback(&cfg->request, handshake_request, (void *)cfg);
	if (ret != 0) {
		return ret;
	}

	/*
	 * The host reacts to bits that change from the last value it read.
	 * That value may still be the ready bit of an earlier boot. So we
	 * clear everything first and give the host time to read the 0 before
	 * we set ready again.
	 */
	ret = qcom_smp2p_update(&cfg->state, UINT32_MAX, 0);
	if (ret != 0) {
		return ret;
	}
	k_msleep(CONFIG_QCOM_RPROC_HANDSHAKE_SETTLE_MS);

	ret = qcom_smp2p_update(&cfg->state, RPROC_STATE_READY | RPROC_STATE_HANDOVER,
				RPROC_STATE_READY | RPROC_STATE_HANDOVER);
	if (ret == 0) {
		LOG_DBG("%s: ready", dev->name);
	}

	return ret;
}

#define HANDSHAKE_INIT(n)                                                                          \
	static const struct handshake_config handshake_config_##n = {                              \
		.state = QCOM_SMP2P_ENTRY_DT_GET_BY_PHANDLE(DT_DRV_INST(n), qcom_state),           \
		.request = QCOM_SMP2P_ENTRY_DT_GET_BY_PHANDLE(DT_DRV_INST(n), qcom_request),       \
	};                                                                                         \
	DEVICE_DT_INST_DEFINE(n, handshake_init, NULL, NULL, &handshake_config_##n, POST_KERNEL,   \
			      CONFIG_QCOM_RPROC_HANDSHAKE_INIT_PRIORITY, NULL);

DT_INST_FOREACH_STATUS_OKAY(HANDSHAKE_INIT)
