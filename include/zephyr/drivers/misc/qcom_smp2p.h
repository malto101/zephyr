/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Qualcomm shared memory point-to-point (SMP2P) API.
 */

#ifndef ZEPHYR_INCLUDE_DRIVERS_MISC_QCOM_SMP2P_H_
#define ZEPHYR_INCLUDE_DRIVERS_MISC_QCOM_SMP2P_H_

#include <stdint.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Qualcomm SMP2P
 * @defgroup qcom_smp2p Qualcomm SMP2P
 * @ingroup misc_interfaces
 *
 * SMP2P lets two processors share named 32-bit state words through SMEM.
 * An outbound entry is written by us. An inbound entry is written by the
 * other processor and can only be read.
 * @{
 */

/** @brief One SMP2P entry, given by a child node of a qcom,smp2p node. */
struct qcom_smp2p_entry {
	/** SMP2P device the entry belongs to. */
	const struct device *dev;
	/** Index of the child node. */
	uint8_t idx;
};

/**
 * @brief Initializer for the entry of a child node of a qcom,smp2p node.
 *
 * @param node_id Node identifier of the child node.
 */
#define QCOM_SMP2P_ENTRY_DT_GET(node_id)                                                           \
	{                                                                                          \
		.dev = DEVICE_DT_GET(DT_PARENT(node_id)),                                          \
		.idx = DT_NODE_CHILD_IDX(node_id),                                                 \
	}

/**
 * @brief Initializer for the entry that a phandle property points at.
 *
 * @param node_id Node identifier of the node with the property.
 * @param prop Lowercase-and-underscores name of the phandle property.
 */
#define QCOM_SMP2P_ENTRY_DT_GET_BY_PHANDLE(node_id, prop)                                          \
	QCOM_SMP2P_ENTRY_DT_GET(DT_PHANDLE(node_id, prop))

/**
 * @brief Callback for changes of an inbound entry.
 *
 * It runs in the interrupt context of the mailbox.
 *
 * @param entry Entry that changed.
 * @param value New value of the entry.
 * @param changed Bits that differ from the value seen last time.
 * @param user_data Pointer given to qcom_smp2p_set_callback().
 */
typedef void (*qcom_smp2p_callback_t)(const struct qcom_smp2p_entry *entry, uint32_t value,
				      uint32_t changed, void *user_data);

/**
 * @brief Change some bits of an outbound entry and notify the other side.
 *
 * @param entry Outbound entry.
 * @param mask Bits to change.
 * @param value New value of the bits in @p mask.
 *
 * @retval 0 on success.
 * @retval -EINVAL if @p entry is inbound.
 * @retval -ENODEV if the entry was not set up.
 * @retval <0 if the mailbox could not be rung.
 */
int qcom_smp2p_update(const struct qcom_smp2p_entry *entry, uint32_t mask, uint32_t value);

/**
 * @brief Read the value of an entry.
 *
 * @param entry Inbound or outbound entry.
 * @param[out] value Value of the entry.
 *
 * @retval 0 on success.
 * @retval -ENOENT if the other side has not added this inbound entry yet.
 */
int qcom_smp2p_get(const struct qcom_smp2p_entry *entry, uint32_t *value);

/**
 * @brief Set the callback for changes of an inbound entry.
 *
 * @param entry Inbound entry.
 * @param cb Callback, or NULL to remove it.
 * @param user_data Pointer passed to @p cb.
 *
 * @retval 0 on success.
 * @retval -EINVAL if @p entry is outbound.
 */
int qcom_smp2p_set_callback(const struct qcom_smp2p_entry *entry, qcom_smp2p_callback_t cb,
			    void *user_data);

/** @} */

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_INCLUDE_DRIVERS_MISC_QCOM_SMP2P_H_ */
