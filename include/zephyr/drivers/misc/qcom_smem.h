/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Qualcomm shared memory (SMEM) API.
 */

#ifndef ZEPHYR_INCLUDE_DRIVERS_MISC_QCOM_SMEM_H_
#define ZEPHYR_INCLUDE_DRIVERS_MISC_QCOM_SMEM_H_

#include <stddef.h>
#include <stdint.h>
#include <zephyr/device.h>
#include <zephyr/sys/device_mmio.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Qualcomm SMEM
 * @defgroup qcom_smem Qualcomm SMEM
 * @ingroup misc_interfaces
 *
 * SMEM is DDR shared by the processors of a Qualcomm SoC. It is split into
 * partitions, one for each pair of processors, and each partition holds
 * numbered items.
 * @{
 */

/** Host ID that selects the global partition, shared by all hosts */
#define QCOM_SMEM_HOST_GLOBAL 0xfffeU

/**
 * @brief Find an item in the partition shared with another processor.
 *
 * @param dev SMEM device.
 * @param host SMEM host ID of the other processor, or QCOM_SMEM_HOST_GLOBAL.
 * @param item Item number.
 * @param size If not NULL, set to the size of the item in bytes.
 *
 * @return Uncached address of the item, or 0 if there is no such item.
 */
mm_reg_t qcom_smem_get(const struct device *dev, uint16_t host, uint16_t item, size_t *size);

/**
 * @brief Find an item in the partition shared with another processor, and
 * allocate it if it does not exist yet.
 *
 * Allocation takes the SMEM hardware spinlock, because the other processor
 * may be allocating at the same time.
 *
 * @param dev SMEM device.
 * @param host SMEM host ID of the other processor, or QCOM_SMEM_HOST_GLOBAL.
 * @param item Item number.
 * @param size Size in bytes to allocate if the item is new.
 *
 * @return Uncached address of the item, or 0 if it could not be found or
 *         allocated.
 */
mm_reg_t qcom_smem_alloc(const struct device *dev, uint16_t host, uint16_t item, size_t size);

/** @} */

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_INCLUDE_DRIVERS_MISC_QCOM_SMEM_H_ */
