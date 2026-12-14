/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_ARCH_HEXAGON_INCLUDE_HEXAGON_MMU_H_
#define ZEPHYR_ARCH_HEXAGON_INCLUDE_HEXAGON_MMU_H_

/* Kernel translation interface, independent of the HVM translation format */

#include <stddef.h>
#include <stdint.h>

/**
 * @brief Set the K_MEM_PERM_* permissions of page-aligned memory.
 *
 * Only llext heap pages can change, other RAM stays RW.
 *
 * @retval 0 Permissions set, or left unchanged outside the llext heaps.
 * @retval -ENOTSUP K_MEM_PERM_EXEC requested outside the llext heaps.
 */
int hexagon_mmu_set_perms(uintptr_t addr, size_t size, uint32_t flags);

/* Propagate changed kernel translations in KERNEL_VM to every domain and flush them */
void hexagon_domains_sync(uintptr_t start, size_t size);

#endif /* ZEPHYR_ARCH_HEXAGON_INCLUDE_HEXAGON_MMU_H_ */
