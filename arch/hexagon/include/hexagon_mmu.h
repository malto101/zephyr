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
 * @brief Map page-aligned memory in the kernel translation table.
 *
 * Outside KERNEL_VM, only a 1:1 range within a boot block is accepted,
 * and left as mapped at boot: flags are ignored. Alignment and a range
 * crossing the end of KERNEL_VM are checked by assertions only.
 *
 * @param va Virtual address.
 * @param pa Physical address.
 * @param size Size in bytes.
 * @param flags K_MEM_PERM_* and K_MEM_CACHE_* flags.
 *
 * @retval 0 Mapped.
 * @retval -EINVAL Range outside both KERNEL_VM and the boot blocks, or
 *                 not 1:1 outside KERNEL_VM.
 */
int hexagon_kernel_map(uintptr_t va, uintptr_t pa, size_t size, uint32_t flags);

/**
 * @brief Unmap page-aligned memory from the kernel translation table.
 *
 * Outside KERNEL_VM, a range within a boot block is left mapped.
 * Alignment is checked by assertions only.
 *
 * @param va Virtual address.
 * @param size Size in bytes.
 *
 * @retval 0 Unmapped, or left as a boot block.
 * @retval -EINVAL Range outside both KERNEL_VM and the boot blocks.
 */
int hexagon_kernel_unmap(uintptr_t va, size_t size);

/**
 * @brief Look up the physical address of a kernel virtual address.
 *
 * @param va Virtual address.
 * @param pa Physical address of va, unless NULL.
 *
 * @retval 0 va is mapped.
 * @retval -EFAULT va is not mapped.
 */
int hexagon_kernel_phys_get(uintptr_t va, uintptr_t *pa);

/* Propagate changed kernel translations in KERNEL_VM to every domain and flush them */
void hexagon_domains_sync(uintptr_t start, size_t size);

#endif /* ZEPHYR_ARCH_HEXAGON_INCLUDE_HEXAGON_MMU_H_ */
