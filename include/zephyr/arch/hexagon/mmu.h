/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Hexagon MMU state held in kernel objects
 *
 * Private to the translation backend in arch/hexagon/core/mmu.c.
 */

#ifndef ZEPHYR_INCLUDE_ARCH_HEXAGON_MMU_H_
#define ZEPHYR_INCLUDE_ARCH_HEXAGON_MMU_H_

#if !defined(_ASMLANGUAGE) && defined(CONFIG_USERSPACE)

#include <zephyr/types.h>
#include <hexagon_vm.h>

/*
 * Per-partition entry budget for the greedy largest-aligned-size-class
 * decomposition of a partition into VM_TRANS_TYPE_LINEAR entries. A
 * well-aligned region (the common case) needs exactly one entry. The
 * budget also covers oddly-aligned or sized regions. Running out
 * mid-region is logged and stops early rather than treating it as
 * fatal.
 */
#define HEXAGON_MEM_DOMAIN_PARTITION_ENTRIES 4

/**
 * @brief Architecture-specific memory domain data.
 *
 * list holds one dense run of VM_TRANS_TYPE_LINEAR entries per
 * partition, then a chain entry to the shared fixed tail. It is never
 * installed itself: each member user thread's own map chains to it.
 */
struct arch_mem_domain {
	struct hexagon_linear_entry
		list[(CONFIG_MAX_DOMAIN_PARTITIONS * HEXAGON_MEM_DOMAIN_PARTITION_ENTRIES) + 1]
		__aligned(8);
};

/**
 * @brief Per-thread MMU data.
 *
 * Linear map installed while the thread runs in user mode: its own
 * stack, then a chain entry to its memory domain's list. map_stale is
 * set whenever either changes, so the next install invalidates this
 * map's HVM ASID.
 */
struct hexagon_mmu_thread {
	uint8_t map_stale;
	struct hexagon_linear_entry map[CONFIG_HEXAGON_USER_STACK_ENTRIES + 1] __aligned(8);
};

#endif /* !_ASMLANGUAGE && CONFIG_USERSPACE */

#endif /* ZEPHYR_INCLUDE_ARCH_HEXAGON_MMU_H_ */
