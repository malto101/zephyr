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

#include <stdbool.h>

struct k_thread;
struct hexagon_domain_table;

/**
 * @brief Architecture-specific memory domain data.
 *
 * The domain's page table, taken from a static pool. It maps the
 * domain's partitions and the user stack of stack_owner, the member
 * thread running in user mode, over the kernel's translations. stale
 * is set when the table lost translations while not installed.
 */
struct arch_mem_domain {
	struct hexagon_domain_table *table;
	struct k_thread *stack_owner;
	bool stale;
};

#endif /* !_ASMLANGUAGE && CONFIG_USERSPACE */

#endif /* ZEPHYR_INCLUDE_ARCH_HEXAGON_MMU_H_ */
