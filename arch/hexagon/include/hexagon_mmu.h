/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_ARCH_HEXAGON_INCLUDE_HEXAGON_MMU_H_
#define ZEPHYR_ARCH_HEXAGON_INCLUDE_HEXAGON_MMU_H_

/*
 * Translation backend interface. mem_manage.c and userspace.c hold the
 * policy, mmu.c implements it in one HVM translation format.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <zephyr/kernel.h>

/* Access rights of a translation, as returned by hexagon_mmu_user_perms() */
#define HEXAGON_MMU_PERM_R BIT(0)
#define HEXAGON_MMU_PERM_W BIT(1)
#define HEXAGON_MMU_PERM_X BIT(2)
/* Accessible in user mode. Guest mode ignores it. */
#define HEXAGON_MMU_PERM_U BIT(3)

/* [start, start + size) inside [base, base + len), overflow-safe */
static inline bool hexagon_range_within(uintptr_t start, size_t size, uintptr_t base, size_t len)
{
	return (start >= base) && (size <= len) && ((start - base) <= (len - size));
}

/**
 * @brief Map page-aligned memory for the kernel.
 *
 * @param va Virtual address.
 * @param pa Physical address.
 * @param size Size in bytes.
 * @param flags K_MEM_PERM_* and K_MEM_CACHE_* flags.
 *
 * @retval 0 Mapped.
 * @retval -EINVAL The backend cannot map va to pa.
 * @retval -ENOTSUP The backend cannot give the range these permissions.
 * @retval -ENOMEM No translation resources left.
 */
int hexagon_kernel_map(uintptr_t va, uintptr_t pa, size_t size, uint32_t flags);

/**
 * @brief Unmap page-aligned memory mapped by hexagon_kernel_map().
 *
 * @param va Virtual address.
 * @param size Size in bytes.
 *
 * @retval 0 Unmapped, or left mapped as at boot.
 * @retval -EINVAL The backend cannot unmap the range.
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

#ifdef CONFIG_USERSPACE

/* Provided by userspace.c */

/* Whether part passed arch_mem_domain_partition_add() and is mapped */
bool hexagon_partition_is_mappable(const struct k_mem_partition *part);

/* HEXAGON_MMU_PERM_* granted by a K_MEM_PARTITION_* attribute */
uint32_t hexagon_partition_perms(k_mem_partition_attr_t attr);

/*
 * Provided by the backend. Called with z_mem_domain_lock held, except
 * hexagon_mmu_switch().
 */

/* Whether partitions can cover [start, start + size) */
bool hexagon_mmu_region_supported(uintptr_t start, size_t size);

/**
 * @brief Set up the translation of a new memory domain.
 *
 * @retval 0 Set up.
 * @retval -ENOMEM No translation resources left.
 */
int hexagon_mmu_domain_init(struct k_mem_domain *domain);

/* Release the translation of domain, which has no threads left */
void hexagon_mmu_domain_deinit(struct k_mem_domain *domain);

/* Map partition_id, already recorded and mappable; -ENOMEM if out of L2 tables */
int hexagon_mmu_partition_add(struct k_mem_domain *domain, uint32_t partition_id);

/* Unmap partition_id, before the core clears it */
void hexagon_mmu_partition_remove(struct k_mem_domain *domain, uint32_t partition_id);

/* thread, in user mode, joined its domain or is dropping to user mode */
int hexagon_mmu_thread_add(struct k_thread *thread);

/* thread is leaving mem_domain_info.mem_domain, already unlinked from it */
void hexagon_mmu_thread_remove(struct k_thread *thread);

/*
 * Install the translation of user thread thread, or the kernel's if NULL.
 * Called with interrupts locked.
 */
void hexagon_mmu_switch(struct k_thread *thread);

/*
 * HEXAGON_MMU_PERM_* of va for thread in user mode, 0 if unmapped. *end
 * is the end of the range sharing them, 0 for the top of the address space.
 */
uint32_t hexagon_mmu_user_perms(const struct k_thread *thread, uintptr_t va, uintptr_t *end);

#endif /* CONFIG_USERSPACE */

/* Provided with USERSPACE, declared for IS_ENABLED() callers */

/* Whether a fault from user mode came before a pending domain switch */
bool hexagon_mmu_fault_is_stale(void);

/* Leave a domain table another CPU is releasing. Called with interrupts locked */
void hexagon_mmu_evict_poll(void);

/* Provided with DEMAND_PAGING, declared for IS_ENABLED() callers */

/* Resolve a fault at va. True if the faulting packet can run again */
bool hexagon_mmu_page_fault(uintptr_t va, uint32_t cause, bool user, bool irqs_enabled);

#endif /* ZEPHYR_ARCH_HEXAGON_INCLUDE_HEXAGON_MMU_H_ */
