/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_ARCH_HEXAGON_INCLUDE_HEXAGON_MMU_H_
#define ZEPHYR_ARCH_HEXAGON_INCLUDE_HEXAGON_MMU_H_

/*
 * Translation backend interface. mem_manage.c and userspace.c hold the
 * policy, mmu.c implements it with HVM page tables.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <zephyr/kernel.h>

/* Access rights, as returned by hexagon_mmu_user_perms() */
#define HEXAGON_MMU_PERM_R BIT(0)
#define HEXAGON_MMU_PERM_W BIT(1)
#define HEXAGON_MMU_PERM_X BIT(2)
/* Accessible in user mode. Guest mode ignores it. */
#define HEXAGON_MMU_PERM_U BIT(3)

/* [start, start + size) inside [base, base + len), without overflowing */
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

/** @brief Whether part passed arch_mem_domain_partition_add() and can be mapped. */
bool hexagon_partition_is_mappable(const struct k_mem_partition *part);

/** @brief HEXAGON_MMU_PERM_* granted by a K_MEM_PARTITION_* attribute. */
uint32_t hexagon_partition_perms(k_mem_partition_attr_t attr);

/*
 * Provided by the backend. Called with z_mem_domain_lock held, except
 * hexagon_mmu_switch().
 */

/** @brief Whether partitions can cover [start, start + size). */
bool hexagon_mmu_region_supported(uintptr_t start, size_t size);

/**
 * @brief Set up the translation of a new memory domain.
 *
 * @retval 0 Set up.
 * @retval -ENOMEM No translation resources left.
 */
int hexagon_mmu_domain_init(struct k_mem_domain *domain);

/** @brief Release the translation of a domain with no threads left. */
void hexagon_mmu_domain_deinit(struct k_mem_domain *domain);

/**
 * @brief Map a partition the core already recorded.
 *
 * On failure the core still keeps the partition, it stays unmapped until
 * removed.
 *
 * @retval 0 Mapped.
 * @retval -ENOMEM No L2 table left.
 */
int hexagon_mmu_partition_add(struct k_mem_domain *domain, uint32_t partition_id);

/** @brief Unmap a partition, called before the core clears it. */
void hexagon_mmu_partition_remove(struct k_mem_domain *domain, uint32_t partition_id);

/**
 * @brief Called when a user thread joins its domain or drops to user mode.
 *
 * @retval 0 Done.
 * @retval -ENOMEM No L2 table left.
 */
int hexagon_mmu_thread_add(struct k_thread *thread);

/**
 * @brief Unmap the stack of a thread leaving its domain.
 *
 * thread->mem_domain_info.mem_domain still names that domain, but the
 * thread is already unlinked from it.
 */
void hexagon_mmu_thread_remove(struct k_thread *thread);

/**
 * @brief Install the translation of a user thread, or the kernel's if NULL.
 *
 * Called with interrupts locked.
 */
void hexagon_mmu_switch(struct k_thread *thread);

/**
 * @brief Get the HEXAGON_MMU_PERM_* of va for thread in user mode.
 *
 * *end is set to the end of the range with the same permissions, 0 for the
 * top of the address space.
 *
 * @return Permissions, 0 if va is unmapped.
 */
uint32_t hexagon_mmu_user_perms(const struct k_thread *thread, uintptr_t va, uintptr_t *end);

#endif /* CONFIG_USERSPACE */

/* Provided with USERSPACE, declared for IS_ENABLED() callers */

/** @brief Whether a fault from user mode came before a pending domain switch. */
bool hexagon_mmu_fault_is_stale(void);

/**
 * @brief Leave a domain table another CPU is releasing.
 *
 * Called with interrupts locked.
 */
void hexagon_mmu_evict_poll(void);

/* Provided with DEMAND_PAGING, declared for IS_ENABLED() callers */

/**
 * @brief Resolve a page fault at va.
 *
 * @retval true The faulting packet can run again.
 * @retval false Not resolved, the fault is fatal.
 */
bool hexagon_mmu_page_fault(uintptr_t va, uint32_t cause, bool user, bool irqs_enabled);

#endif /* ZEPHYR_ARCH_HEXAGON_INCLUDE_HEXAGON_MMU_H_ */
