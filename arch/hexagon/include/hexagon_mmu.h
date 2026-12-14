/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_ARCH_HEXAGON_INCLUDE_HEXAGON_MMU_H_
#define ZEPHYR_ARCH_HEXAGON_INCLUDE_HEXAGON_MMU_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <zephyr/arch/hexagon/arch.h>
#include <zephyr/kernel/mm.h>
#include <zephyr/sys/util.h>
#include <hexagon_vm.h>

#ifdef CONFIG_MMU

#define HEXAGON_MMU_PAGE_SHIFT 12U
#define HEXAGON_MMU_L1_SIZE    BIT(HEXAGON_MMU_L1_SHIFT)

#define HEXAGON_KERNEL_VM_START ((uintptr_t)CONFIG_KERNEL_VM_BASE)
#define HEXAGON_KERNEL_VM_END   (HEXAGON_KERNEL_VM_START + (uintptr_t)CONFIG_KERNEL_VM_SIZE)

#define HEXAGON_PTE_ADDR_MASK (~((uint32_t)CONFIG_MMU_PAGE_SIZE - 1U))
#define HEXAGON_PTE_PERM_MASK                                                                      \
	((uint32_t)__HVM_PTE_R | (uint32_t)__HVM_PTE_W | (uint32_t)__HVM_PTE_X |                   \
	 (uint32_t)__HVM_PTE_U)

/* Kernel L1 table, installed while no memory domain's is */
extern uint32_t hexagon_kernel_l1[HEXAGON_MMU_PT_ENTRIES];

static inline uint32_t hexagon_pte_encode(uintptr_t pa, uint32_t perms, uint32_t cache_attr)
{
	return ((uint32_t)pa & HEXAGON_PTE_ADDR_MASK) | perms | (cache_attr << __HVM_PTE_C_SHIFT);
}

static inline bool hexagon_in_kernel_vm(uintptr_t va)
{
	return (va >= HEXAGON_KERNEL_VM_START) && (va < HEXAGON_KERNEL_VM_END);
}

static inline uint32_t hexagon_l1_index(uintptr_t va)
{
	return (uint32_t)(va >> HEXAGON_MMU_L1_SHIFT);
}

static inline uint32_t hexagon_l2_index(uintptr_t va)
{
	return (uint32_t)(va >> HEXAGON_MMU_PAGE_SHIFT) & (HEXAGON_MMU_PT_ENTRIES - 1U);
}

/* Index of va's L2 table among the KERNEL_VM ones */
static inline uint32_t hexagon_kernel_vm_l2_index(uintptr_t va)
{
	return (uint32_t)((va - HEXAGON_KERNEL_VM_START) >> HEXAGON_MMU_L1_SHIFT);
}

/* L2 table of an L1 entry, NULL for a block or an invalid entry */
static inline uint32_t *hexagon_pde_to_l2(uint32_t pde)
{
	if ((pde & __HVM_PDE_S_MASK) != (uint32_t)__HVM_PDE_S_4KB) {
		return NULL;
	}

	return (uint32_t *)K_MEM_VIRT_ADDR((uintptr_t)(pde & HEXAGON_PTE_ADDR_MASK));
}

/* Tables are in the kernel image, HVM walks them by physical address */
static inline uint32_t hexagon_l2_to_pde(const uint32_t *l2)
{
	return (uint32_t)K_MEM_PHYS_ADDR((uintptr_t)l2) | (uint32_t)__HVM_PDE_S_4KB;
}

static inline int32_t hexagon_table_newmap(uint32_t *l1, uint32_t tlb_flush_flag)
{
	return hexagon_vm_newmap((void *)K_MEM_PHYS_ADDR((uintptr_t)l1), VM_TRANS_TYPE_TABLE,
				 tlb_flush_flag);
}

/* Kernel translation of va: a PTE, a block L1 entry, or 0 if unmapped */
static inline uint32_t hexagon_kernel_pte_get(uintptr_t va)
{
	uint32_t pde = hexagon_kernel_l1[hexagon_l1_index(va)];
	const uint32_t *l2 = hexagon_pde_to_l2(pde);

	if (l2 != NULL) {
		return l2[hexagon_l2_index(va)];
	}

	return ((pde & __HVM_PDE_S_MASK) == __HVM_PDE_S_INVALID) ? 0U : pde;
}

/**
 * @brief Map page-aligned memory in the kernel page table.
 *
 * Outside KERNEL_VM, only a 1:1 range within a boot block is accepted,
 * and left as mapped at boot.
 *
 * @param va Virtual address.
 * @param pa Physical address.
 * @param size Size in bytes.
 * @param perms __HVM_PTE_* permission bits, __HVM_PTE_R at least.
 * @param cache_attr __HEXAGON_C_* cache attribute.
 *
 * @retval 0 Mapped.
 * @retval -EINVAL Range unaligned, or outside both KERNEL_VM and the boot
 *                 blocks, or not 1:1 outside KERNEL_VM.
 */
int hexagon_kernel_map(uintptr_t va, uintptr_t pa, size_t size, uint32_t perms,
		       uint32_t cache_attr);

/**
 * @brief Unmap page-aligned memory from the kernel page table.
 *
 * Outside KERNEL_VM, a range within a boot block is left mapped.
 *
 * @param va Virtual address.
 * @param size Size in bytes.
 *
 * @retval 0 Unmapped, or left as a boot block.
 * @retval -EINVAL Range unaligned, or outside both KERNEL_VM and the boot
 *                 blocks.
 */
int hexagon_kernel_unmap(uintptr_t va, size_t size);

#ifdef CONFIG_USERSPACE
/* Propagate changed kernel PTEs in KERNEL_VM to every table and flush them */
void hexagon_domains_sync(uintptr_t start, size_t size);
#endif

#endif /* CONFIG_MMU */

#endif /* ZEPHYR_ARCH_HEXAGON_INCLUDE_HEXAGON_MMU_H_ */
