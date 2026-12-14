/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Hexagon runtime memory mappings
 *
 * mmu.c maps the kernel image, the console and HVM 1:1 at boot.
 * arch_mem_map() and arch_mem_unmap() edit the KERNEL_VM pages. Outside
 * KERNEL_VM they only accept 1:1 requests within the console and HVM
 * blocks, which stay as mapped at boot.
 */

#include <zephyr/kernel.h>
#include <zephyr/kernel/mm.h>
#include <hexagon_mmu.h>

#ifdef CONFIG_MMU

static uint32_t hexagon_pte_perms_from_flags(uint32_t flags)
{
	uint32_t perms = __HVM_PTE_R;

	if ((flags & K_MEM_PERM_RW) != 0U) {
		perms |= __HVM_PTE_W;
	}
	if ((flags & K_MEM_PERM_EXEC) != 0U) {
		perms |= __HVM_PTE_X;
	}
	if ((flags & K_MEM_PERM_USER) != 0U) {
		perms |= __HVM_PTE_U;
	}

	return perms;
}

static uint32_t hexagon_cache_attr_from_flags(uint32_t flags)
{
	uint32_t cache_attr;

	switch (flags & K_MEM_CACHE_MASK) {
	case K_MEM_CACHE_NONE:
		cache_attr = __HEXAGON_C_DEV;
		break;
	case K_MEM_CACHE_WT:
		cache_attr = __HEXAGON_C_WT_L2;
		break;
	default:
		cache_attr = __HEXAGON_C_WB_L2;
		break;
	}

	return cache_attr;
}

int arch_mem_map(void *virt, uintptr_t phys, size_t size, uint32_t flags)
{
	return hexagon_kernel_map((uintptr_t)virt, phys, size, hexagon_pte_perms_from_flags(flags),
				  hexagon_cache_attr_from_flags(flags));
}

int arch_mem_unmap(void *addr, size_t size)
{
	return hexagon_kernel_unmap((uintptr_t)addr, size);
}

int arch_page_phys_get(void *virt, uintptr_t *phys)
{
	uintptr_t va = (uintptr_t)virt;
	uint32_t pte = hexagon_kernel_pte_get(va);
	uintptr_t offset_mask =
		hexagon_in_kernel_vm(va) ? (CONFIG_MMU_PAGE_SIZE - 1U) : (HEXAGON_MMU_L1_SIZE - 1U);

	if (pte == 0U) {
		return -EFAULT;
	}

	if (phys != NULL) {
		*phys = ((uintptr_t)pte & ~offset_mask) | (va & offset_mask);
	}

	return 0;
}

#endif /* CONFIG_MMU */

#include <hexagon_vm.h>

/* Cache operations using HVM vmcache hypercall */

void arch_dcache_flush_all(void)
{
	hexagon_vm_cache(hvmc_dccleaninva, 0, 0);
}

void arch_dcache_invd_all(void)
{
	hexagon_vm_cache(hvmc_dckill, 0, 0);
}

void arch_dcache_flush_and_invd_all(void)
{
	hexagon_vm_cache(hvmc_dccleaninva, 0, 0);
}
