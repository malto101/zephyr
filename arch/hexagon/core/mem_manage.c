/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Hexagon runtime memory mappings
 *
 * mmu.c maps the kernel image, the console and HVM 1:1 at boot. With
 * CONFIG_KERNEL_DIRECT_MAP, arch_mem_map() only changes the permissions
 * of llext heap pages and arch_mem_unmap() has nothing to do.
 */

#include <zephyr/kernel.h>
#include <zephyr/sys/__assert.h>
#include <hexagon_mmu.h>

#ifdef CONFIG_MMU

int arch_mem_map(void *virt, uintptr_t phys, size_t size, uint32_t flags)
{
	__ASSERT((uintptr_t)virt == phys,
		 "hexagon requires CONFIG_KERNEL_DIRECT_MAP (virt %p != phys 0x%lx)",
		 virt, phys);

	if ((uintptr_t)virt != phys) {
		return -EINVAL;
	}

	return hexagon_mmu_set_perms(phys, size, flags);
}

int arch_mem_unmap(void *addr, size_t size)
{
	ARG_UNUSED(addr);
	ARG_UNUSED(size);

	return 0;
}

int arch_page_phys_get(void *virt, uintptr_t *phys)
{
	if (phys != NULL) {
		*phys = (uintptr_t)virt;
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
