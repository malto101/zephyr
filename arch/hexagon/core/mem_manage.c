/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Hexagon runtime memory mappings
 *
 * The translation backend in mmu.c implements these, see hexagon_mmu.h.
 */

#include <zephyr/kernel.h>
#include <hexagon_mmu.h>

#ifdef CONFIG_MMU

int arch_mem_map(void *virt, uintptr_t phys, size_t size, uint32_t flags)
{
	return hexagon_kernel_map((uintptr_t)virt, phys, size, flags);
}

int arch_mem_unmap(void *addr, size_t size)
{
	return hexagon_kernel_unmap((uintptr_t)addr, size);
}

int arch_page_phys_get(void *virt, uintptr_t *phys)
{
	return hexagon_kernel_phys_get((uintptr_t)virt, phys);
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
