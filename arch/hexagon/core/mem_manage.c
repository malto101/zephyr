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
#include <hexagon_mmu.h>

int arch_mem_map(void *virt, uintptr_t phys, size_t size, uint32_t flags)
{
	if (!IS_ENABLED(CONFIG_MMU)) {
		return -ENOTSUP;
	}

	return hexagon_kernel_map((uintptr_t)virt, phys, size, flags);
}

int arch_mem_unmap(void *addr, size_t size)
{
	if (!IS_ENABLED(CONFIG_MMU)) {
		return -ENOTSUP;
	}

	return hexagon_kernel_unmap((uintptr_t)addr, size);
}

int arch_page_phys_get(void *virt, uintptr_t *phys)
{
	if (!IS_ENABLED(CONFIG_MMU)) {
		return -ENOTSUP;
	}

	return hexagon_kernel_phys_get((uintptr_t)virt, phys);
}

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
