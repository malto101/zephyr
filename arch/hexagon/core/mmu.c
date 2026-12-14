/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Hexagon kernel page table
 *
 * Replaces the boot table, which is RWX everywhere, with a
 * VM_TRANS_TYPE_TABLE map that enforces W^X on the kernel image:
 *
 *                     U   R   W   X   Granule
 *   Text              1   1   0   1   4KB
 *   Rodata            1   1   0   0   4KB
 *   RAM               0   1   1   0   4KB, up to the next 4MB boundary
 *   Console device    1   1   1   0   4MB
 *   HVM kernel image  0   1   1   1   4MB
 *
 * Guest mode enforces R/W/X and ignores U, user mode also needs U.
 * Console output runs at user tier during trap0 dispatch.
 */

#include <zephyr/kernel.h>
#include <zephyr/devicetree.h>
#include <zephyr/init.h>
#include <zephyr/linker/linker-defs.h>
#include <zephyr/sys/barrier.h>
#include <hexagon_vm.h>
#include <hexagon_mmu.h>

#define HEXAGON_HVM_END (CONFIG_HEXAGON_H2_KERNEL_BASE + CONFIG_HEXAGON_H2_KERNEL_SIZE)

BUILD_ASSERT(BIT(HEXAGON_MMU_PAGE_SHIFT) == CONFIG_MMU_PAGE_SIZE, "HVM page tables use 4KB pages");
BUILD_ASSERT(IS_ALIGNED(CONFIG_KERNEL_VM_BASE, HEXAGON_MMU_L1_SIZE) &&
	     IS_ALIGNED(CONFIG_KERNEL_VM_SIZE, HEXAGON_MMU_L1_SIZE),
	     "KERNEL_VM must be 4MB-aligned");
BUILD_ASSERT(IS_ALIGNED(CONFIG_HEXAGON_H2_KERNEL_BASE, HEXAGON_MMU_L1_SIZE) &&
	     IS_ALIGNED(CONFIG_HEXAGON_H2_KERNEL_SIZE, HEXAGON_MMU_L1_SIZE),
	     "HVM kernel window must be 4MB-aligned");
BUILD_ASSERT(HEXAGON_HVM_END <= CONFIG_KERNEL_VM_BASE ||
	     CONFIG_HEXAGON_H2_KERNEL_BASE >= CONFIG_KERNEL_VM_BASE + CONFIG_KERNEL_VM_SIZE,
	     "HVM kernel window overlaps KERNEL_VM");

#if defined(CONFIG_LLEXT) && !defined(CONFIG_LLEXT_CUSTOM_HEAP_PLACEMENT)
#define HEXAGON_MMU_LLEXT_HEAP
extern char __llext_heap_region_start[];
extern char __llext_heap_region_end[];
#endif

uint32_t hexagon_kernel_l1[HEXAGON_MMU_PT_ENTRIES] __aligned(HEXAGON_MMU_PT_SIZE);

static uint32_t hexagon_kernel_vm_l2[HEXAGON_KERNEL_VM_L2_TABLES][HEXAGON_MMU_PT_ENTRIES]
	__aligned(HEXAGON_MMU_PT_SIZE);

static uint32_t *hexagon_kernel_l2_entry(uintptr_t va)
{
	return &hexagon_kernel_vm_l2[hexagon_kernel_vm_l2_index(va)][hexagon_l2_index(va)];
}

/* Map [start, end) 1:1, keeping pages already mapped by an earlier region */
static void hexagon_kernel_map_pages(uintptr_t start, uintptr_t end, uint32_t perms)
{
	for (uintptr_t va = ROUND_DOWN(start, CONFIG_MMU_PAGE_SIZE); va < end;
	     va += CONFIG_MMU_PAGE_SIZE) {
		uint32_t *pte = hexagon_kernel_l2_entry(va);

		if (*pte == 0U) {
			*pte = hexagon_pte_encode(va, perms, __HEXAGON_C_WB_L2);
		}
	}
}

static void hexagon_kernel_map_block(uintptr_t base, uint32_t perms, uint32_t cache_attr)
{
	hexagon_kernel_l1[hexagon_l1_index(base)] =
		hexagon_pte_encode(base, perms, cache_attr) | __HVM_PDE_S_4MB;
}

/* EARLY: memory domains copy this table before PRE_KERNEL_1 */
static int hexagon_kernel_map_init(void)
{
	uintptr_t text_end = (uintptr_t)__text_region_end;
	uintptr_t rodata_end = (uintptr_t)__rodata_region_end;
	uintptr_t ram_start = ROUND_UP(MAX(text_end, rodata_end), CONFIG_MMU_PAGE_SIZE);
	uintptr_t ram_end = MIN(ROUND_UP((uintptr_t)_image_ram_end, HEXAGON_MMU_L1_SIZE),
				HEXAGON_KERNEL_VM_END);

	if (!hexagon_in_kernel_vm((uintptr_t)__text_region_start) ||
	    (uintptr_t)_image_ram_end > HEXAGON_KERNEL_VM_END) {
		k_panic();
	}

	for (uint32_t i = 0U; i < HEXAGON_MMU_PT_ENTRIES; i++) {
		hexagon_kernel_l1[i] = __HVM_PDE_S_INVALID;
	}
	for (uint32_t i = 0U; i < HEXAGON_KERNEL_VM_L2_TABLES; i++) {
		hexagon_kernel_l1[HEXAGON_KERNEL_VM_L1_FIRST + i] =
			hexagon_l2_to_pde(hexagon_kernel_vm_l2[i]);
	}

	hexagon_kernel_map_pages((uintptr_t)__text_region_start, text_end,
				 __HVM_PTE_R | __HVM_PTE_X | __HVM_PTE_U);
	hexagon_kernel_map_pages((uintptr_t)__rodata_region_start, rodata_end,
				 __HVM_PTE_R | __HVM_PTE_U);
	hexagon_kernel_map_pages(ram_start, ram_end, __HVM_PTE_R | __HVM_PTE_W);

#if DT_HAS_CHOSEN(zephyr_console)
	hexagon_kernel_map_block(HVM_CONSOLE_MAP_BASE,
				 __HVM_PTE_R | __HVM_PTE_W | __HVM_PTE_U | __HVM_PTE_SHARED,
				 __HEXAGON_C_DEV);
#endif

	for (uintptr_t base = CONFIG_HEXAGON_H2_KERNEL_BASE; base < HEXAGON_HVM_END;
	     base += HEXAGON_MMU_L1_SIZE) {
		hexagon_kernel_map_block(base, __HVM_PTE_R | __HVM_PTE_W | __HVM_PTE_X,
					 __HEXAGON_C_WB_L2);
	}

	if (hexagon_vm_newmap(hexagon_kernel_l1, VM_TRANS_TYPE_TABLE, VM_TLB_INVALIDATE_TRUE) !=
	    0) {
		k_panic();
	}

	return 0;
}

SYS_INIT(hexagon_kernel_map_init, EARLY, 0);

static bool hexagon_in_llext_heap(uintptr_t addr, size_t size)
{
#ifdef HEXAGON_MMU_LLEXT_HEAP
	return (addr >= (uintptr_t)__llext_heap_region_start) &&
	       (size <= (uintptr_t)__llext_heap_region_end - addr);
#else
	ARG_UNUSED(addr);
	ARG_UNUSED(size);

	return false;
#endif
}

int hexagon_mmu_set_perms(uintptr_t addr, size_t size, uint32_t flags)
{
	uint32_t perms = __HVM_PTE_R;

	if (!hexagon_in_llext_heap(addr, size)) {
		return ((flags & K_MEM_PERM_EXEC) != 0U) ? -ENOTSUP : 0;
	}

	__ASSERT(IS_ALIGNED(addr, CONFIG_MMU_PAGE_SIZE) && IS_ALIGNED(size, CONFIG_MMU_PAGE_SIZE),
		 "unaligned range %#lx+%#zx", addr, size);

	if ((flags & K_MEM_PERM_RW) != 0U) {
		perms |= __HVM_PTE_W;
	}
	if ((flags & K_MEM_PERM_EXEC) != 0U) {
		perms |= __HVM_PTE_X;
	}

	for (uintptr_t va = addr; va < addr + size; va += CONFIG_MMU_PAGE_SIZE) {
		uint32_t *pte = hexagon_kernel_l2_entry(va);

		*pte = (*pte & ~HEXAGON_PTE_PERM_MASK) | perms;
	}

#ifdef CONFIG_USERSPACE
	hexagon_domains_sync(addr, size);
#else
	/* vmclrmap has no memory clobber */
	barrier_dmem_fence_full();
	(void)hexagon_vm_clrmap((void *)addr, size);
#endif

	return 0;
}
