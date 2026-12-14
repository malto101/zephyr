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
 *   Image RAM         0   1   1   0   4KB
 *   Console device    1   1   1   0   4MB
 *   HVM kernel image  0   1   1   1   4MB
 *
 * Guest mode enforces R/W/X and ignores U, user mode also needs U.
 * Console output runs at user tier during trap0 dispatch.
 * The rest of KERNEL_VM is left to arch_mem_map().
 */

#include <zephyr/kernel.h>
#include <zephyr/devicetree.h>
#include <zephyr/init.h>
#include <zephyr/kernel/mm.h>
#include <zephyr/linker/linker-defs.h>
#include <zephyr/sys/barrier.h>
#include <hexagon_vm.h>
#include <hexagon_mmu.h>
#include <hexagon_page_table.h>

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
BUILD_ASSERT(IS_ENABLED(CONFIG_HEXAGON_KERNEL_NON_IDENTITY_MAP) == (K_MEM_VIRT_OFFSET != 0),
	     "KERNEL_VM_BASE differs from the SRAM base only with HEXAGON_KERNEL_NON_IDENTITY_MAP");
/* The boot table maps the image in 4MB blocks at both addresses */
BUILD_ASSERT(IS_ALIGNED(K_MEM_VIRT_OFFSET, HEXAGON_MMU_L1_SIZE),
	     "KERNEL_VM_BASE must be 4MB-aligned to SRAM");
BUILD_ASSERT(!IS_ENABLED(CONFIG_HEXAGON_KERNEL_NON_IDENTITY_MAP) ||
		     (ROUND_UP(DT_CHOSEN_SRAM_ADDR + DT_CHOSEN_SRAM_SIZE, HEXAGON_MMU_L1_SIZE) <=
		      CONFIG_KERNEL_VM_BASE) ||
		     (ROUND_DOWN(DT_CHOSEN_SRAM_ADDR, HEXAGON_MMU_L1_SIZE) >=
		      CONFIG_KERNEL_VM_BASE + CONFIG_KERNEL_VM_SIZE),
	     "SRAM overlaps KERNEL_VM");

uint32_t hexagon_kernel_l1[HEXAGON_MMU_PT_ENTRIES] __aligned(HEXAGON_MMU_PT_SIZE);

static uint32_t hexagon_kernel_vm_l2[HEXAGON_KERNEL_VM_L2_TABLES][HEXAGON_MMU_PT_ENTRIES]
	__aligned(HEXAGON_MMU_PT_SIZE);

static uint32_t *hexagon_kernel_l2_entry(uintptr_t va)
{
	return &hexagon_kernel_vm_l2[hexagon_kernel_vm_l2_index(va)][hexagon_l2_index(va)];
}

/* Map image pages [start, end), keeping pages already mapped by an earlier region */
static void hexagon_kernel_map_pages(uintptr_t start, uintptr_t end, uint32_t perms)
{
	for (uintptr_t va = ROUND_DOWN(start, CONFIG_MMU_PAGE_SIZE); va < end;
	     va += CONFIG_MMU_PAGE_SIZE) {
		uint32_t *pte = hexagon_kernel_l2_entry(va);

		if (*pte == 0U) {
			*pte = hexagon_pte_encode(K_MEM_PHYS_ADDR(va), perms, __HEXAGON_C_WB_L2);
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
	uintptr_t ram_end = (uintptr_t)_image_ram_end;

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

	if (hexagon_page_table_newmap(hexagon_kernel_l1, VM_TLB_INVALIDATE_TRUE) != 0) {
		k_panic();
	}

	return 0;
}

SYS_INIT(hexagon_kernel_map_init, EARLY, 0);

/* Write PTEs over KERNEL_VM, the PPN advancing per page unless first_pte is 0 */
static void hexagon_kernel_ptes_write(uintptr_t va, size_t size, uint32_t first_pte)
{
	bool changed = false;

	__ASSERT(IS_ALIGNED(va, CONFIG_MMU_PAGE_SIZE) && IS_ALIGNED(size, CONFIG_MMU_PAGE_SIZE),
		 "unaligned range %#lx+%#zx", va, size);
	__ASSERT(size <= (HEXAGON_KERNEL_VM_END - va), "range %#lx+%#zx leaves KERNEL_VM", va,
		 size);

	for (size_t offset = 0U; offset < size; offset += CONFIG_MMU_PAGE_SIZE) {
		uint32_t *pte = hexagon_kernel_l2_entry(va + offset);

		changed = changed || (*pte != 0U);
		*pte = (first_pte == 0U) ? 0U : (first_pte + (uint32_t)offset);
	}

	if (IS_ENABLED(CONFIG_USERSPACE)) {
		hexagon_domains_sync(va, size);
	} else if (changed) {
		/* vmclrmap has no memory clobber */
		barrier_dmem_fence_full();
		(void)hexagon_vm_clrmap((void *)va, size);
	}
}

/* Outside KERNEL_VM only the console and HVM boot blocks exist, mapped 1:1 */
static bool hexagon_kernel_blocks_cover(uintptr_t va, size_t size)
{
	uint64_t end = (uint64_t)va + size;

#if DT_HAS_CHOSEN(zephyr_console)
	if ((va >= HVM_CONSOLE_MAP_BASE) &&
	    (end <= ((uint64_t)HVM_CONSOLE_MAP_BASE + HEXAGON_MMU_L1_SIZE))) {
		return true;
	}
#endif

	return (va >= CONFIG_HEXAGON_H2_KERNEL_BASE) && (end <= (uint64_t)HEXAGON_HVM_END);
}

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

int hexagon_kernel_map(uintptr_t va, uintptr_t pa, size_t size, uint32_t flags)
{
	__ASSERT(IS_ALIGNED(pa, CONFIG_MMU_PAGE_SIZE), "unaligned physical address %#lx", pa);

	if (!hexagon_in_kernel_vm(va)) {
		return ((va == pa) && hexagon_kernel_blocks_cover(va, size)) ? 0 : -EINVAL;
	}

	hexagon_kernel_ptes_write(va, size,
				  hexagon_pte_encode(pa, hexagon_pte_perms_from_flags(flags),
						     hexagon_cache_attr_from_flags(flags)));

	return 0;
}

int hexagon_kernel_unmap(uintptr_t va, size_t size)
{
	if (!hexagon_in_kernel_vm(va)) {
		return hexagon_kernel_blocks_cover(va, size) ? 0 : -EINVAL;
	}

	hexagon_kernel_ptes_write(va, size, 0U);

	return 0;
}

int hexagon_kernel_phys_get(uintptr_t va, uintptr_t *pa)
{
	uint32_t pte = hexagon_kernel_pte_get(va);
	uintptr_t offset_mask =
		hexagon_in_kernel_vm(va) ? (CONFIG_MMU_PAGE_SIZE - 1U) : (HEXAGON_MMU_L1_SIZE - 1U);

	if (pte == 0U) {
		return -EFAULT;
	}

	if (pa != NULL) {
		*pa = ((uintptr_t)pte & ~offset_mask) | (va & offset_mask);
	}

	return 0;
}
