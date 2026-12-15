/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Hexagon translation backend: HVM page tables
 *
 * Replaces the boot table, which is RWX over the image, with a
 * VM_TRANS_TYPE_TABLE map that enforces W^X on the kernel image:
 *
 *                     U   R   W   X   Granule
 *   Text              1   1   0   1   4KB
 *   Rodata            1   1   0   0   4KB
 *   Image RAM         0   1   1   0   4KB
 *   Console device    0   1   1   0   4MB
 *   HVM kernel image  0   1   1   1   4MB
 *
 * Guest mode enforces R/W/X and ignores U, user mode also needs U.
 * The rest of KERNEL_VM is left to hexagon_kernel_map(), which also maps
 * devices 1:1 outside it with HEXAGON_MMU_DEVICE_MAP_DIRECT.
 *
 * Each memory domain gets a copy of this L1 table. Its KERNEL_VM slots
 * share the kernel's L2 tables until a partition or user stack needs a
 * private copy.
 *
 * With MEM_DOMAIN_ISOLATED_STACKS a domain table maps only the stack of
 * the thread last switched in, otherwise the stacks of all its user
 * threads. HVM keys ASIDs on the table, so vmclrmap() on any CPU drops a
 * table's translations on all of them.
 */

#include <zephyr/kernel.h>
#include <zephyr/devicetree.h>
#include <zephyr/init.h>
#include <zephyr/kernel/mm.h>
#include <zephyr/kernel/mm/demand_paging.h>
#include <zephyr/linker/linker-defs.h>
#include <zephyr/arch/hexagon/mmu.h>
#include <kernel_internal.h>
#include <mmu.h>
#include <hexagon_vm.h>
#include <hexagon_mmu.h>
#include <hexagon_page_table.h>

#define HEXAGON_HVM_BASE ((uintptr_t)CONFIG_HEXAGON_H2_KERNEL_BASE)
#define HEXAGON_HVM_SIZE ((size_t)CONFIG_HEXAGON_H2_KERNEL_SIZE)

/* [base, base + size) and [CONFIG_KERNEL_VM_BASE, ...) do not overlap */
#define HEXAGON_OUTSIDE_KERNEL_VM(base, size)                                                      \
	(((uint64_t)(base) + (size) <= CONFIG_KERNEL_VM_BASE) ||                                   \
	 ((uint64_t)(base) >= (uint64_t)CONFIG_KERNEL_VM_BASE + CONFIG_KERNEL_VM_SIZE))

BUILD_ASSERT(BIT(HEXAGON_MMU_PAGE_SHIFT) == CONFIG_MMU_PAGE_SIZE, "HVM page tables use 4KB pages");
BUILD_ASSERT(IS_ALIGNED(CONFIG_KERNEL_VM_BASE, HEXAGON_MMU_L1_SIZE) &&
	     IS_ALIGNED(CONFIG_KERNEL_VM_SIZE, HEXAGON_MMU_L1_SIZE),
	     "KERNEL_VM must be 4MB-aligned");
BUILD_ASSERT((uint64_t)CONFIG_KERNEL_VM_BASE + CONFIG_KERNEL_VM_SIZE <= BIT64(32),
	     "KERNEL_VM must end within the 32-bit address space");
BUILD_ASSERT(IS_ALIGNED(CONFIG_HEXAGON_H2_KERNEL_BASE, HEXAGON_MMU_L1_SIZE) &&
	     IS_ALIGNED(CONFIG_HEXAGON_H2_KERNEL_SIZE, HEXAGON_MMU_L1_SIZE),
	     "HVM kernel window must be 4MB-aligned");
BUILD_ASSERT((uint64_t)CONFIG_HEXAGON_H2_KERNEL_BASE + CONFIG_HEXAGON_H2_KERNEL_SIZE <= BIT64(32),
	     "HVM kernel window must end within the 32-bit address space");
BUILD_ASSERT(HEXAGON_OUTSIDE_KERNEL_VM(CONFIG_HEXAGON_H2_KERNEL_BASE,
				       CONFIG_HEXAGON_H2_KERNEL_SIZE),
	     "HVM kernel window overlaps KERNEL_VM");
#if DT_NODE_EXISTS(DT_NODELABEL(hvm_kernel))
/* The boot table maps the devicetree node, this table the Kconfig window */
BUILD_ASSERT((CONFIG_HEXAGON_H2_KERNEL_BASE == DT_REG_ADDR(DT_NODELABEL(hvm_kernel))) &&
	     (CONFIG_HEXAGON_H2_KERNEL_SIZE == DT_REG_SIZE(DT_NODELABEL(hvm_kernel))),
	     "HEXAGON_H2_KERNEL_BASE/SIZE differ from the hvm_kernel devicetree node");
#endif
#if DT_HAS_CHOSEN(zephyr_console)
BUILD_ASSERT(HEXAGON_OUTSIDE_KERNEL_VM(HEXAGON_CONSOLE_BLOCK_BASE, HEXAGON_MMU_L1_SIZE),
	     "console 4MB block overlaps KERNEL_VM");
#endif
BUILD_ASSERT(IS_ENABLED(CONFIG_HEXAGON_KERNEL_NON_IDENTITY_MAP) == (K_MEM_VIRT_OFFSET != 0),
	     "KERNEL_VM_BASE differs from the SRAM base only with HEXAGON_KERNEL_NON_IDENTITY_MAP");
/* The boot table maps the image in 4MB blocks at both addresses */
BUILD_ASSERT(IS_ALIGNED(K_MEM_VIRT_OFFSET, HEXAGON_MMU_L1_SIZE),
	     "KERNEL_VM_BASE must be 4MB-aligned to SRAM");
/* 4MB blocks of the boot table holding SRAM */
#define HEXAGON_SRAM_BLOCKS_BASE ROUND_DOWN(DT_CHOSEN_SRAM_ADDR, HEXAGON_MMU_L1_SIZE)
#define HEXAGON_SRAM_BLOCKS_END                                                                    \
	ROUND_UP(DT_CHOSEN_SRAM_ADDR + DT_CHOSEN_SRAM_SIZE, HEXAGON_MMU_L1_SIZE)
BUILD_ASSERT(!IS_ENABLED(CONFIG_HEXAGON_KERNEL_NON_IDENTITY_MAP) ||
		     HEXAGON_OUTSIDE_KERNEL_VM(HEXAGON_SRAM_BLOCKS_BASE,
					       HEXAGON_SRAM_BLOCKS_END - HEXAGON_SRAM_BLOCKS_BASE),
	     "SRAM overlaps KERNEL_VM");

/* Installed while no memory domain's table is */
static uint32_t hexagon_kernel_l1[HEXAGON_MMU_L1_ENTRIES] __aligned(HEXAGON_MMU_L1_TABLE_SIZE);

static hexagon_kernel_vm_l2_t hexagon_kernel_vm_l2 __aligned(HEXAGON_MMU_L2_TABLE_SIZE);

/* Updated under the pool locks */
static struct hexagon_mmu_table_stats hexagon_stats __unused;

#ifdef CONFIG_HEXAGON_MMU_TABLE_STATS
void hexagon_mmu_table_stats_get(struct hexagon_mmu_table_stats *stats)
{
	*stats = hexagon_stats;
}
#endif

/* Map image pages [start, end), keeping pages already mapped by an earlier region */
static void hexagon_kernel_map_pages(uintptr_t start, uintptr_t end, uint32_t perms,
				     uint32_t cache_attr)
{
	for (uintptr_t va = ROUND_DOWN(start, CONFIG_MMU_PAGE_SIZE); va < end;
	     va += CONFIG_MMU_PAGE_SIZE) {
		uint32_t *pte = hexagon_kernel_vm_pte(hexagon_kernel_vm_l2, va);

		if (*pte == 0U) {
			*pte = hexagon_pte_encode(K_MEM_PHYS_ADDR(va), perms, cache_attr);
		}
	}
}

/* EARLY: memory domains copy this table from PRE_KERNEL_1 on */
static int hexagon_kernel_map_init(void)
{
	for (uint32_t i = 0U; i < HEXAGON_MMU_L1_ENTRIES; i++) {
		hexagon_kernel_l1[i] = HVM_PDE_S_INVALID;
	}
	hexagon_kernel_vm_link(hexagon_kernel_l1, hexagon_kernel_vm_l2);

	hexagon_kernel_map_pages((uintptr_t)__rom_region_start, (uintptr_t)__text_region_end,
				 __HVM_PTE_R | __HVM_PTE_X | __HVM_PTE_U, __HEXAGON_C_WB_L2);
	hexagon_kernel_map_pages((uintptr_t)__rodata_region_start, (uintptr_t)__rodata_region_end,
				 __HVM_PTE_R | __HVM_PTE_U, __HEXAGON_C_WB_L2);
#ifdef CONFIG_NOCACHE_MEMORY
	hexagon_kernel_map_pages((uintptr_t)_nocache_ram_start, (uintptr_t)_nocache_ram_end,
				 __HVM_PTE_R | __HVM_PTE_W, __HEXAGON_C_UNC);
#endif
	hexagon_kernel_map_pages((uintptr_t)_image_ram_start, (uintptr_t)_image_ram_end,
				 __HVM_PTE_R | __HVM_PTE_W, __HEXAGON_C_WB_L2);

#if DT_HAS_CHOSEN(zephyr_console)
	hexagon_kernel_l1[hexagon_l1_index(HEXAGON_CONSOLE_BLOCK_BASE)] = HEXAGON_BLOCK_PDE(
		HEXAGON_CONSOLE_BLOCK_BASE, HEXAGON_CONSOLE_BLOCK_PERMS, __HEXAGON_C_DEV);
#endif

	for (uint32_t i = 0U; i < (HEXAGON_HVM_SIZE >> HEXAGON_MMU_L1_SHIFT); i++) {
		uintptr_t base = HEXAGON_HVM_BASE + (i * HEXAGON_MMU_L1_SIZE);

		hexagon_kernel_l1[hexagon_l1_index(base)] =
			HEXAGON_BLOCK_PDE(base, HEXAGON_HVM_BLOCK_PERMS, __HEXAGON_C_WB_L2);
	}

	if (hexagon_page_table_newmap(hexagon_kernel_l1, VM_TLB_INVALIDATE_TRUE) != 0) {
		k_panic();
	}

#ifdef CONFIG_NOCACHE_MEMORY
	/* Not in .bss, so the reset handler skips it */
	(void)memset(_nocache_noload_ram_start, 0, (size_t)_nocache_noload_ram_size);
#endif

	return 0;
}

SYS_INIT(hexagon_kernel_map_init, EARLY, 0);

/* Frames of [start, start + size) in zephyr,sram are never mapped by the kernel */
static void hexagon_frames_reserve(uint64_t start, uint64_t size)
{
	uint64_t end = MIN(start + size, (uint64_t)K_MEM_PHYS_RAM_END);

	for (uint64_t pa = ROUND_DOWN(MAX(start, (uint64_t)K_MEM_PHYS_RAM_START),
				      CONFIG_MMU_PAGE_SIZE);
	     pa < end; pa += CONFIG_MMU_PAGE_SIZE) {
		k_mem_page_frame_set(k_mem_phys_to_page_frame((uintptr_t)pa),
				     K_MEM_PAGE_FRAME_RESERVED);
	}
}

#define HEXAGON_FRAMES_RESERVE(node)                                                               \
	COND_CODE_1(DT_NODE_HAS_PROP(node, reg),                                                   \
		    (hexagon_frames_reserve(DT_REG_ADDR(node), DT_REG_SIZE(node));), ())

/* Reserve the frames of the reserved-memory nodes */
void arch_reserved_pages_update(void)
{
#if DT_NODE_EXISTS(DT_PATH(reserved_memory))
	DT_FOREACH_CHILD_STATUS_OKAY(DT_PATH(reserved_memory), HEXAGON_FRAMES_RESERVE)
#endif
}

#ifdef CONFIG_USERSPACE

static void hexagon_stat_claim(uint32_t *used, uint32_t *peak)
{
	if (IS_ENABLED(CONFIG_HEXAGON_MMU_TABLE_STATS)) {
		(*used)++;
		*peak = MAX(*peak, *used);
	}
}

static void hexagon_stat_release(uint32_t *used)
{
	if (IS_ENABLED(CONFIG_HEXAGON_MMU_TABLE_STATS)) {
		(*used)--;
	}
}

BUILD_ASSERT(!IS_ENABLED(CONFIG_SMP) || !IS_ENABLED(CONFIG_MEM_DOMAIN_ISOLATED_STACKS),
	     "one stack per domain table cannot serve threads on several CPUs");

struct hexagon_mmu_cpu {
	/* Domain whose table is installed, NULL for hexagon_kernel_l1 */
	struct k_mem_domain *installed;
};

static struct hexagon_mmu_cpu hexagon_mmu_cpus[CONFIG_MP_MAX_NUM_CPUS];

/* hexagon_kernel_l1 lost translations while installed nowhere */
static bool hexagon_kernel_l1_stale;

/* CPUs asked to drop a domain table being released */
static atomic_t hexagon_evict_req;

static struct hexagon_domain_table hexagon_domain_tables[CONFIG_HEXAGON_MAX_MEM_DOMAINS]
	__aligned(HEXAGON_MMU_L1_TABLE_SIZE);

/* Domain using each table, NULL if free */
static struct k_mem_domain *hexagon_domain_table_owner[CONFIG_HEXAGON_MAX_MEM_DOMAINS];

/* Private KERNEL_VM L2 tables of domains, released by domain deinit */
static uint32_t hexagon_domain_l2[CONFIG_HEXAGON_MMU_DOMAIN_L2_TABLES][HEXAGON_MMU_L2_ENTRIES]
	__aligned(HEXAGON_MMU_L2_TABLE_SIZE);

/* Domain using each L2 table, NULL if free */
static struct k_mem_domain *hexagon_domain_l2_owner[CONFIG_HEXAGON_MMU_DOMAIN_L2_TABLES];

/* No partition, for hexagon_domain_pte_build() */
#define HEXAGON_NO_PARTITION ((uint32_t)CONFIG_MAX_DOMAIN_PARTITIONS)

static inline uint32_t hexagon_kernel_pte_get(uintptr_t va)
{
	return hexagon_table_pte_get(hexagon_kernel_l1, va);
}

/* Called with interrupts locked */
static struct hexagon_mmu_cpu *hexagon_mmu_cpu_get(void)
{
	return &hexagon_mmu_cpus[arch_curr_cpu()->id];
}

/* A table that lost translations while not installed flushes its ASID on install */
static void hexagon_table_install(uint32_t *l1, bool *stale)
{
	uint32_t flag = *stale ? VM_TLB_INVALIDATE_TRUE : VM_TLB_INVALIDATE_FALSE;

	if (hexagon_page_table_newmap(l1, flag) != 0) {
		k_panic();
	}
	*stale = false;
}

/* Called with interrupts locked */
static void hexagon_kernel_table_install(void)
{
	struct hexagon_mmu_cpu *cpu = hexagon_mmu_cpu_get();

	if (cpu->installed != NULL) {
		hexagon_table_install(hexagon_kernel_l1, &hexagon_kernel_l1_stale);
		cpu->installed = NULL;
	}
}

static uint32_t *hexagon_domain_l1(const struct k_mem_domain *domain)
{
	return (domain == NULL) ? hexagon_kernel_l1 : domain->arch.table->l1;
}

/* CPUs other than this one with the table of domain installed */
static uint32_t hexagon_installed_elsewhere(const struct k_mem_domain *domain)
{
	uint32_t self = arch_curr_cpu()->id;
	uint32_t mask = 0U;

	for (uint32_t i = 0U; i < arch_num_cpus(); i++) {
		if ((i != self) && (hexagon_mmu_cpus[i].installed == domain)) {
			mask |= BIT(i);
		}
	}

	return mask;
}

/*
 * Drop translations of [va, va + size) from the table of domain, NULL for
 * hexagon_kernel_l1: now if it is installed anywhere, else on its next install.
 */
static void hexagon_table_invalidate(const struct k_mem_domain *domain, bool *stale, uintptr_t va,
				     size_t size)
{
	struct hexagon_mmu_cpu *cpu = hexagon_mmu_cpu_get();

	if (cpu->installed == domain) {
		hexagon_tlb_flush(va, size);
	} else if (IS_ENABLED(CONFIG_SMP) && (hexagon_installed_elsewhere(domain) != 0U)) {
		/* Borrow the table's ASID to flush it */
		if (hexagon_page_table_newmap(hexagon_domain_l1(domain),
					      VM_TLB_INVALIDATE_FALSE) != 0) {
			k_panic();
		}
		hexagon_tlb_flush(va, size);
		if (hexagon_page_table_newmap(hexagon_domain_l1(cpu->installed),
					      VM_TLB_INVALIDATE_FALSE) != 0) {
			k_panic();
		}
	} else {
		*stale = true;
	}
}

void hexagon_mmu_evict_poll(void)
{
	atomic_val_t self = (atomic_val_t)BIT(arch_curr_cpu()->id);

	if ((atomic_get(&hexagon_evict_req) & self) != 0) {
		hexagon_kernel_table_install();
		(void)atomic_and(&hexagon_evict_req, ~self);
	}
}

/* Make the other CPUs leave the table of domain, which is being released */
static void hexagon_domain_evict(const struct k_mem_domain *domain)
{
#ifdef CONFIG_SMP
	atomic_val_t mask = (atomic_val_t)hexagon_installed_elsewhere(domain);

	if (mask == 0) {
		return;
	}

	/* They poll in the IPI and while spinning on z_mem_domain_lock */
	(void)atomic_or(&hexagon_evict_req, mask);
	arch_sched_directed_ipi((uint32_t)mask);
	while ((atomic_get(&hexagon_evict_req) & mask) != 0) {
		arch_spin_relax();
	}
#else
	ARG_UNUSED(domain);
#endif
}

static uint32_t hexagon_perms_to_pte(uint32_t perms)
{
	uint32_t pte = 0U;

	if ((perms & HEXAGON_MMU_PERM_R) != 0U) {
		pte |= __HVM_PTE_R;
	}
	if ((perms & HEXAGON_MMU_PERM_W) != 0U) {
		pte |= __HVM_PTE_W;
	}
	if ((perms & HEXAGON_MMU_PERM_X) != 0U) {
		pte |= __HVM_PTE_X;
	}
	if ((perms & HEXAGON_MMU_PERM_U) != 0U) {
		pte |= __HVM_PTE_U;
	}

	return pte;
}

static uint32_t hexagon_pte_to_perms(uint32_t pte)
{
	uint32_t perms = 0U;

	if ((pte & __HVM_PTE_R) != 0U) {
		perms |= HEXAGON_MMU_PERM_R;
	}
	if ((pte & __HVM_PTE_W) != 0U) {
		perms |= HEXAGON_MMU_PERM_W;
	}
	if ((pte & __HVM_PTE_X) != 0U) {
		perms |= HEXAGON_MMU_PERM_X;
	}
	if ((pte & __HVM_PTE_U) != 0U) {
		perms |= HEXAGON_MMU_PERM_U;
	}

	return perms;
}

static bool hexagon_stack_overlaps(const struct k_thread *thread, uintptr_t start, uintptr_t end)
{
	return (ROUND_DOWN(thread->stack_info.start, CONFIG_MMU_PAGE_SIZE) < end) &&
	       (ROUND_UP(thread->stack_info.start + thread->stack_info.size,
			 CONFIG_MMU_PAGE_SIZE) > start);
}

/* Whether a stack the domain table maps U covers part of [start, end) */
static bool hexagon_domain_stack_overlaps(struct k_mem_domain *domain,
					  const struct k_thread *owner, uintptr_t start,
					  uintptr_t end)
{
	struct k_thread *thread;

	if (IS_ENABLED(CONFIG_MEM_DOMAIN_ISOLATED_STACKS)) {
		return (owner != NULL) && hexagon_stack_overlaps(owner, start, end);
	}

	SYS_DLIST_FOR_EACH_CONTAINER(&domain->thread_mem_domain_list, thread,
				     mem_domain_info.thread_mem_domain_node) {
		if ((thread->arch.priv_level != 0U) && hexagon_stack_overlaps(thread, start, end)) {
			return true;
		}
	}

	return false;
}

/* Whether domain has a private L2 table for the KERNEL_VM slot of va */
static bool hexagon_domain_slot_is_private(const struct k_mem_domain *domain, uintptr_t va)
{
	uint32_t i = hexagon_l1_index(va);

	return hexagon_in_kernel_vm(va) && (domain->arch.table->l1[i] != hexagon_kernel_l1[i]);
}

/* Private L2 table of va's slot; a shared slot gets a copy if alloc, else NULL */
static uint32_t *hexagon_domain_l2_get(struct k_mem_domain *domain, uintptr_t va, bool alloc)
{
	uint32_t i = hexagon_l1_index(va);

	if (hexagon_domain_slot_is_private(domain, va)) {
		return hexagon_pde_to_l2(domain->arch.table->l1[i]);
	}

	for (uint32_t j = 0U; alloc && (j < CONFIG_HEXAGON_MMU_DOMAIN_L2_TABLES); j++) {
		if (hexagon_domain_l2_owner[j] == NULL) {
			hexagon_domain_l2_owner[j] = domain;
			hexagon_stat_claim(&hexagon_stats.domain_l2_tables,
					   &hexagon_stats.domain_l2_tables_peak);
			(void)memcpy(hexagon_domain_l2[j], hexagon_pde_to_l2(hexagon_kernel_l1[i]),
				     HEXAGON_MMU_L2_TABLE_SIZE);
			/* Copy must be visible before HVM walks it */
			barrier_dmem_fence_full();
			domain->arch.table->l1[i] = hexagon_l2_to_pde(hexagon_domain_l2[j]);
			return hexagon_domain_l2[j];
		}
	}

	return NULL;
}

/*
 * PTE of va while owner runs in user mode: a mapped stack, else a partition
 * other than skip_id, else the kernel's. Keeps the kernel frame and cache bits.
 */
static uint32_t hexagon_domain_pte_build(struct k_mem_domain *domain,
					 const struct k_thread *owner, uintptr_t va,
					 uint32_t skip_id)
{
	uint32_t pte = hexagon_kernel_pte_get(va);
	uint32_t remaining = (uint32_t)domain->num_partitions;

	if ((pte == 0U) || !hexagon_domain_slot_is_private(domain, va)) {
		return pte;
	}

	if (hexagon_domain_stack_overlaps(domain, owner, va, va + CONFIG_MMU_PAGE_SIZE)) {
		return hexagon_pte_perms_set(pte, __HVM_PTE_R | __HVM_PTE_W | __HVM_PTE_U);
	}

	for (uint32_t i = 0U; (remaining > 0U) && (i < CONFIG_MAX_DOMAIN_PARTITIONS); i++) {
		const struct k_mem_partition *part = &domain->partitions[i];

		if (part->size == 0U) {
			continue;
		}
		remaining--;
		if ((i != skip_id) && hexagon_partition_is_mappable(part) && (va >= part->start) &&
		    ((va - part->start) < part->size)) {
			return hexagon_pte_perms_set(
				pte, hexagon_perms_to_pte(hexagon_partition_perms(part->attr)));
		}
	}

	return pte;
}

/* Whether a partition other than skip_id or a mapped stack covers part of [start, end) */
static bool hexagon_domain_overlaps(struct k_mem_domain *domain, const struct k_thread *owner,
				    uintptr_t start, uintptr_t end, uint32_t skip_id)
{
	if (hexagon_domain_stack_overlaps(domain, owner, start, end)) {
		return true;
	}

	for (uint32_t i = 0U; i < CONFIG_MAX_DOMAIN_PARTITIONS; i++) {
		const struct k_mem_partition *part = &domain->partitions[i];

		if ((i != skip_id) && (part->size != 0U) && (part->start < end) &&
		    ((part->start + part->size) > start)) {
			return true;
		}
	}

	return false;
}

/*
 * Recompute domain's PTEs in the KERNEL_VM part of [start, start + size).
 * -ENOMEM if a slot needing a private L2 table could not get one.
 */
static int hexagon_domain_refresh(struct k_mem_domain *domain, uintptr_t start, size_t size,
				  uint32_t skip_id, bool kernel_flush)
{
	const struct k_thread *owner = domain->arch.stack_owner;
	uintptr_t va = MAX(ROUND_DOWN(start, CONFIG_MMU_PAGE_SIZE), HEXAGON_KERNEL_VM_START);
	uintptr_t end = MIN(ROUND_UP(start + size, CONFIG_MMU_PAGE_SIZE), HEXAGON_KERNEL_VM_END);
	uintptr_t flush_start = end;
	uintptr_t flush_end = 0U;
	int ret = 0;

	while (va < end) {
		uintptr_t slot_end =
			MIN(ROUND_DOWN(va, HEXAGON_MMU_L1_SIZE) + HEXAGON_MMU_L1_SIZE, end);
		bool overlaps = hexagon_domain_overlaps(domain, owner, va, slot_end, skip_id);
		uint32_t *l2 = hexagon_domain_l2_get(domain, va, overlaps);

		if (l2 == NULL) {
			if (overlaps) {
				ret = -ENOMEM;
			}
			if (kernel_flush) {
				flush_start = MIN(flush_start, va);
				flush_end = slot_end;
			}
			va = slot_end;
			continue;
		}

		for (; va < slot_end; va += CONFIG_MMU_PAGE_SIZE) {
			uint32_t *pte = &l2[hexagon_l2_index(va)];
			uint32_t old = *pte;

			*pte = overlaps ? hexagon_domain_pte_build(domain, owner, va, skip_id)
					: hexagon_kernel_pte_get(va);
			if ((old != 0U) && (old != *pte)) {
				flush_start = MIN(flush_start, va);
				flush_end = va + CONFIG_MMU_PAGE_SIZE;
			}
		}
	}

	if (flush_start < flush_end) {
		hexagon_table_invalidate(domain, &domain->arch.stale, flush_start,
					 flush_end - flush_start);
	}

	return ret;
}

static void hexagon_domain_refresh_stack(struct k_mem_domain *domain, const struct k_thread *thread)
{
	(void)hexagon_domain_refresh(domain, thread->stack_info.start, thread->stack_info.size,
				     HEXAGON_NO_PARTITION, false);
}

/*
 * Copy kernel PTE changes in [start, start + size) into the domains.
 * The range lies either in KERNEL_VM or entirely outside it.
 */
static void hexagon_kernel_ptes_changed(uintptr_t start, size_t size, bool flush)
{
	k_spinlock_key_t key = k_spin_lock(&z_mem_domain_lock);
	uint32_t first = hexagon_l1_index(start);
	uint32_t last = hexagon_l1_index(start + size - 1U);

	if (flush) {
		hexagon_table_invalidate(NULL, &hexagon_kernel_l1_stale, start, size);
	}

	for (uint32_t i = 0U; i < CONFIG_HEXAGON_MAX_MEM_DOMAINS; i++) {
		struct k_mem_domain *domain = hexagon_domain_table_owner[i];

		if (domain == NULL) {
			continue;
		}
		if (hexagon_in_kernel_vm(start)) {
			(void)hexagon_domain_refresh(domain, start, size, HEXAGON_NO_PARTITION,
						     flush);
			continue;
		}
		for (uint32_t j = first; j <= last; j++) {
			domain->arch.table->l1[j] = hexagon_kernel_l1[j];
		}
		if (flush) {
			hexagon_table_invalidate(domain, &domain->arch.stale, start, size);
		}
	}
	k_spin_unlock(&z_mem_domain_lock, key);
}

/* Table domain already owns, else a free one claimed for it */
static struct hexagon_domain_table *hexagon_domain_table_claim(struct k_mem_domain *domain)
{
	uint32_t slot = CONFIG_HEXAGON_MAX_MEM_DOMAINS;

	for (uint32_t i = 0U; i < CONFIG_HEXAGON_MAX_MEM_DOMAINS; i++) {
		const struct k_mem_domain *owner = hexagon_domain_table_owner[i];

		if (owner == domain) {
			return &hexagon_domain_tables[i];
		}
		if ((owner == NULL) && (slot == CONFIG_HEXAGON_MAX_MEM_DOMAINS)) {
			slot = i;
		}
	}

	if (slot == CONFIG_HEXAGON_MAX_MEM_DOMAINS) {
		return NULL;
	}
	hexagon_domain_table_owner[slot] = domain;
	hexagon_stat_claim(&hexagon_stats.domain_tables, &hexagon_stats.domain_tables_peak);

	return &hexagon_domain_tables[slot];
}

/* Only KERNEL_VM has per-domain L2 tables */
bool hexagon_mmu_region_supported(uintptr_t start, size_t size)
{
	return hexagon_range_within(start, size, HEXAGON_KERNEL_VM_START, HEXAGON_KERNEL_VM_SIZE);
}

int hexagon_mmu_domain_init(struct k_mem_domain *domain)
{
	struct arch_mem_domain *arch = &domain->arch;
	struct hexagon_domain_table *table;

	if (hexagon_mmu_cpu_get()->installed == domain) {
		hexagon_kernel_table_install();
	}

	table = hexagon_domain_table_claim(domain);
	if (table == NULL) {
		return -ENOMEM;
	}

	(void)memcpy(table->l1, hexagon_kernel_l1, sizeof(table->l1));
	arch->table = table;
	arch->stack_owner = NULL;
	/* HVM keys ASIDs on the table address, which may have been used before */
	arch->stale = true;

	return 0;
}

void hexagon_mmu_domain_deinit(struct k_mem_domain *domain)
{
	if (hexagon_mmu_cpu_get()->installed == domain) {
		hexagon_kernel_table_install();
	}
	hexagon_domain_evict(domain);
	for (uint32_t i = 0U; i < CONFIG_HEXAGON_MAX_MEM_DOMAINS; i++) {
		if (hexagon_domain_table_owner[i] == domain) {
			hexagon_domain_table_owner[i] = NULL;
			hexagon_stat_release(&hexagon_stats.domain_tables);
		}
	}
	for (uint32_t i = 0U; i < CONFIG_HEXAGON_MMU_DOMAIN_L2_TABLES; i++) {
		if (hexagon_domain_l2_owner[i] == domain) {
			hexagon_domain_l2_owner[i] = NULL;
			hexagon_stat_release(&hexagon_stats.domain_l2_tables);
		}
	}
}

int hexagon_mmu_partition_add(struct k_mem_domain *domain, uint32_t partition_id)
{
	const struct k_mem_partition *part = &domain->partitions[partition_id];

	return hexagon_domain_refresh(domain, part->start, part->size, HEXAGON_NO_PARTITION, false);
}

void hexagon_mmu_partition_remove(struct k_mem_domain *domain, uint32_t partition_id)
{
	const struct k_mem_partition *part = &domain->partitions[partition_id];

	if (hexagon_partition_is_mappable(part)) {
		(void)hexagon_domain_refresh(domain, part->start, part->size, partition_id,
					     false);
	}
}

/* Claim the stack's L2 tables now so hexagon_mmu_switch() never allocates */
int hexagon_mmu_thread_add(struct k_thread *thread)
{
	struct k_mem_domain *domain = thread->mem_domain_info.mem_domain;
	uintptr_t end = thread->stack_info.start + thread->stack_info.size;

	for (uintptr_t va = ROUND_DOWN(thread->stack_info.start, HEXAGON_MMU_L1_SIZE); va < end;
	     va += HEXAGON_MMU_L1_SIZE) {
		if (hexagon_in_kernel_vm(va) && (hexagon_domain_l2_get(domain, va, true) == NULL)) {
			return -ENOMEM;
		}
	}

	if (!IS_ENABLED(CONFIG_MEM_DOMAIN_ISOLATED_STACKS)) {
		hexagon_domain_refresh_stack(domain, thread);
	}

	return 0;
}

/* thread->mem_domain_info.mem_domain still names the domain it leaves */
void hexagon_mmu_thread_remove(struct k_thread *thread)
{
	struct k_mem_domain *domain = thread->mem_domain_info.mem_domain;

	if (domain == NULL) {
		return;
	}

	if (!IS_ENABLED(CONFIG_MEM_DOMAIN_ISOLATED_STACKS)) {
		hexagon_domain_refresh_stack(domain, thread);
	} else if (domain->arch.stack_owner == thread) {
		domain->arch.stack_owner = NULL;
		hexagon_domain_refresh_stack(domain, thread);
	} else {
		/* Not mapped */
	}

#ifdef CONFIG_SMP
	/* Switch it to its new domain now, its stack is gone from this one */
	for (uint32_t i = 0U; i < arch_num_cpus(); i++) {
		if ((i != arch_curr_cpu()->id) && (_kernel.cpus[i].current == thread)) {
			arch_sched_directed_ipi(BIT(i));
		}
	}
#endif
}

/*
 * Threads of one domain share its table. Only the stack of the one in
 * user mode is mapped U=1, so switching between them moves that mapping.
 */
void hexagon_mmu_switch(struct k_thread *thread)
{
	struct hexagon_mmu_cpu *cpu = hexagon_mmu_cpu_get();
	struct k_mem_domain *domain;
	struct k_thread *old_owner;
	k_spinlock_key_t key;

	if (thread == NULL) {
		if (cpu->installed != NULL) {
			key = k_spin_lock(&z_mem_domain_lock);
			hexagon_kernel_table_install();
			k_spin_unlock(&z_mem_domain_lock, key);
		}
		return;
	}

	domain = thread->mem_domain_info.mem_domain;
	if ((cpu->installed == domain) && (!IS_ENABLED(CONFIG_MEM_DOMAIN_ISOLATED_STACKS) ||
					   (domain->arch.stack_owner == thread))) {
		return;
	}

	key = k_spin_lock(&z_mem_domain_lock);
	if (cpu->installed != domain) {
		hexagon_table_install(domain->arch.table->l1, &domain->arch.stale);
		cpu->installed = domain;
	}

	old_owner = domain->arch.stack_owner;
	if (IS_ENABLED(CONFIG_MEM_DOMAIN_ISOLATED_STACKS) && (old_owner != thread)) {
		domain->arch.stack_owner = thread;
		if (old_owner != NULL) {
			hexagon_domain_refresh_stack(domain, old_owner);
		}
		hexagon_domain_refresh_stack(domain, thread);
	}
	k_spin_unlock(&z_mem_domain_lock, key);
}

/*
 * The domain table holds the translation of thread once it maps its
 * stack, otherwise build what the table will hold when thread runs.
 */
uint32_t hexagon_mmu_user_perms(const struct k_thread *thread, uintptr_t va, uintptr_t *end)
{
	struct k_mem_domain *domain = thread->mem_domain_info.mem_domain;
	uint32_t pte;

	*end = ROUND_DOWN(va, CONFIG_MMU_PAGE_SIZE) + CONFIG_MMU_PAGE_SIZE;

	if (!IS_ENABLED(CONFIG_MEM_DOMAIN_ISOLATED_STACKS) || (domain->arch.stack_owner == thread)) {
		pte = hexagon_table_pte_get(domain->arch.table->l1, va);
	} else {
		pte = hexagon_domain_pte_build(domain, thread, va, HEXAGON_NO_PARTITION);
	}

	return (pte == 0U) ? 0U : hexagon_pte_to_perms(hexagon_pte_full(pte));
}

/* Fault from user mode taken before this CPU switched to the thread's new domain */
bool hexagon_mmu_fault_is_stale(void)
{
	k_spinlock_key_t key = k_spin_lock(&z_mem_domain_lock);
	bool stale = hexagon_mmu_cpu_get()->installed != _current->mem_domain_info.mem_domain;

	k_spin_unlock(&z_mem_domain_lock, key);

	return stale;
}

#else

static void hexagon_kernel_ptes_changed(uintptr_t start, size_t size, bool flush)
{
	if (flush) {
		hexagon_tlb_flush(start, size);
	}
}

#endif /* CONFIG_USERSPACE */

/* Write PTEs over KERNEL_VM, the PPN advancing per page unless first_pte is 0 */
static void hexagon_kernel_ptes_write(uintptr_t va, size_t size, uint32_t first_pte)
{
	bool changed = false;

	__ASSERT(IS_ALIGNED(va, CONFIG_MMU_PAGE_SIZE) && IS_ALIGNED(size, CONFIG_MMU_PAGE_SIZE),
		 "unaligned range %#lx+%#zx", va, size);
	__ASSERT(hexagon_range_within(va, size, HEXAGON_KERNEL_VM_START, HEXAGON_KERNEL_VM_SIZE),
		 "range %#lx+%#zx leaves KERNEL_VM", va, size);

	for (size_t offset = 0U; offset < size; offset += CONFIG_MMU_PAGE_SIZE) {
		uint32_t *pte = hexagon_kernel_vm_pte(hexagon_kernel_vm_l2, va + offset);

		changed = changed || (*pte != 0U);
		*pte = (first_pte == 0U) ? 0U : (first_pte + (uint32_t)offset);
	}

	/* HVM caches no misses, but private domain L2 tables need new PTEs */
	hexagon_kernel_ptes_changed(va, size, changed);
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

#ifdef CONFIG_HEXAGON_MMU_DEVICE_MAP_DIRECT

/* Permission and cache bits of a PTE or block PDE */
#define HEXAGON_PTE_ATTR_MASK (HEXAGON_PTE_PERM_MASK | (HVM_PTE_C_MASK << HVM_PTE_C_SHIFT))

#define HEXAGON_DEVICE_PAGE_SIZE     BIT(CONFIG_HEXAGON_MMU_DEVICE_PAGE_SHIFT)
/* L2 size code of device tables */
#define HEXAGON_DEVICE_PDE_S                                                                       \
	((CONFIG_HEXAGON_MMU_DEVICE_PAGE_SHIFT - HEXAGON_MMU_PAGE_SHIFT) / 2U)
#define HEXAGON_DEVICE_L2_ENTRIES    HEXAGON_L2_ENTRIES(HEXAGON_DEVICE_PDE_S)
#define HEXAGON_DEVICE_L2_TABLE_SIZE (HEXAGON_DEVICE_L2_ENTRIES * sizeof(uint32_t))

BUILD_ASSERT(HEXAGON_L2_PAGE_SHIFT(HEXAGON_DEVICE_PDE_S) == CONFIG_HEXAGON_MMU_DEVICE_PAGE_SHIFT,
	     "device page size has no L2 size code");

#if CONFIG_HEXAGON_MMU_DEVICE_L2_TABLES > 0
static uint32_t hexagon_device_l2[CONFIG_HEXAGON_MMU_DEVICE_L2_TABLES][HEXAGON_DEVICE_L2_ENTRIES]
	__aligned(HEXAGON_DEVICE_L2_TABLE_SIZE);
#endif
static uint32_t hexagon_device_l2_used;

/* A free device L2 table, NULL once all are used */
static uint32_t *hexagon_device_l2_alloc(void)
{
#if CONFIG_HEXAGON_MMU_DEVICE_L2_TABLES > 0
	if (hexagon_device_l2_used < CONFIG_HEXAGON_MMU_DEVICE_L2_TABLES) {
		hexagon_device_l2_used++;
		if (IS_ENABLED(CONFIG_HEXAGON_MMU_TABLE_STATS)) {
			hexagon_stats.device_l2_tables = hexagon_device_l2_used;
		}
		return hexagon_device_l2[hexagon_device_l2_used - 1U];
	}
#endif
	return NULL;
}

/* Whether addr's device page is partly covered by [va, end) and mapped with other attrs */
static bool hexagon_device_page_conflicts(const uint32_t *l2, uint32_t pde, uint64_t addr,
					  uintptr_t va, uint64_t end, uint32_t attrs)
{
	uint64_t page = ROUND_DOWN(addr, HEXAGON_DEVICE_PAGE_SIZE);
	uint32_t pte = l2[hexagon_pde_l2_index(pde, (uintptr_t)page)];

	return ((page < va) || ((page + HEXAGON_DEVICE_PAGE_SIZE) > end)) && (pte != 0U) &&
	       ((pte & HEXAGON_PTE_ATTR_MASK) != attrs);
}

/*
 * Checked first so a failed call maps nothing. Without
 * HEXAGON_MMU_DEVICE_BLOCK_FALLBACK, partly covered free slots need L2 tables.
 */
static int hexagon_device_map_check(uintptr_t va, uint64_t end, uint32_t attrs)
{
	uint32_t needed = 0U;

	for (uint64_t slot = ROUND_DOWN(va, HEXAGON_MMU_L1_SIZE); slot < end;
	     slot += HEXAGON_MMU_L1_SIZE) {
		uint32_t pde = hexagon_kernel_l1[hexagon_l1_index((uintptr_t)slot)];
		const uint32_t *l2 = hexagon_pde_to_l2(pde);
		uint64_t slot_end = MIN(slot + HEXAGON_MMU_L1_SIZE, end);

		if (pde == HVM_PDE_S_INVALID) {
			if ((slot < va) || ((slot + HEXAGON_MMU_L1_SIZE) > end)) {
				needed++;
			}
		} else if (l2 == NULL) {
			if ((pde & HEXAGON_PTE_ATTR_MASK) != attrs) {
				return -ENOTSUP;
			}
		} else if (hexagon_device_page_conflicts(l2, pde, MAX(slot, va), va, end, attrs) ||
			   hexagon_device_page_conflicts(l2, pde, slot_end - 1U, va, end, attrs)) {
			return -ENOTSUP;
		}
	}

	if (!IS_ENABLED(CONFIG_HEXAGON_MMU_DEVICE_BLOCK_FALLBACK) &&
	    (needed > (CONFIG_HEXAGON_MMU_DEVICE_L2_TABLES - hexagon_device_l2_used))) {
		return -ENOMEM;
	}

	return 0;
}

/*
 * Map [va, va + size) 1:1 outside KERNEL_VM. Fully covered free slots get
 * a 4MB block, others a device L2 table, or a block once none is left.
 */
static int hexagon_device_map(uintptr_t va, size_t size, uint32_t perms, uint32_t cache_attr)
{
	uint64_t end = (uint64_t)va + size;
	int ret;

	if (end > BIT64(32)) {
		return -EINVAL;
	}
	ret = hexagon_device_map_check(va, end, hexagon_pte_encode(0U, perms, cache_attr));
	if (ret != 0) {
		return ret;
	}

	for (uint64_t slot = ROUND_DOWN(va, HEXAGON_MMU_L1_SIZE); slot < end;
	     slot += HEXAGON_MMU_L1_SIZE) {
		uint32_t *pde = &hexagon_kernel_l1[hexagon_l1_index((uintptr_t)slot)];
		uint32_t *l2 = hexagon_pde_to_l2(*pde);
		uint64_t page = MAX(slot, (uint64_t)va);
		uint64_t slot_end = MIN(slot + HEXAGON_MMU_L1_SIZE, end);

		if (*pde == HVM_PDE_S_INVALID) {
			bool whole = (page == slot) && (slot_end == (slot + HEXAGON_MMU_L1_SIZE));

			l2 = whole ? NULL : hexagon_device_l2_alloc();
			if (!whole && (l2 == NULL) && IS_ENABLED(CONFIG_HEXAGON_MMU_TABLE_STATS)) {
				hexagon_stats.device_fallback_blocks++;
			}
			*pde = (l2 == NULL) ? HEXAGON_BLOCK_PDE((uint32_t)slot, perms, cache_attr)
					    : hexagon_l2_to_pde_sized(l2, HEXAGON_DEVICE_PDE_S);
		}
		for (page = ROUND_DOWN(page, HEXAGON_DEVICE_PAGE_SIZE);
		     (l2 != NULL) && (page < slot_end); page += HEXAGON_DEVICE_PAGE_SIZE) {
			l2[hexagon_pde_l2_index(*pde, (uintptr_t)page)] =
				hexagon_pte_encode((uintptr_t)page, perms, cache_attr);
		}
	}

	hexagon_kernel_ptes_changed(va, size, true);

	return 0;
}

/* Clear device pages fully inside [va, va + size); blocks stay mapped */
static int hexagon_device_unmap(uintptr_t va, size_t size)
{
	uint64_t end = (uint64_t)va + size;

	if (end > BIT64(32)) {
		return -EINVAL;
	}
	for (uint64_t slot = ROUND_DOWN(va, HEXAGON_MMU_L1_SIZE); slot < end;
	     slot += HEXAGON_MMU_L1_SIZE) {
		if (hexagon_kernel_l1[hexagon_l1_index((uintptr_t)slot)] == HVM_PDE_S_INVALID) {
			return -EINVAL;
		}
	}

	for (uint64_t page = ROUND_UP(va, HEXAGON_DEVICE_PAGE_SIZE);
	     (page + HEXAGON_DEVICE_PAGE_SIZE) <= end; page += HEXAGON_DEVICE_PAGE_SIZE) {
		uint32_t pde = hexagon_kernel_l1[hexagon_l1_index((uintptr_t)page)];
		uint32_t *l2 = hexagon_pde_to_l2(pde);

		if (l2 != NULL) {
			l2[hexagon_pde_l2_index(pde, (uintptr_t)page)] = 0U;
		}
	}

	hexagon_kernel_ptes_changed(va, size, true);

	return 0;
}

#endif /* CONFIG_HEXAGON_MMU_DEVICE_MAP_DIRECT */

/*
 * Any frame in KERNEL_VM, only 1:1 device mappings outside it with
 * HEXAGON_MMU_DEVICE_MAP_DIRECT. Alignment and range are only asserted.
 */
int hexagon_kernel_map(uintptr_t va, uintptr_t pa, size_t size, uint32_t flags)
{
	uint32_t perms = hexagon_pte_perms_from_flags(flags);
	uint32_t cache_attr = hexagon_cache_attr_from_flags(flags);

	__ASSERT(IS_ALIGNED(pa, CONFIG_MMU_PAGE_SIZE), "unaligned physical address %#lx", pa);

	if (!hexagon_in_kernel_vm(va)) {
#ifdef CONFIG_HEXAGON_MMU_DEVICE_MAP_DIRECT
		if ((va == pa) && HEXAGON_OUTSIDE_KERNEL_VM(va, size)) {
			return hexagon_device_map(va, size, perms, cache_attr);
		}
#endif
		return -EINVAL;
	}

	if (IS_ENABLED(CONFIG_DEMAND_PAGING) && ((flags & K_MEM_MAP_UNPAGED) != 0U)) {
		/* pa is a backing store location */
		uint32_t pte = hexagon_pte_encode(0U, perms, cache_attr);

		hexagon_kernel_ptes_write(va, size, hexagon_pte_paged_out(pte, pa));
		return 0;
	}

	hexagon_kernel_ptes_write(va, size, hexagon_pte_encode(pa, perms, cache_attr));

	return 0;
}

int hexagon_kernel_unmap(uintptr_t va, size_t size)
{
	if (!hexagon_in_kernel_vm(va)) {
#ifdef CONFIG_HEXAGON_MMU_DEVICE_MAP_DIRECT
		if (HEXAGON_OUTSIDE_KERNEL_VM(va, size)) {
			return hexagon_device_unmap(va, size);
		}
#endif
		return -EINVAL;
	}

	hexagon_kernel_ptes_write(va, size, 0U);

	return 0;
}

int hexagon_kernel_phys_get(uintptr_t va, uintptr_t *pa)
{
	uint32_t pde = hexagon_kernel_l1[hexagon_l1_index(va)];
	uint32_t pte = hexagon_table_pte_get(hexagon_kernel_l1, va);
	uintptr_t offset_mask = hexagon_pde_page_size(pde) - 1U;

	if ((pte == 0U) || hexagon_pte_is_paged_out(pte)) {
		return -EFAULT;
	}

	if (pa != NULL) {
		*pa = ((uintptr_t)pte & ~offset_mask) | (va & offset_mask);
	}

	return 0;
}

#ifdef CONFIG_DEMAND_PAGING

/* Serializes dirtying a page with its eviction, defined in kernel/mmu.c */
extern struct k_spinlock z_mm_lock;

static inline uint32_t *hexagon_kernel_vm_pte_get(void *addr)
{
	return hexagon_kernel_vm_pte(hexagon_kernel_vm_l2, (uintptr_t)addr);
}

void arch_mem_page_out(void *addr, uintptr_t location)
{
	uint32_t pte = hexagon_pte_full(*hexagon_kernel_vm_pte_get(addr));

	hexagon_kernel_ptes_write((uintptr_t)addr, CONFIG_MMU_PAGE_SIZE,
				  hexagon_pte_paged_out(pte, location));
}

void arch_mem_page_in(void *addr, uintptr_t phys)
{
	uint32_t pte = hexagon_pte_full(*hexagon_kernel_vm_pte_get(addr));

	pte = ((uint32_t)phys & HEXAGON_PTE_ADDR_MASK) | (pte & ~HEXAGON_PTE_ADDR_MASK);
	if ((pte & __HVM_PTE_W) != 0U) {
		pte = (pte & ~__HVM_PTE_W) | HEXAGON_PTE_SW_CLEAN;
	}
	hexagon_kernel_ptes_write((uintptr_t)addr, CONFIG_MMU_PAGE_SIZE, pte);
}

void arch_mem_scratch(uintptr_t phys)
{
	hexagon_kernel_ptes_write((uintptr_t)K_MEM_SCRATCH_PAGE, CONFIG_MMU_PAGE_SIZE,
				  hexagon_pte_encode(phys, __HVM_PTE_R | __HVM_PTE_W,
						     __HEXAGON_C_WB_L2));
}

enum arch_page_location arch_page_location_get(void *addr, uintptr_t *location)
{
	uint32_t pte;

	if (!hexagon_in_kernel_vm((uintptr_t)addr)) {
		return ARCH_PAGE_LOCATION_BAD;
	}
	pte = *hexagon_kernel_vm_pte_get(addr);
	if (pte == 0U) {
		return ARCH_PAGE_LOCATION_BAD;
	}

	*location = pte & HEXAGON_PTE_ADDR_MASK;

	return hexagon_pte_is_paged_out(pte) ? ARCH_PAGE_LOCATION_PAGED_OUT
					     : ARCH_PAGE_LOCATION_PAGED_IN;
}

BUILD_ASSERT(sizeof(atomic_t) == sizeof(uint32_t));

/* Replace *ptep by new_pte unless it changed from pte */
static inline bool hexagon_pte_cas(uint32_t *ptep, uint32_t pte, uint32_t new_pte)
{
	return atomic_cas((atomic_t *)ptep, (atomic_val_t)pte, (atomic_val_t)new_pte);
}

/*
 * HVM has no accessed bit. With HEXAGON_MMU_ACCESSED, old pages count as not
 * accessed, else every resident page does.
 */
uintptr_t arch_page_info_get(void *addr, uintptr_t *phys, bool clear_accessed)
{
	uint32_t *ptep;
	uint32_t pte;

	if (!hexagon_in_kernel_vm((uintptr_t)addr)) {
		return ARCH_DATA_PAGE_NOT_MAPPED;
	}
	ptep = hexagon_kernel_vm_pte_get(addr);
	pte = *ptep;
	if (pte == 0U) {
		return ARCH_DATA_PAGE_NOT_MAPPED;
	}
	if (phys != NULL) {
		*phys = pte & HEXAGON_PTE_ADDR_MASK;
	}
	if (hexagon_pte_is_paged_out(pte)) {
		return 0U;
	}
	if (hexagon_pte_is_old(pte)) {
		pte = hexagon_pte_young(pte);
		return ARCH_DATA_PAGE_LOADED |
		       (((pte & __HVM_PTE_W) != 0U) ? ARCH_DATA_PAGE_DIRTY : 0U);
	}

	/* Losing the race to a fault leaves the page accessed, which it is */
	if (IS_ENABLED(CONFIG_HEXAGON_MMU_ACCESSED) && clear_accessed &&
	    hexagon_pte_cas(ptep, pte, hexagon_pte_old(pte))) {
		hexagon_kernel_ptes_changed((uintptr_t)addr, CONFIG_MMU_PAGE_SIZE, true);
	}

	return ARCH_DATA_PAGE_LOADED | ARCH_DATA_PAGE_ACCESSED |
	       (((pte & __HVM_PTE_W) != 0U) ? ARCH_DATA_PAGE_DIRTY : 0U);
}

/* PTE of va in the table HVM walked */
static uint32_t hexagon_installed_pte_get(uintptr_t va)
{
#ifdef CONFIG_USERSPACE
	k_spinlock_key_t key = k_spin_lock(&z_mem_domain_lock);
	const struct k_mem_domain *domain = hexagon_mmu_cpu_get()->installed;
	uint32_t pte = (domain != NULL) ? hexagon_table_pte_get(domain->arch.table->l1, va)
					: hexagon_kernel_pte_get(va);

	k_spin_unlock(&z_mem_domain_lock, key);

	return pte;
#else
	return hexagon_table_pte_get(hexagon_kernel_l1, va);
#endif
}

static bool hexagon_page_in_fault(uintptr_t va, bool irqs_enabled)
{
	bool ok;
#ifdef CONFIG_USERSPACE
	uint8_t trap0_active = _current->arch.trap0_active;

	/* An interrupt taken meanwhile must not resync user mode */
	_current->arch.trap0_active = 1U;
#endif

	if (IS_ENABLED(CONFIG_DEMAND_PAGING_ALLOW_IRQ) && irqs_enabled) {
		(void)hexagon_vm_setie(VM_INT_ENABLE);
	}
	ok = k_mem_page_fault((void *)va);
	(void)hexagon_vm_setie(VM_INT_DISABLE);

#ifdef CONFIG_USERSPACE
	_current->arch.trap0_active = trap0_active;
#endif

	return ok;
}

/* Make an old page young */
static void hexagon_page_young(uintptr_t va)
{
	uint32_t *ptep = hexagon_kernel_vm_pte(hexagon_kernel_vm_l2, va);
	uint32_t pte = *ptep;

	/* HVM caches no misses, old PTEs need no flush */
	if (hexagon_pte_is_old(pte) && hexagon_pte_cas(ptep, pte, hexagon_pte_young(pte))) {
		hexagon_kernel_ptes_changed(va, CONFIG_MMU_PAGE_SIZE, false);
		k_mem_paging_eviction_accessed(pte & HEXAGON_PTE_ADDR_MASK);
	}
}

/* Mark a clean or old page dirty */
static void hexagon_page_dirty(uintptr_t va)
{
	k_spinlock_key_t key = k_spin_lock(&z_mm_lock);
	uint32_t *ptep = hexagon_kernel_vm_pte(hexagon_kernel_vm_l2, va);
	uint32_t pte;
	uint32_t dirty;

	/* Unless evicted meanwhile; the CAS loses only to clear_accessed */
	do {
		pte = *ptep;
		dirty = hexagon_pte_full(pte);
		if (hexagon_pte_is_paged_out(pte) || (dirty == pte)) {
			break;
		}
	} while (!hexagon_pte_cas(ptep, pte, dirty));

	if (!hexagon_pte_is_paged_out(pte) && (dirty != pte)) {
		hexagon_kernel_ptes_changed(va, CONFIG_MMU_PAGE_SIZE, true);
		k_spin_unlock(&z_mm_lock, key);
		k_mem_paging_eviction_accessed(pte & HEXAGON_PTE_ADDR_MASK);
		return;
	}
	k_spin_unlock(&z_mm_lock, key);
}

bool hexagon_mmu_page_fault(uintptr_t va, uint32_t cause, bool user, bool irqs_enabled)
{
	uintptr_t page = ROUND_DOWN(va, CONFIG_MMU_PAGE_SIZE);
	uint32_t pte;
	uint32_t full;

	if (!hexagon_in_kernel_vm(va)) {
		return false;
	}

	pte = hexagon_installed_pte_get(va);
	full = hexagon_pte_full(pte);
	if ((pte == 0U) || (user && ((full & __HVM_PTE_U) == 0U))) {
		return false;
	}

	if (cause == (uint32_t)HEXAGON_CAUSE_PAGE_FAULT) {
		if ((full & HEXAGON_PTE_RWX) == 0U) {
			return false;
		}
		pte = *hexagon_kernel_vm_pte(hexagon_kernel_vm_l2, page);
		if (hexagon_pte_is_old(pte)) {
			hexagon_page_young(page);
			return true;
		}
		/* Paged in by another CPU, a domain copy can lag behind */
		if (!hexagon_pte_is_paged_out(pte)) {
			return true;
		}
		return hexagon_page_in_fault(page, irqs_enabled);
	}

	if (cause == (uint32_t)HEXAGON_CAUSE_NO_WRITE) {
		if ((full & __HVM_PTE_W) == 0U) {
			return false;
		}
		/* W already set means another CPU dirtied it */
		if ((pte & __HVM_PTE_W) == 0U) {
			hexagon_page_dirty(page);
		}
		return true;
	}

	return false;
}

#endif /* CONFIG_DEMAND_PAGING */
