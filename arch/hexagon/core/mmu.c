/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Hexagon translation backend: HVM linear maps
 *
 * Replaces the boot Table map, which is RWX everywhere, with a
 * VM_TRANS_TYPE_LINEAR map that enforces W^X on the kernel image, and
 * gives each user thread a linear map of its stack and memory domain.
 */

#include <zephyr/kernel.h>
#include <zephyr/devicetree.h>
#include <zephyr/init.h>
#include <zephyr/linker/linker-defs.h>
#include <zephyr/logging/log.h>
#include <hexagon_vm.h>
#include <hexagon_mmu.h>

LOG_MODULE_DECLARE(os, CONFIG_KERNEL_LOG_LEVEL);

struct hexagon_size_class {
	uint32_t size_class; /* one of __HVM_LINEAR_SIZE_* */
	uint32_t bytes;
};

static const struct hexagon_size_class hexagon_size_classes[] = {
	{ __HVM_LINEAR_SIZE_16MB, 0x1000000U },
	{ __HVM_LINEAR_SIZE_4MB, 0x400000U },
	{ __HVM_LINEAR_SIZE_1MB, 0x100000U },
	{ __HVM_LINEAR_SIZE_256KB, 0x40000U },
	{ __HVM_LINEAR_SIZE_64KB, 0x10000U },
	{ __HVM_LINEAR_SIZE_16KB, 0x4000U },
	{ __HVM_LINEAR_SIZE_4KB, 0x1000U },
};

/*
 * hexagon_size_classes[] bottoms out at 4KB: HVM's VM_TRANS_TYPE_LINEAR
 * format has no finer granularity. Keep that hardware requirement in
 * sync with the MMU page size used to align regions.
 */
BUILD_ASSERT(CONFIG_MMU_PAGE_SIZE == 0x1000U,
	     "Hexagon linear entries require a 4KB CONFIG_MMU_PAGE_SIZE");

/*
 * Zephyr's own ARCH_STACK_PTR_ALIGN on Hexagon is only 8 bytes, so a
 * thread's stack_info.start is routinely not page-aligned -- round
 * outward to the enclosing page here rather than in
 * hexagon_decompose_region() itself, so that helper's "exact multiple
 * of a size class" invariant stays simple.
 */
static void hexagon_align_region_to_page(uintptr_t *addr, size_t *size)
{
	uintptr_t start = ROUND_DOWN(*addr, CONFIG_MMU_PAGE_SIZE);
	uintptr_t end = ROUND_UP(*addr + *size, CONFIG_MMU_PAGE_SIZE);

	*addr = start;
	*size = end - start;
}

/*
 * Greedily decompose [addr, addr+size) into the fewest
 * largest-aligned-size-class-first VM_TRANS_TYPE_LINEAR entries that
 * fit within max_entries, written starting at entries[0]. Returns the
 * number of entries used.
 *
 * Never asserts or panics: a region too irregularly shaped or too
 * large for its budget just loses hardware coverage for the uncovered
 * tail (logged) instead of crashing the kernel. A
 * well-aligned region -- the common case -- needs exactly one entry.
 * Callers must page-align addr/size first (see
 * hexagon_align_region_to_page()): the smallest size class is 4KB, so
 * an unaligned addr can never match any class.
 */
static uint32_t hexagon_decompose_region(struct hexagon_linear_entry *entries,
					 uint32_t max_entries, uintptr_t addr, size_t size,
					 uint32_t xwru, uint32_t cache_attr)
{
	uint32_t n = 0;

	while (size > 0) {
		if (n >= max_entries) {
			LOG_ERR("linear map: region %#lx/%#zx exhausted its %u-entry budget",
				(unsigned long)addr, size, max_entries);
			break;
		}

		bool placed = false;

		for (size_t i = 0; i < ARRAY_SIZE(hexagon_size_classes); i++) {
			uint32_t chunk = hexagon_size_classes[i].bytes;

			if (chunk > size || (addr % chunk) != 0) {
				continue;
			}

			hexagon_linear_entry_set(&entries[n], addr, addr,
						 hexagon_size_classes[i].size_class, xwru,
						 cache_attr, 0);
			n++;
			addr += chunk;
			size -= chunk;
			placed = true;
			break;
		}

		if (!placed) {
			LOG_ERR("linear map: region %#lx/%#zx not coverable by any size class",
				(unsigned long)addr, size);
			break;
		}
	}

	return n;
}

/* Matches _setup_page_table's own RAM granule (hvm_event_vectors.S). */
#define HEXAGON_RAM_CHUNK_SIZE 0x400000U

/*
 * Image RAM is mapped one 4KB page per entry, see hexagon_fixed_tail_init().
 * This caps image RAM at 4MB, and a user thread's TLB miss on RAM
 * outside its domain walks linearly through these pages. A page-table
 * (VM_TRANS_TYPE_TABLE) map per domain would lift both limits.
 */
#define HEXAGON_FIXED_TAIL_MAX_RAM_PAGES 1024

/*
 * The gap from image end to the next 4MB boundary needs at most 15
 * entries under greedy decomposition for every 4KB-aligned offset in
 * the chunk. One entry remains as slack.
 */
#define HEXAGON_FIXED_TAIL_POST_IMAGE_ENTRIES 16

/*
 * Text and rodata must be fully covered: an uncovered page faults in
 * kernel mode too. Greedy decomposition uses at most 3 entries per size
 * class on each side of the largest aligned chunk, so 2 * 3 * 6 classes
 * (4KB..4MB) plus one 16MB chunk covers any region below 32MB.
 */
#define HEXAGON_FIXED_TAIL_TEXT_ENTRIES   37
#define HEXAGON_FIXED_TAIL_RODATA_ENTRIES 37

/* The region-size bound the entry budget above is derived from. */
#define HEXAGON_FIXED_TAIL_MAX_REGION_BYTES 0x2000000U

/* The console occupies one 4MB device entry, as in the boot table. */
#if DT_HAS_CHOSEN(zephyr_console)
#define HEXAGON_FIXED_TAIL_CONSOLE_ENTRIES 1
#else
#define HEXAGON_FIXED_TAIL_CONSOLE_ENTRIES 0
#endif

/*
 * The configured H2 window is at most 16MB in 4MB multiples: at most
 * 16MB / 4MB = four entries.
 */
#define HEXAGON_FIXED_TAIL_H2_ENTRIES 4

BUILD_ASSERT((CONFIG_HEXAGON_H2_KERNEL_BASE % 0x400000U) == 0U,
	     "CONFIG_HEXAGON_H2_KERNEL_BASE must be 4MB-aligned");
BUILD_ASSERT((CONFIG_HEXAGON_H2_KERNEL_SIZE % 0x400000U) == 0U &&
	     CONFIG_HEXAGON_H2_KERNEL_SIZE > 0U &&
	     CONFIG_HEXAGON_H2_KERNEL_SIZE <= 0x1000000U,
	     "CONFIG_HEXAGON_H2_KERNEL_SIZE must be a multiple of 4MB, at most 16MB");

/*
 * Text/rodata carve-out entries + image RAM pages + post-image RAM
 * entries + console device + H2-kernel entries + one all-zero terminator.
 */
#define HEXAGON_FIXED_TAIL_ENTRIES                                                               \
	(HEXAGON_FIXED_TAIL_TEXT_ENTRIES + HEXAGON_FIXED_TAIL_RODATA_ENTRIES +                    \
	 HEXAGON_FIXED_TAIL_MAX_RAM_PAGES + HEXAGON_FIXED_TAIL_POST_IMAGE_ENTRIES +              \
	 HEXAGON_FIXED_TAIL_CONSOLE_ENTRIES + HEXAGON_FIXED_TAIL_H2_ENTRIES + 1)

/*
 * Shared tail chained onto hexagon_kernel_list and every memory domain's
 * list (see hexagon_mem_domain_rebuild()). Entries retain the boot table
 * map's addresses and cache attributes.
 *
 * In list order, the tail grants:
 *
 *                     U   R   W   X
 *   Text              1   1   0   1
 *   Rodata            1   1   0   0
 *   Image RAM         0   1   1   0
 *   Remaining RAM     0   1   1   0
 *   Console device    1   1   1   0  (if configured)
 *   H2 kernel image   0   1   1   1
 *
 * U-clear entries still let guest-mode accesses (GSR.UM=0) reach kernel
 * data, ISR stubs, and each thread's priv_stack. Guest mode enforces R/W/X
 * but ignores U. User mode (GSR.UM=1) is gated by U, so RAM access comes
 * from the thread's stack and domain entries ahead of this tail.
 *
 * Text and rodata precede RAM because the walk is first-match-wins:
 * memory domains isolate data partitions while shared code remains
 * readable and executable by every thread. Text uses
 * __text_region_start/end rather than __rom_region_start/end. The latter
 * also spans the reset vector and rodata. Separate R|X and R-only entries
 * keep rodata non-executable. The console keeps U=1 because console output
 * runs at user tier during trap0 dispatch.
 */
static struct hexagon_linear_entry hexagon_fixed_tail[HEXAGON_FIXED_TAIL_ENTRIES];

/*
 * Map installed while no user thread's is: image RAM in the largest
 * aligned entries, then a chain to hexagon_fixed_tail for everything
 * else. Nothing earlier in this list can overlap RAM, so the livelock
 * that forces the tail's 4KB pages (see hexagon_fixed_tail_init())
 * cannot happen here, and a kernel thread's RAM miss walks ~20 entries,
 * not ~1100. Reuses the text/rodata budgets' 37 entries, but has no
 * corresponding region-size guard: if decomposition exhausts the budget
 * or cannot cover the remainder, it logs an error and leaves that tail
 * unmapped rather than panicking.
 */
#define HEXAGON_KERNEL_MAP_RAM_ENTRIES 37

/*
 * The llext heaps are left out of hexagon_kernel_list, so only the tail's
 * 4KB pages map them and hexagon_mmu_set_perms() can change their
 * permissions. RAM on either side takes one budget each. The SoC linker
 * script defines the heap region symbols.
 */
#if defined(CONFIG_LLEXT) && !defined(CONFIG_LLEXT_CUSTOM_HEAP_PLACEMENT)
#define HEXAGON_MMU_LLEXT_HEAP
#define HEXAGON_KERNEL_MAP_RAM_RANGES 2
extern char __llext_heap_region_start[];
extern char __llext_heap_region_end[];
#else
#define HEXAGON_KERNEL_MAP_RAM_RANGES 1
#endif

static struct hexagon_linear_entry
	hexagon_kernel_list[HEXAGON_KERNEL_MAP_RAM_RANGES * HEXAGON_KERNEL_MAP_RAM_ENTRIES + 1];

/* 4KB tail entries mapping image RAM from start, see hexagon_fixed_tail_init() */
static struct {
	struct hexagon_linear_entry *pages;
	uintptr_t start;
} hexagon_tail_ram;

/* Whether the llext heaps contain [addr, addr + size) */
static bool hexagon_in_llext_heap(uintptr_t addr, size_t size)
{
#ifdef HEXAGON_MMU_LLEXT_HEAP
	return addr >= (uintptr_t)__llext_heap_region_start &&
	       addr + size <= (uintptr_t)__llext_heap_region_end;
#else
	ARG_UNUSED(addr);
	ARG_UNUSED(size);

	return false;
#endif
}

static int hexagon_fixed_tail_init(void)
{
	uint32_t idx = 0;
	uintptr_t region_addr;
	size_t region_size;
	uintptr_t text_start = (uintptr_t)__text_region_start;
	uintptr_t text_end = (uintptr_t)__text_region_end;
	uintptr_t rodata_start = (uintptr_t)__rodata_region_start;
	uintptr_t rodata_end = (uintptr_t)__rodata_region_end;
	uintptr_t ram_start = ROUND_UP(MAX(text_end, rodata_end), CONFIG_MMU_PAGE_SIZE);
	uintptr_t ram_end = ROUND_UP((uintptr_t)_image_ram_end, CONFIG_MMU_PAGE_SIZE);

	if ((ram_end - ram_start) / CONFIG_MMU_PAGE_SIZE > HEXAGON_FIXED_TAIL_MAX_RAM_PAGES) {
		k_panic();
	}

	if (text_end > text_start) {
		region_addr = text_start;
		region_size = text_end - text_start;
		hexagon_align_region_to_page(&region_addr, &region_size);
		if (region_size > HEXAGON_FIXED_TAIL_MAX_REGION_BYTES) {
			k_panic();
		}
		idx += hexagon_decompose_region(
			&hexagon_fixed_tail[idx], HEXAGON_FIXED_TAIL_TEXT_ENTRIES, region_addr,
			region_size, __HVM_LINEAR_R | __HVM_LINEAR_X | __HVM_LINEAR_U,
			__HEXAGON_C_WB_L2);
	}

	/*
	 * Rodata usually starts mid-page right after text, and that page is
	 * already mapped (readable) by the last text entry. Rounding rodata
	 * down onto it again would let a larger rodata entry overlap that
	 * page, which livelocks on TLB miss (see the RAM pages below).
	 */
	if (rodata_start >= text_start) {
		rodata_start = MAX(rodata_start, ROUND_UP(text_end, CONFIG_MMU_PAGE_SIZE));
	}

	if (rodata_end > rodata_start) {
		region_addr = rodata_start;
		region_size = rodata_end - rodata_start;
		hexagon_align_region_to_page(&region_addr, &region_size);
		if (region_size > HEXAGON_FIXED_TAIL_MAX_REGION_BYTES) {
			k_panic();
		}
		idx += hexagon_decompose_region(
			&hexagon_fixed_tail[idx], HEXAGON_FIXED_TAIL_RODATA_ENTRIES, region_addr,
			region_size, __HVM_LINEAR_R | __HVM_LINEAR_U, __HEXAGON_C_WB_L2);
	}

	/*
	 * H2 loads a matched entry at its full size. ctlbw refuses an
	 * overlapping entry for the same ASID without evicting the old one,
	 * so a large RAM entry partially covering an earlier mapping livelocks
	 * when both are touched:
	 *
	 *   earlier mapping:  [----------------------]
	 *   large RAM entry:         [----------------------]  overlap
	 *
	 * With 4KB RAM pages, each page is either contained by the earlier
	 * mapping (which wins the walk) or disjoint from it:
	 *
	 *   earlier mapping:  [----------------------]
	 *   4KB RAM pages:    [4K][4K][4K][4K][4K][4K]
	 */
	hexagon_tail_ram.pages = &hexagon_fixed_tail[idx];
	hexagon_tail_ram.start = ram_start;
	for (uintptr_t pa = ram_start; pa < ram_end; pa += CONFIG_MMU_PAGE_SIZE) {
		hexagon_linear_entry_set(&hexagon_fixed_tail[idx], pa, pa, __HVM_LINEAR_SIZE_4KB,
					 __HVM_LINEAR_R | __HVM_LINEAR_W, __HEXAGON_C_WB_L2, 0);
		idx++;
	}

	/* Rest of the boot table's last RAM chunk: no per-thread entries here. */
	idx += hexagon_decompose_region(&hexagon_fixed_tail[idx],
					HEXAGON_FIXED_TAIL_POST_IMAGE_ENTRIES, ram_end,
					ROUND_UP(ram_end, HEXAGON_RAM_CHUNK_SIZE) - ram_end,
					__HVM_LINEAR_R | __HVM_LINEAR_W, __HEXAGON_C_WB_L2);

#if DT_HAS_CHOSEN(zephyr_console)
	uintptr_t console_base = HVM_CONSOLE_MAP_BASE;

	hexagon_linear_entry_set(&hexagon_fixed_tail[idx], console_base, console_base,
				 __HVM_LINEAR_SIZE_4MB,
				 __HVM_LINEAR_R | __HVM_LINEAR_W | __HVM_LINEAR_U, __HEXAGON_C_DEV,
				 __HVM_LINEAR_SHARED);
	idx++;
#endif

	idx += hexagon_decompose_region(&hexagon_fixed_tail[idx], HEXAGON_FIXED_TAIL_H2_ENTRIES,
					CONFIG_HEXAGON_H2_KERNEL_BASE,
					CONFIG_HEXAGON_H2_KERNEL_SIZE,
					__HVM_LINEAR_R | __HVM_LINEAR_W | __HVM_LINEAR_X,
					__HEXAGON_C_WB_L2);

	/* hexagon_fixed_tail[idx] stays all-zero: list terminator. */

	uintptr_t map_end = ROUND_UP(ram_end, HEXAGON_RAM_CHUNK_SIZE);
	const struct {
		uintptr_t start;
		uintptr_t end;
	} ranges[HEXAGON_KERNEL_MAP_RAM_RANGES] = {
#ifdef HEXAGON_MMU_LLEXT_HEAP
		{ ram_start, (uintptr_t)__llext_heap_region_start },
		{ (uintptr_t)__llext_heap_region_end, map_end },
#else
		{ ram_start, map_end },
#endif
	};

#ifdef HEXAGON_MMU_LLEXT_HEAP
	__ASSERT(IS_ALIGNED(ranges[0].end, CONFIG_MMU_PAGE_SIZE) &&
		 IS_ALIGNED(ranges[1].start, CONFIG_MMU_PAGE_SIZE) &&
		 ranges[0].end >= ram_start && ranges[1].start <= ram_end,
		 "llext heaps must be page-aligned image RAM");
#endif

	idx = 0;
	for (size_t i = 0; i < ARRAY_SIZE(ranges); i++) {
		idx += hexagon_decompose_region(&hexagon_kernel_list[idx],
						HEXAGON_KERNEL_MAP_RAM_ENTRIES, ranges[i].start,
						ranges[i].end - ranges[i].start,
						__HVM_LINEAR_R | __HVM_LINEAR_W, __HEXAGON_C_WB_L2);
	}
	hexagon_linear_entry_set_chain(&hexagon_kernel_list[idx], hexagon_fixed_tail);

	/* Replace the boot Table map: it is RWX everywhere. */
	if (hexagon_vm_newmap(hexagon_kernel_list, VM_TRANS_TYPE_LINEAR,
			      VM_TLB_INVALIDATE_TRUE) != 0) {
		k_panic();
	}

	return 0;
}

SYS_INIT(hexagon_fixed_tail_init, PRE_KERNEL_1, 0);

/*
 * Only the llext heaps can change permissions, other RAM stays R|W. The
 * TLB is flushed for the current ASID only: other ASIDs may keep stale
 * entries for these pages until their map is rebuilt.
 */
static int hexagon_mmu_set_perms(uintptr_t addr, size_t size, uint32_t flags)
{
	uint32_t xwru = __HVM_LINEAR_R;

	if (!hexagon_in_llext_heap(addr, size)) {
		return (flags & K_MEM_PERM_EXEC) != 0U ? -ENOTSUP : 0;
	}

	__ASSERT(IS_ALIGNED(addr, CONFIG_MMU_PAGE_SIZE) && IS_ALIGNED(size, CONFIG_MMU_PAGE_SIZE),
		 "unaligned range %#lx+%#zx", addr, size);

	if ((flags & K_MEM_PERM_RW) != 0U) {
		xwru |= __HVM_LINEAR_W;
	}
	if ((flags & K_MEM_PERM_EXEC) != 0U) {
		xwru |= __HVM_LINEAR_X;
	}

	for (uintptr_t pa = addr; pa < addr + size; pa += CONFIG_MMU_PAGE_SIZE) {
		size_t page = (pa - hexagon_tail_ram.start) / CONFIG_MMU_PAGE_SIZE;

		hexagon_linear_entry_set_xwru(&hexagon_tail_ram.pages[page], xwru);
	}

	/* vmclrmap has no memory clobber: write the entries out first */
	compiler_barrier();
	(void)hexagon_vm_clrmap((void *)addr, size);

	return 0;
}

/* The kernel is mapped 1:1, see CONFIG_KERNEL_DIRECT_MAP */
int hexagon_kernel_map(uintptr_t va, uintptr_t pa, size_t size, uint32_t flags)
{
	__ASSERT(va == pa, "hexagon requires CONFIG_KERNEL_DIRECT_MAP (virt %#lx != phys %#lx)",
		 va, pa);

	if (va != pa) {
		return -EINVAL;
	}

	return hexagon_mmu_set_perms(pa, size, flags);
}

int hexagon_kernel_unmap(uintptr_t va, size_t size)
{
	ARG_UNUSED(va);
	ARG_UNUSED(size);

	return 0;
}

int hexagon_kernel_phys_get(uintptr_t va, uintptr_t *pa)
{
	if (pa != NULL) {
		*pa = va;
	}

	return 0;
}

#ifdef CONFIG_USERSPACE

BUILD_ASSERT(!IS_ENABLED(CONFIG_SMP),
	     "Hexagon tracks one installed memory map: SMP is not supported");

/* User thread whose map is installed. NULL means hexagon_kernel_list is active. */
static struct k_thread *hexagon_map_thread;

static uint32_t hexagon_perms_to_xwru(uint32_t perms)
{
	uint32_t xwru = 0U;

	if ((perms & HEXAGON_MMU_PERM_R) != 0U) {
		xwru |= __HVM_LINEAR_R;
	}
	if ((perms & HEXAGON_MMU_PERM_W) != 0U) {
		xwru |= __HVM_LINEAR_W;
	}
	if ((perms & HEXAGON_MMU_PERM_X) != 0U) {
		xwru |= __HVM_LINEAR_X;
	}
	if ((perms & HEXAGON_MMU_PERM_U) != 0U) {
		xwru |= __HVM_LINEAR_U;
	}

	return xwru;
}

static uint32_t hexagon_xwru_to_perms(uint32_t xwru)
{
	uint32_t perms = 0U;

	if ((xwru & __HVM_LINEAR_R) != 0U) {
		perms |= HEXAGON_MMU_PERM_R;
	}
	if ((xwru & __HVM_LINEAR_W) != 0U) {
		perms |= HEXAGON_MMU_PERM_W;
	}
	if ((xwru & __HVM_LINEAR_X) != 0U) {
		perms |= HEXAGON_MMU_PERM_X;
	}
	if ((xwru & __HVM_LINEAR_U) != 0U) {
		perms |= HEXAGON_MMU_PERM_U;
	}

	return perms;
}

/*
 * Fall back to the kernel map so the active list may be rewritten. It
 * never changes after boot, so its TLB entries stay.
 */
static void hexagon_mem_domain_uninstall(void)
{
	if (hexagon_map_thread == NULL) {
		return;
	}

	if (hexagon_vm_newmap(hexagon_kernel_list, VM_TRANS_TYPE_LINEAR,
			      VM_TLB_INVALIDATE_FALSE) != 0) {
		k_panic();
	}
	hexagon_map_thread = NULL;
}

/*
 * Rebuild domain->arch.list: one dense run of entries per non-empty,
 * mappable partition, then a chain link to the shared fixed tail.
 * Each member user thread reaches it through its own map
 * (hexagon_thread_map_rebuild()).
 *
 * Entries are packed densely: a zero-valued gap entry would look like
 * the all-zero terminator to the HVM walker and truncate the list.
 *
 * HVM walks the installed list on every TLB miss, kernel-mode ones
 * included, so never rewrite it in place while installed. Every member
 * map is marked stale so its next install invalidates its ASID.
 */
static void hexagon_mem_domain_rebuild(struct k_mem_domain *domain, int skip_id)
{
	struct hexagon_linear_entry *list = domain->arch.list;
	uint32_t idx = 0;
	int remaining_partitions = domain->num_partitions;
	struct k_thread *thread;

	if (hexagon_map_thread != NULL &&
	    hexagon_map_thread->mem_domain_info.mem_domain == domain) {
		hexagon_mem_domain_uninstall();
	}

	for (int i = 0; remaining_partitions > 0 && i < CONFIG_MAX_DOMAIN_PARTITIONS; i++) {
		const struct k_mem_partition *part = &domain->partitions[i];

		if (part->size == 0) {
			continue;
		}
		remaining_partitions--;
		if (i == skip_id || !hexagon_partition_is_mappable(part)) {
			continue;
		}

		idx += hexagon_decompose_region(
			&list[idx], HEXAGON_MEM_DOMAIN_PARTITION_ENTRIES, part->start, part->size,
			hexagon_perms_to_xwru(hexagon_partition_perms(part->attr)),
			__HEXAGON_C_WB_L2);
	}

	hexagon_linear_entry_set_chain(&list[idx], hexagon_fixed_tail);

	SYS_DLIST_FOR_EACH_CONTAINER(&domain->thread_mem_domain_list, thread,
				     mem_domain_info.thread_mem_domain_node) {
		thread->arch.mmu.map_stale = 1;
	}
}

/*
 * Rebuild the map of thread: put the thread's stack first, then chain to
 * its domain list. Threads in one domain share its partitions and fixed
 * tail, but each has a private stack map and ASID:
 *
 *   Thread A: [A stack] --chain--+
 *                                 +--> [domain partitions] --> [fixed tail]
 *   Thread B: [B stack] --chain--+
 *
 * The stack comes first so it wins over an overlapping partition in the
 * first-match-wins walk. HVM keys ASIDs on the list address, so no
 * thread maps another's stack.
 */
void hexagon_mmu_thread_add(struct k_thread *thread)
{
	struct hexagon_linear_entry *map = thread->arch.mmu.map;
	uintptr_t stack_addr = thread->stack_info.start;
	size_t stack_size = thread->stack_info.size;
	uint32_t idx;

	if (hexagon_map_thread == thread) {
		hexagon_mem_domain_uninstall();
	}

	hexagon_align_region_to_page(&stack_addr, &stack_size);

	idx = hexagon_decompose_region(map, CONFIG_HEXAGON_USER_STACK_ENTRIES, stack_addr,
				       stack_size, __HVM_LINEAR_R | __HVM_LINEAR_W | __HVM_LINEAR_U,
				       __HEXAGON_C_WB_L2);

	hexagon_linear_entry_set_chain(&map[idx], thread->mem_domain_info.mem_domain->arch.list);
	thread->arch.mmu.map_stale = 1;
}

/* Partitions can lie anywhere */
bool hexagon_mmu_region_supported(uintptr_t start, size_t size)
{
	ARG_UNUSED(start);
	ARG_UNUSED(size);

	return true;
}

int hexagon_mmu_domain_init(struct k_mem_domain *domain)
{
	hexagon_mem_domain_rebuild(domain, -1);
	return 0;
}

/*
 * The core only deinits a domain once every member thread is gone,
 * and each one already uninstalled its map on removal, so nothing
 * should still point at domain->arch.list. Uninstall anyway as a
 * belt-and-suspenders check, then zero the list to a bare terminator
 * so a stale chain into it maps nothing.
 */
void hexagon_mmu_domain_deinit(struct k_mem_domain *domain)
{
	if (hexagon_map_thread != NULL &&
	    hexagon_map_thread->mem_domain_info.mem_domain == domain) {
		hexagon_mem_domain_uninstall();
	}

	(void)memset(domain->arch.list, 0, sizeof(domain->arch.list));
}

void hexagon_mmu_partition_add(struct k_mem_domain *domain, uint32_t partition_id)
{
	ARG_UNUSED(partition_id);

	hexagon_mem_domain_rebuild(domain, -1);
}

void hexagon_mmu_partition_remove(struct k_mem_domain *domain, uint32_t partition_id)
{
	hexagon_mem_domain_rebuild(domain, (int)partition_id);
}

/*
 * Later rebuilds of its old domain no longer mark the map of thread
 * stale: stop using it until hexagon_mmu_thread_add() rebuilds it.
 */
void hexagon_mmu_thread_remove(struct k_thread *thread)
{
	if (hexagon_map_thread == thread) {
		hexagon_mem_domain_uninstall();
	}
}

/*
 * Resuming the thread whose map is installed is a no-op. Every rebuild
 * of that map, or of the domain list it chains to, uninstalls it first,
 * so the installed map is never stale.
 */
void hexagon_mmu_switch(struct k_thread *thread)
{
	if (thread == NULL) {
		hexagon_mem_domain_uninstall();
		return;
	}

	if (thread == hexagon_map_thread) {
		return;
	}

	if (hexagon_vm_newmap(thread->arch.mmu.map, VM_TRANS_TYPE_LINEAR,
			      (thread->arch.mmu.map_stale != 0U) ? VM_TLB_INVALIDATE_TRUE
								 : VM_TLB_INVALIDATE_FALSE) != 0) {
		k_panic();
	}

	thread->arch.mmu.map_stale = 0;
	hexagon_map_thread = thread;
}

/* Walk the map of thread, the one HVM enforces on its user-mode accesses */
uint32_t hexagon_mmu_user_perms(const struct k_thread *thread, uintptr_t va, uintptr_t *end)
{
	const struct hexagon_linear_entry *entry = hexagon_linear_lookup(thread->arch.mmu.map, va);

	if (entry == NULL) {
		return 0U;
	}

	*end = hexagon_linear_entry_end(entry);

	return hexagon_xwru_to_perms(hexagon_linear_entry_xwru(entry));
}

#endif /* CONFIG_USERSPACE */
