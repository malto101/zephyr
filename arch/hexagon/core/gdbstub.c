/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Breakpoints are trap0(#0xdb), which HVM delivers as a trap0 event with
 * the immediate in GSR.CAUSE and GELR at the next packet. 's' returns
 * to the packet with GSR.SS set, and HVM raises a debug event once it
 * commits. A packet that traps would stop one packet late, so it is
 * stepped by placing temporary breakpoints at every address it can
 * continue to, as are all packets without HEXAGON_GDBSTUB_HW_STEP.
 *
 * Breakpoints are removed while the stub runs, so memory reads show the
 * original code, and put back on resume. One at the resume PC is stepped
 * over first. A breakpoint inside a packet patches the packet start.
 */

#include <stdio.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/debug/gdbstub.h>
#include <zephyr/linker/linker-defs.h>
#include <zephyr/sys/util.h>
#include <kernel_internal.h>
#include <hexagon_vm.h>
#include <hexagon_fatal.h>
#include <event_context.h>
#ifdef CONFIG_HEXAGON_MMU
#include <hexagon_mmu.h>
#endif

#define GSR_SS         BIT(29)
#define GSR_IE         BIT(HEXAGON_VM_GSR_IE_BIT)
#define GSR_UM         BIT(31)

/* Packet parse bits, 15:14 of each instruction word */
#define PARSE_BITS(w)  (((w) >> 14) & 0x3U)
#define PARSE_DUPLEX   0x0U
#define PARSE_LOOP_END 0x2U
#define PARSE_PKT_END  0x3U
#define ICLASS(w)      ((w) >> 28)

#define MAX_PACKET_WORDS 4U
#define MAX_BREAKPOINTS  8U
/* Fall-through, two loop ends, three words and a duplex */
#define MAX_STEP_TARGETS 8U

struct hexagon_gdb_bp {
	/* Requested address */
	uint32_t addr;
	/* Patched word: the start of the packet holding addr */
	uint32_t patch;
	uint32_t insn;
	bool inserted;
};

static struct gdb_ctx debug_ctx;
static struct hexagon_gdb_bp breakpoints[MAX_BREAKPOINTS];
static struct hexagon_gdb_bp step_bps[MAX_STEP_TARGETS];
static size_t step_bp_count;
static bool step_pending;
static uint32_t step_saved_ie;
/* The step in progress uses GSR.SS */
static bool step_hw;
/* Stopped in user mode, where SP is the user SP in GOSP */
static bool stop_user;
/* Signal the debugger resumed with, 0 if none */
static uint8_t resume_sig;
/* The step in progress steps over a breakpoint, not for the debugger. */
static bool step_silent;
/* The stub is running: faults in it are fatal. */
static bool in_stub;

/* HVM general exception causes, GSR.CAUSE */
#define CAUSE_BUS_ERROR      0x01U
#define CAUSE_EXEC_PROT      0x11U
#define CAUSE_USER_EXEC      0x14U
#define CAUSE_INVALID_PACKET 0x15U
#define CAUSE_PRIVILEGE      0x1bU
#define CAUSE_MISALIGNED_PC  0x1cU
#define CAUSE_MISALIGNED_LD  0x20U
#define CAUSE_MISALIGNED_ST  0x21U
#define CAUSE_READ_PROT      0x22U
#define CAUSE_WRITE_PROT     0x23U
#define CAUSE_USER_STORE     0x25U
#define CAUSE_STACK_LIMIT    0x27U

const struct gdb_mem_region gdb_mem_region_array[] = {
	{
		.start = CONFIG_SRAM_BASE_ADDRESS,
		.end = CONFIG_SRAM_BASE_ADDRESS + KB(CONFIG_SRAM_SIZE) - 1U,
		.attributes = GDB_MEM_REGION_RW,
		.alignment = 1,
	},
};

const size_t gdb_mem_num_regions = ARRAY_SIZE(gdb_mem_region_array);

BUILD_ASSERT(offsetof(struct arch_esf, pc) == (HEXAGON_GDB_PC * sizeof(uint32_t)),
	     "arch_esf must start with r0-r31");

/*
 * EVENT_EXIT restores all registers up to GP but the user SP, which HVM
 * keeps in GOSP. Of the others, CS0 and CS1 are written directly.
 */
static bool reg_writable(uint32_t regno)
{
	if ((regno == HEXAGON_GDB_SP) && stop_user) {
		return false;
	}

	return (regno <= HEXAGON_GDB_CS1);
}

/* FP and LR as pushed by EVENT_ENTRY, and popped by EVENT_EXIT */
static uint32_t *event_frame(struct event_context *ctx)
{
	return (uint32_t *)((uint8_t *)ctx + EVENT_CTX_SIZE);
}

static bool is_text(uint32_t addr)
{
	return (addr >= (uintptr_t)__text_region_start) &&
	       (addr < (uintptr_t)__text_region_end) && ((addr & 0x3U) == 0U);
}

/* Start of the packet holding the text word at addr */
static uint32_t packet_start(uint32_t addr)
{
	uint32_t start = addr;

	for (size_t i = 1; i < MAX_PACKET_WORDS; i++) {
		uint32_t prev = start - sizeof(uint32_t);
		uint32_t w;

		if (!is_text(prev)) {
			break;
		}

		/* The previous word ends a packet, or is part of this one. */
		w = *(volatile uint32_t *)prev;
		if ((PARSE_BITS(w) == PARSE_PKT_END) || (PARSE_BITS(w) == PARSE_DUPLEX)) {
			break;
		}

		start = prev;
	}

	return start;
}

static bool insn_patch(uint32_t addr, uint32_t *orig)
{
	volatile uint32_t *p = (volatile uint32_t *)addr;
	uint8_t align;

	if (((addr & 0x3U) != 0U) ||
	    (!is_text(addr) && !gdb_mem_can_write(addr, sizeof(uint32_t), &align))) {
		return false;
	}

	*orig = *p;
	*p = HEXAGON_GDB_BREAK_INSN;
	(void)hexagon_vm_cache_idsync(addr, sizeof(uint32_t));

	return true;
}

static void insn_restore(const struct hexagon_gdb_bp *bp)
{
	*(volatile uint32_t *)bp->patch = bp->insn;
	(void)hexagon_vm_cache_idsync(bp->patch, sizeof(uint32_t));
}

#ifdef CONFIG_HEXAGON_MMU
/* The kernel map has text R|X: make it writable while the stub patches it. */
static void text_set_writable(bool writable)
{
	uintptr_t start = ROUND_DOWN((uintptr_t)__text_region_start, CONFIG_MMU_PAGE_SIZE);
	uintptr_t end = (uintptr_t)__text_region_end;
	uint32_t w = (uint32_t)__HVM_LINEAR_W << 28;

	for (struct hexagon_linear_entry *e = hexagon_fixed_tail; (e->low != 0U) || (e->high != 0U);
	     e++) {
		uintptr_t base = (uintptr_t)(e->high & 0xfffffU) << 12;

		if (((e->high & __HVM_LINEAR_CHAIN) != 0U) || (base < start) || (base >= end) ||
		    ((hexagon_linear_entry_xwru(e) & __HVM_LINEAR_X) == 0U)) {
			continue;
		}

		e->low = writable ? (e->low | w) : (e->low & ~w);
	}

	(void)hexagon_vm_clrmap((void *)start, end - start);
}
#else
static inline void text_set_writable(bool writable)
{
	ARG_UNUSED(writable);
}
#endif

/* The inserted breakpoint patching addr */
static struct hexagon_gdb_bp *bp_inserted(uint32_t addr)
{
	for (size_t i = 0; i < ARRAY_SIZE(breakpoints); i++) {
		if (breakpoints[i].inserted && (breakpoints[i].patch == addr)) {
			return &breakpoints[i];
		}
	}

	return NULL;
}

/* Whether a breakpoint patches addr once inserted */
static bool bp_site(uint32_t addr)
{
	for (size_t i = 0; i < ARRAY_SIZE(breakpoints); i++) {
		if ((breakpoints[i].addr != 0U) && (breakpoints[i].patch == addr)) {
			return true;
		}
	}

	return false;
}

/* Insert all breakpoints but those at skip. Breakpoints may share a packet. */
static void bps_insert(uint32_t skip)
{
	for (size_t i = 0; i < ARRAY_SIZE(breakpoints); i++) {
		struct hexagon_gdb_bp *bp = &breakpoints[i];

		if ((bp->addr == 0U) || bp->inserted || (bp->patch == skip) ||
		    (bp_inserted(bp->patch) != NULL)) {
			continue;
		}

		bp->inserted = insn_patch(bp->patch, &bp->insn);
	}
}

static void bps_remove(void)
{
	for (size_t i = 0; i < ARRAY_SIZE(breakpoints); i++) {
		if (breakpoints[i].inserted) {
			insn_restore(&breakpoints[i]);
			breakpoints[i].inserted = false;
		}
	}
}

/*
 * Watchpoints take away access to their 4KB pages in a linear list put
 * ahead of the kernel map. A fault on a watched range stops before the
 * access; other accesses to the pages are stepped over with the map
 * removed. Stacks cannot be watched: events save registers to them.
 * User threads install their own maps, so USERSPACE has no watchpoints.
 *
 * A monitor may fill the TLB at the size of the kernel map entry that
 * matches, which would cover a watched page from a neighbor. The rest of
 * each such entry is mapped again ahead of it, in blocks that leave out
 * the watched pages.
 */
#if defined(CONFIG_HEXAGON_MMU) && !defined(CONFIG_USERSPACE)
#define MAX_WATCHPOINTS 4U
/* A watchpoint is at most a page, so spans at most two */
#define MAX_WATCH_PAGES (2U * MAX_WATCHPOINTS)
#define WATCH_PAGE      CONFIG_MMU_PAGE_SIZE
/* Splitting an entry around a page takes at most 3 blocks per size */
#define WATCH_SPLITS    (MAX_WATCH_PAGES * 3U * __HVM_LINEAR_SIZE_16MB)

struct hexagon_gdb_wp {
	uint32_t addr;
	uint32_t len;
	uint8_t type;
};

static struct hexagon_gdb_wp watchpoints[MAX_WATCHPOINTS];
static struct hexagon_linear_entry watch_map[MAX_WATCH_PAGES + WATCH_SPLITS + 1U] __aligned(8);
static size_t watch_pages;
static bool watch_installed;
/* The watchpoint reported by the current stop */
static const struct hexagon_gdb_wp *stop_wp;

static bool watch_block_free(uint32_t addr, uint32_t size)
{
	for (size_t i = 0; i < watch_pages; i++) {
		uint32_t page = (watch_map[i].high & 0xfffffU) << 12;

		if ((page - addr) < size) {
			return false;
		}
	}

	return true;
}

/* Map the rest of kernel map entry k in blocks free of watched pages */
static size_t watch_split(size_t n, const struct hexagon_linear_entry *k)
{
	uint32_t base = (k->high & 0xfffffU) << 12;
	uint32_t end = base + (0x1000U << (2U * ((k->high >> 20) & 0xfU)));
	uint32_t addr = base;

	while (addr != end) {
		uint32_t sz = (k->high >> 20) & 0xfU;

		while ((sz > 0U) && (((addr & ((0x1000U << (2U * sz)) - 1U)) != 0U) ||
				     !watch_block_free(addr, 0x1000U << (2U * sz)))) {
			sz--;
		}

		if (watch_block_free(addr, 0x1000U << (2U * sz))) {
			uint32_t ppn = (k->low & 0xffffffU) + ((addr - base) >> 12);

			watch_map[n].low = (k->low & 0xff000000U) | ppn;
			watch_map[n].high = (k->high & 0xff000000U) | (sz << 20) | (addr >> 12);
			n++;
		}
		addr += 0x1000U << (2U * sz);
	}

	return n;
}

static void watch_install(void)
{
	size_t entries;

	watch_pages = 0U;

	for (size_t i = 0; i < ARRAY_SIZE(watchpoints); i++) {
		const struct hexagon_gdb_wp *wp = &watchpoints[i];
		/* Write watchpoints leave the page readable */
		uint32_t xwru = (wp->type == 2U) ? __HVM_LINEAR_R : 0U;

		for (uint32_t page = ROUND_DOWN(wp->addr, WATCH_PAGE); page < (wp->addr + wp->len);
		     page += WATCH_PAGE) {
			uint32_t vpn = page >> 12;
			size_t n = 0U;

			while ((n < watch_pages) && ((watch_map[n].high & 0xfffffU) != vpn)) {
				n++;
			}

			if (n == watch_pages) {
				watch_pages++;
			} else {
				xwru &= hexagon_linear_entry_xwru(&watch_map[n]);
			}

			hexagon_linear_entry_set(&watch_map[n], page, page, __HVM_LINEAR_SIZE_4KB,
						 xwru, __HEXAGON_C_WB_L2, 0U);
		}
	}

	if (watch_pages == 0U) {
		return;
	}

	entries = watch_pages;
	for (size_t i = 0; i < watch_pages; i++) {
		const struct hexagon_linear_entry *k =
			hexagon_linear_lookup(hexagon_kernel_map, watch_map[i].high << 12U);
		bool done = (k == NULL);

		for (size_t j = 0; (j < i) && !done; j++) {
			done = hexagon_linear_lookup(hexagon_kernel_map,
						     watch_map[j].high << 12U) == k;
		}

		if (!done) {
			entries = watch_split(entries, k);
		}
	}

	hexagon_linear_entry_set_chain(&watch_map[entries], hexagon_kernel_map);
	watch_installed = hexagon_vm_newmap(watch_map, VM_TRANS_TYPE_LINEAR,
					    VM_TLB_INVALIDATE_TRUE) == 0;
}

static void watch_uninstall(void)
{
	if (watch_installed) {
		(void)hexagon_vm_newmap(hexagon_kernel_map, VM_TRANS_TYPE_LINEAR,
					VM_TLB_INVALIDATE_TRUE);
		watch_installed = false;
	}
}

static bool overlaps(uint32_t page, uintptr_t start, size_t size)
{
	return (page < (start + size)) && (start < (page + WATCH_PAGE));
}

/* Whether accesses to page may not fault: stacks, text and rodata */
static bool watch_page_ok(uint32_t page)
{
	uintptr_t image = ROUND_UP(MAX((uintptr_t)__text_region_end,
				       (uintptr_t)__rodata_region_end), WATCH_PAGE);

	if (page < image) {
		return false;
	}

	for (size_t i = 0; i < CONFIG_MP_MAX_NUM_CPUS; i++) {
		if (overlaps(page, (uintptr_t)K_KERNEL_STACK_BUFFER(z_interrupt_stacks[i]),
			     K_KERNEL_STACK_SIZEOF(z_interrupt_stacks[i]))) {
			return false;
		}
	}

#ifdef CONFIG_THREAD_MONITOR
	for (struct k_thread *t = _kernel.threads; t != NULL; t = t->next_thread) {
		if (overlaps(page, t->stack_info.start, t->stack_info.size)) {
			return false;
		}
	}
#else
	if (overlaps(page, _current->stack_info.start, _current->stack_info.size)) {
		return false;
	}
#endif

	return true;
}

static int watch_add(uint8_t type, uint32_t addr, uint32_t len)
{
	struct hexagon_gdb_wp *free = NULL;
	uint8_t align;

	if ((len == 0U) || (len > WATCH_PAGE) || !gdb_mem_can_write(addr, len, &align) ||
	    !watch_page_ok(ROUND_DOWN(addr, WATCH_PAGE)) ||
	    !watch_page_ok(ROUND_DOWN(addr + len - 1U, WATCH_PAGE))) {
		return -1;
	}

	for (size_t i = 0; i < ARRAY_SIZE(watchpoints); i++) {
		struct hexagon_gdb_wp *wp = &watchpoints[i];

		if ((wp->len == len) && (wp->addr == addr) && (wp->type == type)) {
			return 0;
		}

		if ((wp->len == 0U) && (free == NULL)) {
			free = wp;
		}
	}

	if (free == NULL) {
		return -1;
	}

	free->addr = addr;
	free->len = len;
	free->type = type;

	return 0;
}

static int watch_remove(uint8_t type, uint32_t addr, uint32_t len)
{
	for (size_t i = 0; i < ARRAY_SIZE(watchpoints); i++) {
		struct hexagon_gdb_wp *wp = &watchpoints[i];

		if ((wp->len == len) && (wp->addr == addr) && (wp->type == type)) {
			wp->len = 0U;
			return 0;
		}
	}

	return -1;
}

/* The watchpoint a protection fault at badva hits, if any */
static const struct hexagon_gdb_wp *watch_hit(uint32_t cause, uint32_t badva)
{
	for (size_t i = 0; i < ARRAY_SIZE(watchpoints); i++) {
		const struct hexagon_gdb_wp *wp = &watchpoints[i];
		uint32_t end = wp->addr + wp->len;
		bool type_ok = (wp->type == 4U) ||
			       ((wp->type == 2U) && (cause == CAUSE_WRITE_PROT)) ||
			       ((wp->type == 3U) && (cause == CAUSE_READ_PROT));
		/* BADVA is the start of the access, at most a doubleword */
		bool in = ((badva >= wp->addr) && (badva < end)) ||
			  (((badva & 0x7U) == 0U) && (badva < wp->addr) &&
			   ((badva + 8U) > wp->addr));

		if ((wp->len != 0U) && type_ok && in) {
			return wp;
		}
	}

	return NULL;
}

static bool watch_page(uint32_t badva)
{
	for (size_t i = 0; i < watch_pages; i++) {
		if ((watch_map[i].high & 0xfffffU) == (badva >> 12)) {
			return true;
		}
	}

	return false;
}

static void watch_forget(void)
{
	for (size_t i = 0; i < ARRAY_SIZE(watchpoints); i++) {
		watchpoints[i].len = 0U;
	}
}
#else
#define MAX_WATCHPOINTS 0U

struct hexagon_gdb_wp {
	uint32_t addr;
	uint8_t type;
};

static const struct hexagon_gdb_wp *const stop_wp;
static const bool watch_installed;

static inline void watch_install(void)
{
}

static inline void watch_uninstall(void)
{
}

static inline int watch_add(uint8_t type, uint32_t addr, uint32_t len)
{
	ARG_UNUSED(type);
	ARG_UNUSED(addr);
	ARG_UNUSED(len);

	return -2;
}

static inline int watch_remove(uint8_t type, uint32_t addr, uint32_t len)
{
	return watch_add(type, addr, len);
}

static inline const struct hexagon_gdb_wp *watch_hit(uint32_t cause, uint32_t badva)
{
	ARG_UNUSED(cause);
	ARG_UNUSED(badva);

	return NULL;
}

static inline bool watch_page(uint32_t badva)
{
	ARG_UNUSED(badva);

	return false;
}

static inline void watch_forget(void)
{
}
#endif

uint32_t arch_gdb_num_watchpoints(void)
{
	return MAX_WATCHPOINTS;
}

static struct hexagon_gdb_bp *bp_find(struct hexagon_gdb_bp *bps, size_t count, uint32_t addr)
{
	for (size_t i = 0; i < count; i++) {
		if ((bps[i].addr == addr) && (addr != 0U)) {
			return &bps[i];
		}
	}

	return NULL;
}

/*
 * PC-relative branch target. The encoded field omits the two low bits
 * unless a constant extender supplies bits 31:6.
 */
static uint32_t rel_target(uint32_t pc, uint32_t field, uint32_t bits, bool ext, uint32_t ext_val)
{
	if (ext) {
		return pc + (ext_val | (field & 0x3fU));
	}

	return pc + (uint32_t)sign_extend(field << 2, (uint8_t)(bits - 1U));
}

/* dealloc_return loads the return address from Rs + 4, xor FRAMEKEY. */
static bool return_target(uint32_t rs, uint32_t *target)
{
	uint32_t addr = debug_ctx.regs[rs] + sizeof(uint32_t);
	uint32_t key;
	uint8_t align;

	if (((addr & 0x3U) != 0U) || !gdb_mem_can_read(addr, sizeof(uint32_t), &align)) {
		return false;
	}

	__asm__ volatile("%0 = framekey" : "=r"(key));
	*target = *(volatile uint32_t *)addr ^ key;

	return true;
}

/* Duplex sub-instructions jumpr r31 and dealloc_return, with conditions */
static size_t duplex_targets(uint32_t sub, uint32_t *targets)
{
	if ((sub & 0x1ff8U) == 0x1fc0U) {
		targets[0] = debug_ctx.regs[HEXAGON_GDB_LR];
		return 1;
	}

	if (((sub & 0x1ff8U) == 0x1f40U) && return_target(HEXAGON_GDB_FP, &targets[0])) {
		return 1;
	}

	return 0;
}

/*
 * All addresses the packet at pc can continue to. Conditions are not
 * evaluated: every possible target is returned.
 */
static size_t step_targets(uint32_t pc, uint32_t *targets)
{
	uint32_t words[MAX_PACKET_WORDS];
	uint32_t ext_val = 0U;
	bool ext = false;
	size_t count = 0;
	size_t n = 0;
	uint8_t align;

	while (n < MAX_PACKET_WORDS) {
		uint32_t addr = pc + (n * sizeof(uint32_t));
		uint32_t w;

		if (!gdb_mem_can_read(addr, sizeof(uint32_t), &align)) {
			break;
		}

		w = *(volatile uint32_t *)addr;
		words[n] = w;
		n++;

		if ((PARSE_BITS(w) == PARSE_PKT_END) || (PARSE_BITS(w) == PARSE_DUPLEX)) {
			break;
		}
	}

	targets[count] = pc + (n * sizeof(uint32_t));
	count++;

	/* Loop end markers in the parse bits of the first two words */
	if ((n > 1U) && (PARSE_BITS(words[0]) == PARSE_LOOP_END)) {
		targets[count] = debug_ctx.regs[HEXAGON_GDB_SA0];
		count++;
	}

	if ((n > 2U) && (PARSE_BITS(words[1]) == PARSE_LOOP_END)) {
		targets[count] = debug_ctx.regs[HEXAGON_GDB_SA1];
		count++;
	}

	for (size_t i = 0; i < n; i++) {
		uint32_t w = words[i];
		uint32_t field;
		bool found = false;

		if (PARSE_BITS(w) == PARSE_DUPLEX) {
			count += duplex_targets(w & 0x1fffU, &targets[count]);
			count += duplex_targets((w >> 16) & 0x1fffU, &targets[count]);
			continue;
		}

		switch (ICLASS(w)) {
		case 0x0:
			/* Constant extender for the next instruction */
			ext = true;
			ext_val = (((w >> 16) & 0xfffU) << 20) | ((w & 0x3fffU) << 6);
			continue;
		case 0x1:
		case 0x2:
			/* Compare and jump */
			field = (((w >> 20) & 0x3U) << 7) | ((w >> 1) & 0x7fU);
			targets[count] = rel_target(pc, field, 11U, ext, ext_val);
			found = true;
			break;
		case 0x5:
			if ((w >> 26) == 0x16U) {
				/* jump, call */
				field = (((w >> 16) & 0x1ffU) << 13) | ((w >> 1) & 0x1fffU);
				targets[count] = rel_target(pc, field, 24U, ext, ext_val);
				found = true;
			} else if ((w >> 25) == 0x2eU) {
				/* if (Pu) jump, call */
				field = (((w >> 22) & 0x3U) << 13) | (((w >> 16) & 0x1fU) << 8) |
					(((w >> 13) & 0x1U) << 7) | ((w >> 1) & 0x7fU);
				targets[count] = rel_target(pc, field, 17U, ext, ext_val);
				found = true;
			} else if ((w >> 26) == 0x14U) {
				/* jumpr, callr */
				targets[count] = debug_ctx.regs[(w >> 16) & 0x1fU];
				found = true;
			} else {
				/* Not a branch */
			}
			break;
		case 0x6:
			if ((w >> 24) == 0x61U) {
				/* if (Rs cmp #0) jump */
				field = (((w >> 21) & 0x1U) << 12) | (((w >> 13) & 0x1U) << 11) |
					((w >> 1) & 0x7ffU);
				targets[count] = rel_target(pc, field, 15U, ext, ext_val);
				found = true;
			}
			break;
		case 0x9:
			if ((w >> 21) == 0x4b0U) {
				/* dealloc_return */
				found = return_target((w >> 16) & 0x1fU, &targets[count]);
			}
			break;
		default:
			break;
		}

		ext = false;
		if (found) {
			count++;
		}
	}

	return count;
}

/* Whether the packet at pc can trap, e.g. to read or change IE */
static bool packet_traps(uint32_t pc)
{
	uint8_t align;

	for (size_t i = 0; i < MAX_PACKET_WORDS; i++) {
		uint32_t addr = pc + (i * sizeof(uint32_t));
		uint32_t w;

		if (!gdb_mem_can_read(addr, sizeof(uint32_t), &align)) {
			return true;
		}

		w = *(volatile uint32_t *)addr;
		/* trap0, trap1, pause */
		if ((w & 0xff000000U) == 0x54000000U) {
			return true;
		}

		if ((PARSE_BITS(w) == PARSE_PKT_END) || (PARSE_BITS(w) == PARSE_DUPLEX)) {
			break;
		}
	}

	return false;
}

/* Returns true if every target that does not already trap was patched. */
static bool step_insert(uint32_t pc)
{
	uint32_t targets[MAX_STEP_TARGETS];
	size_t count = step_targets(pc, targets);
	bool all = true;

	for (size_t i = 0; i < count; i++) {
		uint32_t t = targets[i];
		struct hexagon_gdb_bp *bp = &step_bps[step_bp_count];

		/* Breakpoints there trap anyway, but the one at pc. */
		if (((t != pc) && bp_site(t)) || (bp_find(step_bps, step_bp_count, t) != NULL)) {
			continue;
		}

		/* A target at pc would trap before the packet runs. */
		if ((t == pc) || !is_text(t) || !insn_patch(t, &bp->insn)) {
			all = false;
			continue;
		}

		bp->addr = t;
		bp->patch = t;
		step_bp_count++;
	}

	return all;
}

static void step_remove(void)
{
	while (step_bp_count > 0U) {
		step_bp_count--;
		insn_restore(&step_bps[step_bp_count]);
		step_bps[step_bp_count].addr = 0U;
	}
}

/*
 * Step the packet at pc with interrupts masked, so the next stop is not
 * in an ISR. Packets that trap may read or change IE, so they run
 * unmasked, as does any step that might not stop again. Returns true if
 * the step can stop.
 */
static bool step_arm(struct event_context *ctx, uint32_t pc)
{
	bool traps = packet_traps(pc);
	bool stops;

	if (IS_ENABLED(CONFIG_HEXAGON_GDBSTUB_HW_STEP) && !traps) {
		ctx->gsr |= GSR_SS;
		step_hw = true;
		stops = true;
	} else {
		stops = step_insert(pc);
	}

	if (stops && !traps) {
		step_saved_ie = ctx->gsr & GSR_IE;
		ctx->gsr &= ~GSR_IE;
	}

	return step_hw || (step_bp_count > 0U);
}

static void step_disarm(struct event_context *ctx)
{
	step_remove();
	ctx->gsr = (ctx->gsr & ~GSR_SS) | step_saved_ie;
	step_saved_ie = 0U;
	step_hw = false;
	step_silent = false;
}

/* Registers saved in an event context */
static void ctx_to_regs(uint32_t *regs, const struct event_context *ctx, uint32_t pc)
{
	struct arch_esf esf;
	bool user = (ctx->gsr & GSR_UM) != 0U;

	z_hexagon_esf_from_ctx(&esf, HEXAGON_EVENT_TRAP0, ctx);
	memcpy(regs, &esf, HEXAGON_GDB_PC * sizeof(uint32_t));

	regs[HEXAGON_GDB_SP] = user ? ctx->gosp : ctx->sp;
	regs[HEXAGON_GDB_FP] = event_frame((struct event_context *)ctx)[0];
	regs[HEXAGON_GDB_PC] = pc;
	regs[HEXAGON_GDB_P3_0] = ctx->pred_regs;
	regs[HEXAGON_GDB_SA0] = ctx->sa0;
	regs[HEXAGON_GDB_LC0] = ctx->lc0;
	regs[HEXAGON_GDB_SA1] = ctx->sa1;
	regs[HEXAGON_GDB_LC1] = ctx->lc1;
	regs[HEXAGON_GDB_M0] = ctx->m0;
	regs[HEXAGON_GDB_M1] = ctx->m1;
	regs[HEXAGON_GDB_USR] = ctx->usr;
	regs[HEXAGON_GDB_GELR] = ctx->gelr;
	regs[HEXAGON_GDB_GSR] = ctx->gsr;
	regs[HEXAGON_GDB_GOSP] = ctx->gosp;
	regs[HEXAGON_GDB_BADVA] = ctx->badva;
}

static void regs_from_ctx(const struct event_context *ctx, uint32_t pc)
{
	uint32_t *regs = debug_ctx.regs;

	ctx_to_regs(regs, ctx, pc);
	stop_user = (ctx->gsr & GSR_UM) != 0U;
	__asm__ volatile("%0 = ugp" : "=r"(regs[HEXAGON_GDB_UGP]));
	__asm__ volatile("%0 = gp" : "=r"(regs[HEXAGON_GDB_GP]));
	__asm__ volatile("%0 = cs0" : "=r"(regs[HEXAGON_GDB_CS0]));
	__asm__ volatile("%0 = cs1" : "=r"(regs[HEXAGON_GDB_CS1]));
	/* Not counted for guests by HVM, which reads them as 0 */
	__asm__ volatile("%0 = upcyclelo" : "=r"(regs[HEXAGON_GDB_UPCYCLELO]));
	__asm__ volatile("%0 = upcyclehi" : "=r"(regs[HEXAGON_GDB_UPCYCLEHI]));
	__asm__ volatile("%0 = pktcountlo" : "=r"(regs[HEXAGON_GDB_PKTCOUNTLO]));
	__asm__ volatile("%0 = pktcounthi" : "=r"(regs[HEXAGON_GDB_PKTCOUNTHI]));
	__asm__ volatile("%0 = framelimit" : "=r"(regs[HEXAGON_GDB_FRAMELIMIT]));
	__asm__ volatile("%0 = framekey" : "=r"(regs[HEXAGON_GDB_FRAMEKEY]));
	__asm__ volatile("%0 = utimerlo" : "=r"(regs[HEXAGON_GDB_UTIMERLO]));
	__asm__ volatile("%0 = utimerhi" : "=r"(regs[HEXAGON_GDB_UTIMERHI]));
}

#ifdef CONFIG_MULTITHREADING
/* EVENT_EXIT context switch return addresses, see event_handlers.S. */
extern const uintptr_t z_hexagon_event_switch_ret[];

static bool is_event_switch_ret(uint32_t lr)
{
	for (const uintptr_t *ret = z_hexagon_event_switch_ret; *ret != 0U; ret++) {
		if (*ret == lr) {
			return true;
		}
	}

	return false;
}

/*
 * A switched out thread has callee-saved registers in its switch context.
 * One preempted by an event has all of them in the event context, with
 * the event frame at the saved FP.
 */
bool arch_gdb_thread_ctx(const struct k_thread *thread, struct gdb_ctx *ctx)
{
	const _callee_saved_t *cs = &thread->callee_saved;

	/* Running, or switching, on another CPU */
	if (thread->switch_handle == NULL) {
		return false;
	}

	memset(ctx->regs, 0, sizeof(ctx->regs));

	if (is_event_switch_ret(cs->r31_lr)) {
		const struct event_context *ectx =
			(const void *)(cs->r30_fp - EVENT_CTX_SIZE);

		ctx_to_regs(ctx->regs, ectx, ectx->gelr);
	} else {
		BUILD_ASSERT(offsetof(_callee_saved_t, r27) - offsetof(_callee_saved_t, r16) ==
			     (HEXAGON_GDB_R27 - HEXAGON_GDB_R16) * sizeof(uint32_t));
		memcpy(&ctx->regs[HEXAGON_GDB_R16], &cs->r16,
		       (HEXAGON_GDB_R27 - HEXAGON_GDB_R16 + 1U) * sizeof(uint32_t));
		ctx->regs[HEXAGON_GDB_SP] = cs->r29_sp;
		ctx->regs[HEXAGON_GDB_FP] = cs->r30_fp;
		ctx->regs[HEXAGON_GDB_LR] = cs->r31_lr;
		ctx->regs[HEXAGON_GDB_PC] = cs->r31_lr;
	}

#ifdef CONFIG_THREAD_LOCAL_STORAGE
	ctx->regs[HEXAGON_GDB_UGP] = cs->ugp;
#endif
#ifdef CONFIG_USERSPACE
	ctx->regs[HEXAGON_GDB_GOSP] = cs->gosp;
#endif
	__asm__ volatile("%0 = gp" : "=r"(ctx->regs[HEXAGON_GDB_GP]));
	ctx->exception = debug_ctx.exception;

	return true;
}
#endif

static void regs_to_ctx(struct event_context *ctx)
{
	const uint32_t *regs = debug_ctx.regs;

	for (size_t i = 0; i < 8U; i++) {
		uint32_t *pair = &ctx->r0_r1[0] + (i * 2U);

		pair[0] = regs[i * 2U];
		pair[1] = regs[(i * 2U) + 1U];
	}

	memcpy(ctx->r16_r27, &regs[HEXAGON_GDB_R16], sizeof(ctx->r16_r27));
	ctx->r28 = regs[HEXAGON_GDB_R28];
	if (!stop_user) {
		ctx->sp = regs[HEXAGON_GDB_SP];
	}
	event_frame(ctx)[0] = regs[HEXAGON_GDB_FP];
	event_frame(ctx)[1] = regs[HEXAGON_GDB_LR];
	ctx->link_reg = regs[HEXAGON_GDB_LR];
	ctx->gelr = regs[HEXAGON_GDB_PC];
	ctx->pred_regs = regs[HEXAGON_GDB_P3_0];
	ctx->sa0 = regs[HEXAGON_GDB_SA0];
	ctx->lc0 = regs[HEXAGON_GDB_LC0];
	ctx->sa1 = regs[HEXAGON_GDB_SA1];
	ctx->lc1 = regs[HEXAGON_GDB_LC1];
	ctx->m0 = regs[HEXAGON_GDB_M0];
	ctx->m1 = regs[HEXAGON_GDB_M1];
	ctx->usr = regs[HEXAGON_GDB_USR];
	__asm__ volatile("ugp = %0" : : "r"(regs[HEXAGON_GDB_UGP]));
	__asm__ volatile("gp = %0" : : "r"(regs[HEXAGON_GDB_GP]));
	__asm__ volatile("cs0 = %0" : : "r"(regs[HEXAGON_GDB_CS0]));
	__asm__ volatile("cs1 = %0" : : "r"(regs[HEXAGON_GDB_CS1]));
}

/* Report the stop at pc with signal sig, and resume as the debugger says. */
static void gdb_enter(struct event_context *ctx, uint32_t pc, unsigned int sig)
{
	uint32_t stop_pc = pc;
	bool watch_defer;

	in_stub = true;
	watch_uninstall();
	text_set_writable(true);
	step_disarm(ctx);
	bps_remove();
	regs_from_ctx(ctx, pc);

	debug_ctx.exception = sig;
	step_pending = false;
	resume_sig = 0U;
	(void)z_gdb_main_loop(&debug_ctx);

	regs_to_ctx(ctx);
	pc = debug_ctx.regs[HEXAGON_GDB_PC];

	/*
	 * Continuing from a breakpoint, or from the access of a watchpoint,
	 * steps over it first.
	 */
	watch_defer = (stop_wp != NULL) && (pc == stop_pc);
	if (step_pending || bp_site(pc) || watch_defer) {
		step_silent = step_arm(ctx, pc) && !step_pending;
	}

	bps_insert(pc);
	text_set_writable(false);
	if (!watch_defer) {
		watch_install();
	}
	in_stub = false;
}

/* Finish stepping over a breakpoint: insert it and resume at pc. */
static void step_over_done(struct event_context *ctx, uint32_t pc)
{
	text_set_writable(true);
	step_disarm(ctx);
	bps_insert(0U);
	text_set_writable(false);
	watch_install();
	ctx->gelr = pc;
}

/* Step over an access to a watched page outside the watched ranges. */
static void watch_step_over(struct event_context *ctx)
{
	uint32_t pc = ctx->gelr;

	watch_uninstall();
	text_set_writable(true);
	step_silent = step_arm(ctx, pc);
	text_set_writable(false);
}

bool z_hexagon_gdb_trap(struct event_context *ctx)
{
	uint32_t cause = ctx->gsr & GSR_CAUSE_MASK;
	uint32_t pc = ctx->gelr;
	uint32_t trap_pc = pc - sizeof(uint32_t);

	if (cause == HEXAGON_GDB_ABORT_CAUSE) {
		gdb_enter(ctx, pc, GDB_EXCEPTION_ABORT);
		return true;
	}

	if (cause != HEXAGON_GDB_BREAK_CAUSE) {
		return false;
	}

	/*
	 * Stopped at a breakpoint: report its address and resume there once
	 * it is removed. Other trap0(#0xdb) resume after the trap.
	 */
	if (bp_inserted(trap_pc) != NULL) {
		pc = trap_pc;
	} else if (bp_find(step_bps, step_bp_count, trap_pc) != NULL) {
		if (step_silent) {
			step_over_done(ctx, trap_pc);
			return true;
		}

		pc = trap_pc;
	} else {
		/* Not ours, e.g. arch_gdb_init() */
	}

	gdb_enter(ctx, pc, GDB_EXCEPTION_BREAKPOINT);

	return true;
}

static unsigned int fault_signal(unsigned int event_num, uint32_t cause)
{
	if (event_num == HEXAGON_EVENT_MACHINE_CHECK) {
		return GDB_EXCEPTION_MEMORY_FAULT;
	}

	if (event_num == HEXAGON_EVENT_DEBUG) {
		return GDB_EXCEPTION_BREAKPOINT;
	}

	switch (cause) {
	case CAUSE_BUS_ERROR:
	case CAUSE_MISALIGNED_PC:
	case CAUSE_MISALIGNED_LD:
	case CAUSE_MISALIGNED_ST:
		return GDB_EXCEPTION_MEMORY_FAULT;
	case CAUSE_EXEC_PROT:
	case CAUSE_USER_EXEC:
	case CAUSE_STACK_LIMIT:
		return GDB_EXCEPTION_INVALID_MEMORY;
	default:
		break;
	}

	if ((cause >= CAUSE_READ_PROT) && (cause <= CAUSE_USER_STORE)) {
		return GDB_EXCEPTION_INVALID_MEMORY;
	}

	/* Invalid packet, privilege and unknown causes */
	return GDB_EXCEPTION_INVALID_INSTRUCTION;
}

bool z_hexagon_gdb_fault(unsigned int event_num, struct event_context *ctx)
{
	uint32_t cause = ctx->gsr & GSR_CAUSE_MASK;
	unsigned int sig = fault_signal(event_num, cause);

	if (!z_gdb_attached() || in_stub) {
		return false;
	}

	/* GELR is the next packet */
	if ((event_num == HEXAGON_EVENT_DEBUG) && step_hw && step_silent) {
		step_over_done(ctx, ctx->gelr);
		return true;
	}

	if (watch_installed && (event_num == HEXAGON_EVENT_GENERAL_EXCEPTION) &&
	    ((cause == CAUSE_READ_PROT) || (cause == CAUSE_WRITE_PROT)) &&
	    watch_page(ctx->badva)) {
		const struct hexagon_gdb_wp *wp = watch_hit(cause, ctx->badva);

		if (wp == NULL) {
			watch_step_over(ctx);
			return true;
		}

#if MAX_WATCHPOINTS > 0
		stop_wp = wp;
#endif
		sig = GDB_EXCEPTION_BREAKPOINT;
	}

	/* GELR is the faulting packet, so resuming retries it. */
	gdb_enter(ctx, ctx->gelr, sig);
#if MAX_WATCHPOINTS > 0
	stop_wp = NULL;
#endif

	return resume_sig == 0U;
}

#ifdef CONFIG_GDBSTUB_INTERRUPT
struct event_context *z_hexagon_gdb_irq_ctx;

/* Interrupts run with IE clear, so the stub is not entered again. */
void arch_gdb_interrupt(void)
{
	struct event_context *ctx = z_hexagon_gdb_irq_ctx;

	if ((ctx != NULL) && !in_stub) {
		gdb_enter(ctx, ctx->gelr, GDB_EXCEPTION_INTERRUPT);
	}
}
#endif

void z_hexagon_gdb_abort(unsigned int reason)
{
	register uint32_t r0 __asm__("r0") = reason;

	if (z_gdb_attached()) {
		__asm__ volatile("trap0(#0xdc)" : : "r"(r0) : "memory");
	}
}

size_t arch_gdb_stop_info(struct gdb_ctx *ctx, char *buf, size_t buflen)
{
	char desc[48];
	size_t n;
	int len;

	const char *sig;

	switch (ctx->exception) {
	case GDB_EXCEPTION_BREAKPOINT:
		if (stop_wp == NULL) {
			return 0;
		}

		len = snprintf(buf, buflen, "%swatch:%08x;",
			       (stop_wp->type == 3U)   ? "r"
			       : (stop_wp->type == 4U) ? "a"
						       : "",
			       stop_wp->addr);

		return ((len < 0) || ((size_t)len >= buflen)) ? 0U : (size_t)len;
	case GDB_EXCEPTION_INVALID_INSTRUCTION:
		sig = "SIGILL";
		break;
	case GDB_EXCEPTION_MEMORY_FAULT:
		sig = "SIGBUS";
		break;
	case GDB_EXCEPTION_INVALID_MEMORY:
		sig = "SIGSEGV";
		break;
	case GDB_EXCEPTION_ABORT:
		len = snprintf(desc, sizeof(desc), "SIGABRT: fatal error %u",
			       ctx->regs[HEXAGON_GDB_R0]);
		sig = NULL;
		break;
	default:
		return 0;
	}

	if (sig != NULL) {
		len = snprintf(desc, sizeof(desc), "%s: cause 0x%02x, badva 0x%08x", sig,
			       ctx->regs[HEXAGON_GDB_GSR] & GSR_CAUSE_MASK,
			       ctx->regs[HEXAGON_GDB_BADVA]);
	}

	if ((len < 0) || ((size_t)len >= sizeof(desc)) ||
	    (buflen < (sizeof("description:;") + (2U * (size_t)len)))) {
		return 0;
	}

	n = (size_t)snprintf(buf, buflen, "description:");
	n += bin2hex((const uint8_t *)desc, (size_t)len, buf + n, buflen - n);
	buf[n] = ';';

	return n + 1U;
}

void arch_gdb_resume_signal(struct gdb_ctx *ctx, uint8_t sig)
{
	ARG_UNUSED(ctx);

	resume_sig = sig;
}

void arch_gdb_detach(void)
{
	/* Removed while the stub runs: forget them. */
	for (size_t i = 0; i < ARRAY_SIZE(breakpoints); i++) {
		breakpoints[i].addr = 0U;
	}

	watch_forget();
}

void arch_gdb_kill(void)
{
	hexagon_vm_stop(VM_STOP_POWEROFF);
}

void arch_gdb_init(void)
{
	__asm__ volatile("trap0(#0xdb)" ::: "memory");
}

void arch_gdb_continue(void)
{
	step_pending = false;
}

void arch_gdb_step(void)
{
	step_pending = true;
}

size_t arch_gdb_reg_readall(struct gdb_ctx *ctx, uint8_t *buf, size_t buflen)
{
	if (buflen < ((sizeof(ctx->regs) * 2U) + 1U)) {
		return 0;
	}

	return bin2hex((const uint8_t *)ctx->regs, sizeof(ctx->regs), buf, buflen);
}

size_t arch_gdb_reg_writeall(struct gdb_ctx *ctx, uint8_t *hex, size_t hexlen)
{
	uint32_t regs[HEXAGON_GDB_NUM_REGS];

	if (hexlen != (sizeof(regs) * 2U)) {
		return 0;
	}

	if (hex2bin(hex, hexlen, (uint8_t *)regs, sizeof(regs)) == 0U) {
		return 0;
	}

	/* Read-only registers are ignored. */
	for (uint32_t i = 0; i < HEXAGON_GDB_NUM_REGS; i++) {
		if (reg_writable(i)) {
			ctx->regs[i] = regs[i];
		}
	}

	return hexlen;
}

size_t arch_gdb_reg_readone(struct gdb_ctx *ctx, uint8_t *buf, size_t buflen, uint32_t regno)
{
	if ((regno >= HEXAGON_GDB_NUM_REGS) || (buflen < ((sizeof(uint32_t) * 2U) + 1U))) {
		return 0;
	}

	return bin2hex((const uint8_t *)&ctx->regs[regno], sizeof(uint32_t), buf, buflen);
}

size_t arch_gdb_reg_writeone(struct gdb_ctx *ctx, uint8_t *hex, size_t hexlen, uint32_t regno)
{
	if ((regno >= HEXAGON_GDB_NUM_REGS) || !reg_writable(regno) ||
	    (hexlen != (sizeof(uint32_t) * 2U))) {
		return 0;
	}

	return hex2bin(hex, hexlen, (uint8_t *)&ctx->regs[regno], sizeof(uint32_t));
}

int arch_gdb_add_breakpoint(struct gdb_ctx *ctx, uint8_t type, uintptr_t addr, uint32_t kind)
{
	struct hexagon_gdb_bp *bp = NULL;
	uint32_t patch;
	uint8_t align;

	ARG_UNUSED(ctx);
	ARG_UNUSED(kind);

	if ((type >= 2U) && (type <= 4U)) {
		return watch_add(type, addr, kind);
	}

	/* Hardware breakpoints are software ones: HVM has no debug registers. */
	if ((type != 0U) && (type != 1U)) {
		return -2;
	}

	if ((addr == 0U) || ((addr & 0x3U) != 0U)) {
		return -1;
	}

	if (bp_find(breakpoints, ARRAY_SIZE(breakpoints), addr) != NULL) {
		return 0;
	}

	for (size_t i = 0; (bp == NULL) && (i < ARRAY_SIZE(breakpoints)); i++) {
		if (breakpoints[i].addr == 0U) {
			bp = &breakpoints[i];
		}
	}

	/* Packets outside text cannot be delimited. */
	patch = is_text(addr) ? packet_start(addr) : addr;
	if ((bp == NULL) ||
	    (!is_text(patch) && !gdb_mem_can_write(patch, sizeof(uint32_t), &align))) {
		return -1;
	}

	/* Inserted on resume */
	bp->addr = addr;
	bp->patch = patch;
	bp->inserted = false;

	return 0;
}

int arch_gdb_remove_breakpoint(struct gdb_ctx *ctx, uint8_t type, uintptr_t addr, uint32_t kind)
{
	struct hexagon_gdb_bp *bp;

	ARG_UNUSED(ctx);
	ARG_UNUSED(kind);

	if ((type >= 2U) && (type <= 4U)) {
		return watch_remove(type, addr, kind);
	}

	if ((type != 0U) && (type != 1U)) {
		return -2;
	}

	bp = bp_find(breakpoints, ARRAY_SIZE(breakpoints), addr);
	if (bp == NULL) {
		return -1;
	}

	/* Not inserted while the stub runs */
	bp->addr = 0U;

	return 0;
}

void arch_gdb_post_memory_write(uintptr_t addr, size_t len, uint8_t align)
{
	ARG_UNUSED(align);

	(void)hexagon_vm_cache_idsync(addr, len);
}

static const char *const reg_names[] = {
	[HEXAGON_GDB_PC] = "pc",
	[HEXAGON_GDB_P3_0] = "p3_0",
	[HEXAGON_GDB_SA0] = "sa0",
	[HEXAGON_GDB_LC0] = "lc0",
	[HEXAGON_GDB_SA1] = "sa1",
	[HEXAGON_GDB_LC1] = "lc1",
	[HEXAGON_GDB_M0] = "m0",
	[HEXAGON_GDB_M1] = "m1",
	[HEXAGON_GDB_USR] = "usr",
	[HEXAGON_GDB_UGP] = "ugp",
	[HEXAGON_GDB_GP] = "gp",
	[HEXAGON_GDB_CS0] = "cs0",
	[HEXAGON_GDB_CS1] = "cs1",
	[HEXAGON_GDB_UPCYCLELO] = "upcyclelo",
	[HEXAGON_GDB_UPCYCLEHI] = "upcyclehi",
	[HEXAGON_GDB_FRAMELIMIT] = "framelimit",
	[HEXAGON_GDB_FRAMEKEY] = "framekey",
	[HEXAGON_GDB_PKTCOUNTLO] = "pktcountlo",
	[HEXAGON_GDB_PKTCOUNTHI] = "pktcounthi",
	[HEXAGON_GDB_UTIMERLO] = "utimerlo",
	[HEXAGON_GDB_UTIMERHI] = "utimerhi",
	[HEXAGON_GDB_GELR] = "gelr",
	[HEXAGON_GDB_GSR] = "gsr",
	[HEXAGON_GDB_GOSP] = "gosp",
	[HEXAGON_GDB_BADVA] = "gbadva",
};

/* DWARF numbers used by the Hexagon toolchain */
static const uint8_t reg_dwarf[] = {
	[HEXAGON_GDB_PC] = 76,
	[HEXAGON_GDB_P3_0] = 71,
	[HEXAGON_GDB_SA0] = 67,
	[HEXAGON_GDB_LC0] = 68,
	[HEXAGON_GDB_SA1] = 69,
	[HEXAGON_GDB_LC1] = 70,
	[HEXAGON_GDB_M0] = 73,
	[HEXAGON_GDB_M1] = 74,
	[HEXAGON_GDB_USR] = 75,
	[HEXAGON_GDB_UGP] = 77,
	[HEXAGON_GDB_GP] = 78,
	[HEXAGON_GDB_CS0] = 79,
	[HEXAGON_GDB_CS1] = 80,
	[HEXAGON_GDB_UPCYCLELO] = 81,
	[HEXAGON_GDB_UPCYCLEHI] = 82,
	[HEXAGON_GDB_FRAMELIMIT] = 83,
	[HEXAGON_GDB_FRAMEKEY] = 84,
	[HEXAGON_GDB_PKTCOUNTLO] = 85,
	[HEXAGON_GDB_PKTCOUNTHI] = 86,
	[HEXAGON_GDB_UTIMERLO] = 97,
	[HEXAGON_GDB_UTIMERHI] = 98,
	[HEXAGON_GDB_GELR] = 220,
	[HEXAGON_GDB_GSR] = 221,
	[HEXAGON_GDB_GOSP] = 222,
	[HEXAGON_GDB_BADVA] = 223,
};

static const char *reg_set(uint32_t regno)
{
	if (regno <= HEXAGON_GDB_PC) {
		return "General Purpose Registers";
	}

	if (regno < HEXAGON_GDB_GELR) {
		return "Control Registers";
	}

	return "Guest Registers";
}

size_t arch_gdb_host_info(char *buf, size_t buflen)
{
	static const char triple[] = "hexagon-unknown-unknown-elf";
	size_t n;
	int len;

	len = snprintf(buf, buflen, "triple:");
	if ((len < 0) || ((size_t)len >= buflen)) {
		return 0;
	}

	n = (size_t)len;
	n += bin2hex((const uint8_t *)triple, strlen(triple), buf + n, buflen - n);

	len = snprintf(buf + n, buflen - n,
		       ";ptrsize:4;endian:little;watchpoint_exceptions_received:before;");
	if ((len < 0) || ((size_t)len >= (buflen - n))) {
		return 0;
	}

	return n + (size_t)len;
}

size_t arch_gdb_reg_info(uint32_t regno, char *buf, size_t buflen)
{
	const char *generic = NULL;
	char name[12];
	uint32_t dwarf;
	int len;

	if (regno >= HEXAGON_GDB_NUM_REGS) {
		return 0;
	}

	if (regno < HEXAGON_GDB_PC) {
		(void)snprintf(name, sizeof(name), "r%u", regno);
		dwarf = regno;
	} else {
		(void)snprintf(name, sizeof(name), "%s", reg_names[regno]);
		dwarf = reg_dwarf[regno];
	}

	switch (regno) {
	case HEXAGON_GDB_SP:
		generic = "sp";
		break;
	case HEXAGON_GDB_FP:
		generic = "fp";
		break;
	case HEXAGON_GDB_LR:
		generic = "ra";
		break;
	case HEXAGON_GDB_PC:
		generic = "pc";
		break;
	default:
		break;
	}

	len = snprintf(buf, buflen,
		       "name:%s;bitsize:32;offset:%u;encoding:uint;format:hex;"
		       "set:%s;dwarf:%u;%s%s%s",
		       name, regno * 4U, reg_set(regno), dwarf,
		       (generic != NULL) ? "generic:" : "",
		       (generic != NULL) ? generic : "", (generic != NULL) ? ";" : "");

	if ((len < 0) || ((size_t)len >= buflen)) {
		return 0;
	}

	return (size_t)len;
}
