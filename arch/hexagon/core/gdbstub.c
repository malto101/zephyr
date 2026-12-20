/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/debug/gdbstub.h>
#include <zephyr/linker/linker-defs.h>
#include <zephyr/sys/util.h>
#include <kernel_internal.h>
#include <hexagon_vm.h>
#include <hexagon_gdbstub.h>
#include <event_context.h>
#ifdef CONFIG_HEXAGON_MMU
#include <hexagon_mmu.h>
#endif
#ifdef CONFIG_HEXAGON_HVX
#include <hexagon_hvx.h>
#endif

#define GSR_CAUSE      GENMASK(7, 0)
#define GSR_SS         BIT(29)
#define GSR_IE         BIT(30)
#define GSR_UM         BIT(31)

/* HVM general exception causes, GSR.CAUSE */
#define CAUSE_BUS_ERROR     0x01U
#define CAUSE_FETCH_NO_X    0x11U
#define CAUSE_FETCH_NO_UX   0x12U
#define CAUSE_NO_COPROC     0x16U
#define CAUSE_PC_MISALIGNED 0x1eU
#define CAUSE_MISALIGNED_LD 0x20U
#define CAUSE_MISALIGNED_ST 0x21U
#define CAUSE_NO_READ       0x22U
#define CAUSE_NO_WRITE      0x23U
#define CAUSE_NO_UREAD      0x24U
#define CAUSE_NO_UWRITE     0x25U
#define CAUSE_STACK_LIMIT   0x27U

/* trap0 immediates of lldb breakpoints and fatal error stops */
#define BREAK_CAUSE 0xdbU
#define ABORT_CAUSE 0xdcU
#define GDB_SIGABRT 6U

/* Packet parse bits, 15:14 of each instruction word */
#define PARSE_MASK     GENMASK(15, 14)
#define PARSE_BITS(w)  FIELD_GET(PARSE_MASK, (w))
#define PARSE_DUPLEX   0x0U
#define PARSE_LOOP_END 0x2U
#define PARSE_PKT_END  0x3U
#define ICLASS(w)      FIELD_GET(GENMASK(31, 28), (w))
#define INSN_RS(w)     FIELD_GET(GENMASK(20, 16), (w))

#define ICLASS_EXTENDER 0x0U
#define ICLASS_CJ       0x1U
#define ICLASS_NCJ      0x2U
#define ICLASS_J        0x5U
#define ICLASS_CR       0x6U
#define ICLASS_LD       0x9U

/* Opcodes, under their masks */
#define OP_TRAP_MASK        GENMASK(31, 24)
#define OP_TRAP             0x54000000U /* trap0, trap1, pause */
#define OP_JUMP_MASK        GENMASK(31, 26)
#define OP_JUMP             0x58000000U /* jump, call */
#define OP_JUMPR            0x50000000U /* jumpr, callr */
#define OP_COND_JUMP_MASK   GENMASK(31, 25)
#define OP_COND_JUMP        0x5c000000U /* if (Pu) jump, call */
#define OP_CMP0_JUMP_MASK   GENMASK(31, 24)
#define OP_CMP0_JUMP        0x61000000U /* if (Rs cmp #0) jump */
#define OP_DEALLOC_RET_MASK GENMASK(31, 21)
#define OP_DEALLOC_RET      0x96000000U

/* Duplex sub-instructions jumpr r31 and dealloc_return, any condition */
#define DUPLEX_LO       GENMASK(12, 0)
#define DUPLEX_HI       GENMASK(28, 16)
#define SUB_RET_MASK    GENMASK(12, 3)
#define SUB_JUMPR_LR    0x1fc0U
#define SUB_DEALLOC_RET 0x1f40U

/* Constant extender, bits 31:6 of the next immediate */
#define EXT_LOW_MASK GENMASK(5, 0)

/* trap0(#imm) as a single-instruction packet */
#define TRAP0_INSN(imm)                                                                \
	(OP_TRAP | FIELD_PREP(PARSE_MASK, PARSE_PKT_END) |                             \
	 FIELD_PREP(GENMASK(12, 8), (imm) >> 3) | FIELD_PREP(GENMASK(4, 2), (imm)))
#define BREAK_INSN TRAP0_INSN(BREAK_CAUSE)

#define MAX_PACKET_WORDS 4U
#define MAX_BREAKPOINTS  8U
/* Fall-through, two loop ends, three words and a duplex */
#define MAX_STEP_TARGETS 8U

/* Breakpoint types of the Z and z packets */
enum gdb_bp_type {
	BP_SW = 0,
	BP_HW = 1,
	WP_WRITE = 2,
	WP_READ = 3,
	WP_ACCESS = 4,
};

/* arch_gdb_add_breakpoint() and arch_gdb_remove_breakpoint() results */
#define BP_OK          0
#define BP_ERROR       (-1)
#define BP_UNSUPPORTED (-2)

struct hexagon_gdb_bp {
	/* Requested address */
	uint32_t addr;
	/* Start of the packet holding addr */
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
/* Stopped in user mode, with the SP in GOSP */
static bool stop_user;
/* arch_gdb_init() has run */
static bool stub_ready;
/* The step only steps over a breakpoint */
static bool step_silent;
/* Faults in the stub are fatal */
static bool in_stub;
/* Signal of the last resume packet */
static uint8_t resume_sig;

const struct gdb_mem_region gdb_mem_region_array[] = {
	{
		.start = CONFIG_SRAM_BASE_ADDRESS,
		.end = CONFIG_SRAM_BASE_ADDRESS + KB(CONFIG_SRAM_SIZE) - 1U,
		.attributes = GDB_MEM_REGION_RW,
		.alignment = 1,
	},
};

const size_t gdb_mem_num_regions = ARRAY_SIZE(gdb_mem_region_array);

/* r0-r15 are the start of the event context, r16-r27 are contiguous. */
BUILD_ASSERT(offsetof(struct event_context, r0_r1) == 0U);
BUILD_ASSERT(offsetof(struct event_context, pred_regs) == (HEXAGON_GDB_R16 * sizeof(uint32_t)));
BUILD_ASSERT(sizeof(((struct event_context *)0)->r16_r27) ==
	     ((HEXAGON_GDB_R28 - HEXAGON_GDB_R16) * sizeof(uint32_t)));

/* Registers up to CS1 are written back, except the user SP, kept in GOSP. */
static bool reg_writable(uint32_t regno)
{
	if ((regno == HEXAGON_GDB_SP) && stop_user) {
		return false;
	}

	return (regno <= HEXAGON_GDB_CS1);
}

/* FP and LR as pushed by EVENT_ENTRY, and popped by EVENT_EXIT */
static uint32_t *event_frame(const struct event_context *ctx)
{
	return (uint32_t *)((uintptr_t)ctx + EVENT_CTX_SIZE);
}

static bool insn_ends_packet(uint32_t w)
{
	return (PARSE_BITS(w) == PARSE_PKT_END) || (PARSE_BITS(w) == PARSE_DUPLEX);
}

static bool is_text(uint32_t addr)
{
	return (addr >= (uintptr_t)__text_region_start) &&
	       (addr < (uintptr_t)__text_region_end) && IS_ALIGNED(addr, sizeof(uint32_t));
}

/* Start of the packet holding the text word at addr */
static uint32_t packet_start(uint32_t addr)
{
	uint32_t start = addr;

	for (size_t i = 1; i < MAX_PACKET_WORDS; i++) {
		uint32_t prev = start - sizeof(uint32_t);

		/* The previous word ends a packet, or is part of this one. */
		if (!is_text(prev) || insn_ends_packet(*(volatile uint32_t *)prev)) {
			break;
		}

		start = prev;
	}

	return start;
}

#ifdef CONFIG_HEXAGON_MMU
#define LINEAR_PAGE_SHIFT 12U
#define LINEAR_VPN        GENMASK(19, 0)
#define LINEAR_SIZE       GENMASK(23, 20)
#define LINEAR_PPN        GENMASK(23, 0)

static uint32_t linear_base(const struct hexagon_linear_entry *e)
{
	return FIELD_GET(LINEAR_VPN, e->high) << LINEAR_PAGE_SHIFT;
}

static uint32_t linear_block(uint32_t size_class)
{
	return KB(4) << (2U * size_class);
}

static bool text_writable;

/* Make text in the kernel map writable for patching */
static void text_set_writable(bool writable)
{
	uintptr_t start = ROUND_DOWN((uintptr_t)__text_region_start, CONFIG_MMU_PAGE_SIZE);
	uintptr_t end = (uintptr_t)__text_region_end;

	if (writable == text_writable) {
		return;
	}

	for (struct hexagon_linear_entry *e = hexagon_fixed_tail; (e->low != 0U) || (e->high != 0U);
	     e++) {
		uint32_t xwru = hexagon_linear_entry_xwru(e);

		if (((e->high & __HVM_LINEAR_CHAIN) != 0U) || (linear_base(e) < start) ||
		    (linear_base(e) >= end) || ((xwru & __HVM_LINEAR_X) == 0U)) {
			continue;
		}

		hexagon_linear_entry_set_xwru(e, writable ? (xwru | __HVM_LINEAR_W)
							  : (xwru & ~__HVM_LINEAR_W));
	}

	(void)hexagon_vm_clrmap((void *)start, end - start);
	text_writable = writable;
}
#else
static inline void text_set_writable(bool writable)
{
	ARG_UNUSED(writable);
}
#endif

static bool insn_patch(uint32_t addr, uint32_t *orig)
{
	volatile uint32_t *p = (volatile uint32_t *)addr;
	uint8_t align;

	if (is_text(addr)) {
		text_set_writable(true);
	} else if (!IS_ALIGNED(addr, sizeof(uint32_t)) ||
		   !gdb_mem_can_write(addr, sizeof(uint32_t), &align)) {
		return false;
	}

	*orig = *p;
	*p = BREAK_INSN;
	(void)hexagon_vm_cache_idsync(addr, sizeof(uint32_t));

	return true;
}

static void insn_restore(const struct hexagon_gdb_bp *bp)
{
	if (is_text(bp->patch)) {
		text_set_writable(true);
	}

	*(volatile uint32_t *)bp->patch = bp->insn;
	(void)hexagon_vm_cache_idsync(bp->patch, sizeof(uint32_t));
}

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

#if defined(CONFIG_HEXAGON_MMU) && !defined(CONFIG_USERSPACE)
#define MAX_WATCHPOINTS 4U
/* A watchpoint is at most a page, so spans at most two */
#define MAX_WATCH_PAGES (2U * MAX_WATCHPOINTS)
#define WATCH_PAGE      CONFIG_MMU_PAGE_SIZE
/* Splitting an entry around a page takes at most 3 blocks per size */
#define WATCH_SPLITS    (MAX_WATCH_PAGES * 3U * __HVM_LINEAR_SIZE_16MB)
#define XWRU_ALL        (__HVM_LINEAR_X | __HVM_LINEAR_W | __HVM_LINEAR_R | __HVM_LINEAR_U)

/* The largest access, whose start BADVA is aligned to its size */
#ifdef CONFIG_HEXAGON_HVX
#define MAX_ACCESS HEXAGON_HVX_VLEN
#else
#define MAX_ACCESS sizeof(uint64_t)
#endif

struct hexagon_gdb_wp {
	uint32_t addr;
	uint32_t len;
	uint8_t type;
};

static struct hexagon_gdb_wp watchpoints[MAX_WATCHPOINTS];
/* Watched pages, then the splits of their kernel map entries, then a chain */
static struct hexagon_linear_entry watch_map[MAX_WATCH_PAGES + WATCH_SPLITS + 1U] __aligned(8);
static size_t watch_pages;
static bool watch_installed;
/* The watchpoint reported by the current stop */
static const struct hexagon_gdb_wp *stop_wp;

/* Map addr like kernel map entry k does, in a block of size class sz */
static void watch_entry_set(struct hexagon_linear_entry *e, const struct hexagon_linear_entry *k,
			    uint32_t addr, uint32_t sz, uint32_t xwru)
{
	uint32_t ppn = FIELD_GET(LINEAR_PPN, k->low) +
		       ((addr - linear_base(k)) >> LINEAR_PAGE_SHIFT);

	e->low = (k->low & ~LINEAR_PPN) | ppn;
	e->high = (k->high & ~(LINEAR_VPN | LINEAR_SIZE)) | FIELD_PREP(LINEAR_SIZE, sz) |
		  (addr >> LINEAR_PAGE_SHIFT);
	hexagon_linear_entry_set_xwru(e, hexagon_linear_entry_xwru(k) & xwru);
}

static bool watch_block_free(uint32_t addr, uint32_t size)
{
	for (size_t i = 0; i < watch_pages; i++) {
		if ((linear_base(&watch_map[i]) - addr) < size) {
			return false;
		}
	}

	return true;
}

static int watch_split(size_t *n, const struct hexagon_linear_entry *k)
{
	uint32_t end = hexagon_linear_entry_end(k);
	uint32_t addr = linear_base(k);

	while (addr != end) {
		uint32_t sz = FIELD_GET(LINEAR_SIZE, k->high);

		while ((sz > 0U) && (!IS_ALIGNED(addr, linear_block(sz)) ||
				     !watch_block_free(addr, linear_block(sz)))) {
			sz--;
		}

		if (watch_block_free(addr, linear_block(sz))) {
			/* Keep room for the chain */
			if (*n == (ARRAY_SIZE(watch_map) - 1U)) {
				return -1;
			}

			watch_entry_set(&watch_map[*n], k, addr, sz, XWRU_ALL);
			(*n)++;
		}
		addr += linear_block(sz);
	}

	return 0;
}

static int watch_build(void)
{
	size_t n;

	watch_pages = 0U;

	for (size_t i = 0; i < ARRAY_SIZE(watchpoints); i++) {
		const struct hexagon_gdb_wp *wp = &watchpoints[i];
		/* Write watchpoints leave the page readable */
		uint32_t xwru = (wp->type == WP_WRITE) ? __HVM_LINEAR_R : 0U;

		for (uint32_t page = ROUND_DOWN(wp->addr, WATCH_PAGE); page < (wp->addr + wp->len);
		     page += WATCH_PAGE) {
			n = 0U;
			while ((n < watch_pages) && (linear_base(&watch_map[n]) != page)) {
				n++;
			}

			if (n == watch_pages) {
				const struct hexagon_linear_entry *k =
					hexagon_linear_lookup(hexagon_kernel_map, page);

				watch_entry_set(&watch_map[n], k, page, __HVM_LINEAR_SIZE_4KB,
						xwru);
				watch_pages++;
			} else {
				uint32_t old = hexagon_linear_entry_xwru(&watch_map[n]);

				hexagon_linear_entry_set_xwru(&watch_map[n], old & xwru);
			}
		}
	}

	if (watch_pages == 0U) {
		return 0;
	}

	n = watch_pages;
	for (size_t i = 0; i < watch_pages; i++) {
		const struct hexagon_linear_entry *k =
			hexagon_linear_lookup(hexagon_kernel_map, linear_base(&watch_map[i]));
		bool done = false;

		for (size_t j = 0; (j < i) && !done; j++) {
			done = hexagon_linear_lookup(hexagon_kernel_map,
						     linear_base(&watch_map[j])) == k;
		}

		if (!done && (watch_split(&n, k) != 0)) {
			return -1;
		}
	}

	hexagon_linear_entry_set_chain(&watch_map[n], hexagon_kernel_map);

	return 0;
}

static void watch_install(void)
{
	if (watch_pages != 0U) {
		watch_installed = hexagon_vm_newmap(watch_map, VM_TRANS_TYPE_LINEAR,
						    VM_TLB_INVALIDATE_TRUE) == 0;
	}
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

static bool watch_page_ok(uint32_t page)
{
	uintptr_t image = ROUND_UP(MAX((uintptr_t)__text_region_end,
				       (uintptr_t)__rodata_region_end), WATCH_PAGE);

	if ((page < image) || (hexagon_linear_lookup(hexagon_kernel_map, page) == NULL)) {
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

static struct hexagon_gdb_wp *watch_find(uint8_t type, uint32_t addr, uint32_t len)
{
	for (size_t i = 0; i < ARRAY_SIZE(watchpoints); i++) {
		struct hexagon_gdb_wp *wp = &watchpoints[i];

		if ((wp->len == len) && (wp->addr == addr) && (wp->type == type)) {
			return wp;
		}
	}

	return NULL;
}

static int watch_add(uint8_t type, uint32_t addr, uint32_t len)
{
	struct hexagon_gdb_wp *slot;
	uint8_t align;

	if ((len == 0U) || (len > WATCH_PAGE) || !gdb_mem_can_write(addr, len, &align) ||
	    !watch_page_ok(ROUND_DOWN(addr, WATCH_PAGE)) ||
	    !watch_page_ok(ROUND_DOWN(addr + len - 1U, WATCH_PAGE))) {
		return BP_ERROR;
	}

	if (watch_find(type, addr, len) != NULL) {
		return BP_OK;
	}

	/* A free slot */
	slot = watch_find(0U, 0U, 0U);
	if (slot == NULL) {
		return BP_ERROR;
	}

	slot->addr = addr;
	slot->len = len;
	slot->type = type;

	if (watch_build() != 0) {
		*slot = (struct hexagon_gdb_wp){0};
		(void)watch_build();
		return BP_ERROR;
	}

	return BP_OK;
}

static int watch_remove(uint8_t type, uint32_t addr, uint32_t len)
{
	struct hexagon_gdb_wp *wp = watch_find(type, addr, len);

	if (wp == NULL) {
		return BP_ERROR;
	}

	*wp = (struct hexagon_gdb_wp){0};

	/* Fewer pages need no more splits. */
	(void)watch_build();

	return BP_OK;
}

static void watch_forget(void)
{
	memset(watchpoints, 0, sizeof(watchpoints));
	(void)watch_build();
}

/* The watchpoint a protection fault at badva hits, if any */
static const struct hexagon_gdb_wp *watch_hit(uint32_t cause, uint32_t badva)
{
	for (size_t i = 0; i < ARRAY_SIZE(watchpoints); i++) {
		const struct hexagon_gdb_wp *wp = &watchpoints[i];
		bool type_ok = (wp->type == WP_ACCESS) ||
			       ((wp->type == WP_WRITE) && (cause == CAUSE_NO_WRITE)) ||
			       ((wp->type == WP_READ) && (cause == CAUSE_NO_READ));
		/* The access may reach the end of its MAX_ACCESS block. */
		bool in = (badva < (wp->addr + wp->len)) &&
			  (wp->addr < (ROUND_DOWN(badva, MAX_ACCESS) + MAX_ACCESS));

		if ((wp->len != 0U) && type_ok && in) {
			return wp;
		}
	}

	return NULL;
}

static bool watch_page(uint32_t badva)
{
	for (size_t i = 0; i < watch_pages; i++) {
		if (linear_base(&watch_map[i]) == ROUND_DOWN(badva, WATCH_PAGE)) {
			return true;
		}
	}

	return false;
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

	return BP_UNSUPPORTED;
}

static inline int watch_remove(uint8_t type, uint32_t addr, uint32_t len)
{
	return watch_add(type, addr, len);
}

static inline void watch_forget(void)
{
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

#endif

static struct hexagon_gdb_bp *bp_find(struct hexagon_gdb_bp *bps, size_t count, uint32_t addr)
{
	for (size_t i = 0; i < count; i++) {
		if ((bps[i].addr == addr) && (addr != 0U)) {
			return &bps[i];
		}
	}

	return NULL;
}

/* PC-relative target, with bits 31:6 from a constant extender if any */
static uint32_t rel_target(uint32_t pc, uint32_t field, uint32_t bits, bool ext, uint32_t ext_val)
{
	if (ext) {
		return pc + (ext_val | (field & EXT_LOW_MASK));
	}

	return pc + (uint32_t)sign_extend(field << 2, (uint8_t)(bits - 1U));
}

/* dealloc_return loads the return address from Rs + 4, xor FRAMEKEY. */
static bool return_target(uint32_t rs, uint32_t *target)
{
	uint32_t addr = debug_ctx.regs[rs] + sizeof(uint32_t);
	uint8_t align;

	if (!IS_ALIGNED(addr, sizeof(uint32_t)) ||
	    !gdb_mem_can_read(addr, sizeof(uint32_t), &align)) {
		return false;
	}

	*target = *(volatile uint32_t *)addr ^ debug_ctx.regs[HEXAGON_GDB_FRAMEKEY];

	return true;
}

/* Duplex sub-instructions jumpr r31 and dealloc_return, with conditions */
static size_t duplex_target(uint32_t sub, uint32_t *target)
{
	if ((sub & SUB_RET_MASK) == SUB_JUMPR_LR) {
		*target = debug_ctx.regs[HEXAGON_GDB_LR];
		return 1;
	}

	if (((sub & SUB_RET_MASK) == SUB_DEALLOC_RET) && return_target(HEXAGON_GDB_FP, target)) {
		return 1;
	}

	return 0;
}

/* Target of the branch w at pc, if it is one */
static bool insn_target(uint32_t pc, uint32_t w, bool ext, uint32_t ext_val, uint32_t *target)
{
	uint32_t field;

	switch (ICLASS(w)) {
	case ICLASS_CJ:
	case ICLASS_NCJ:
		/* Compare and jump */
		field = (FIELD_GET(GENMASK(21, 20), w) << 7) | FIELD_GET(GENMASK(7, 1), w);
		*target = rel_target(pc, field, 11U, ext, ext_val);
		return true;
	case ICLASS_J:
		if ((w & OP_JUMP_MASK) == OP_JUMPR) {
			*target = debug_ctx.regs[INSN_RS(w)];
			return true;
		}

		if ((w & OP_JUMP_MASK) == OP_JUMP) {
			field = (FIELD_GET(GENMASK(24, 16), w) << 13) |
				FIELD_GET(GENMASK(13, 1), w);
			*target = rel_target(pc, field, 24U, ext, ext_val);
			return true;
		}

		if ((w & OP_COND_JUMP_MASK) == OP_COND_JUMP) {
			field = (FIELD_GET(GENMASK(23, 22), w) << 13) |
				(FIELD_GET(GENMASK(20, 16), w) << 8) |
				(FIELD_GET(BIT(13), w) << 7) | FIELD_GET(GENMASK(7, 1), w);
			*target = rel_target(pc, field, 17U, ext, ext_val);
			return true;
		}

		return false;
	case ICLASS_CR:
		if ((w & OP_CMP0_JUMP_MASK) != OP_CMP0_JUMP) {
			return false;
		}

		field = (FIELD_GET(BIT(21), w) << 12) | (FIELD_GET(BIT(13), w) << 11) |
			FIELD_GET(GENMASK(11, 1), w);
		*target = rel_target(pc, field, 15U, ext, ext_val);
		return true;
	case ICLASS_LD:
		return ((w & OP_DEALLOC_RET_MASK) == OP_DEALLOC_RET) &&
		       return_target(INSN_RS(w), target);
	default:
		return false;
	}
}

/* Every address the packet at pc may continue to, whatever the conditions */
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

		if (!gdb_mem_can_read(addr, sizeof(uint32_t), &align)) {
			break;
		}

		words[n] = *(volatile uint32_t *)addr;
		n++;

		if (insn_ends_packet(words[n - 1U])) {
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

		if (PARSE_BITS(w) == PARSE_DUPLEX) {
			count += duplex_target(FIELD_GET(DUPLEX_LO, w), &targets[count]);
			count += duplex_target(FIELD_GET(DUPLEX_HI, w), &targets[count]);
			continue;
		}

		if (ICLASS(w) == ICLASS_EXTENDER) {
			/* Constant extender for the next instruction */
			ext = true;
			ext_val = (FIELD_GET(GENMASK(27, 16), w) << 20) |
				  (FIELD_GET(GENMASK(13, 0), w) << 6);
			continue;
		}

		if (insn_target(pc, w, ext, ext_val, &targets[count])) {
			count++;
		}
		ext = false;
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
		if ((w & OP_TRAP_MASK) == OP_TRAP) {
			return true;
		}

		if (insn_ends_packet(w)) {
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

static void regs_from_ctx(const struct event_context *ctx, uint32_t pc)
{
	uint32_t *regs = debug_ctx.regs;
	const uint32_t *frame = event_frame(ctx);
	uint64_t ctrl[(HEXAGON_GDB_UTIMERHI + 1U - HEXAGON_GDB_UGP) / 2U];

	memcpy(regs, ctx, HEXAGON_GDB_R16 * sizeof(uint32_t));
	memcpy(&regs[HEXAGON_GDB_R16], ctx->r16_r27, sizeof(ctx->r16_r27));
	regs[HEXAGON_GDB_R28] = ctx->r28;

	stop_user = (ctx->gsr & GSR_UM) != 0U;
	regs[HEXAGON_GDB_SP] = stop_user ? ctx->gosp : ctx->sp;
	regs[HEXAGON_GDB_FP] = frame[0];
	regs[HEXAGON_GDB_LR] = frame[1];
	regs[HEXAGON_GDB_PC] = pc;
	regs[HEXAGON_GDB_P3_0] = ctx->pred_regs;
	regs[HEXAGON_GDB_SA0] = ctx->sa0;
	regs[HEXAGON_GDB_LC0] = ctx->lc0;
	regs[HEXAGON_GDB_SA1] = ctx->sa1;
	regs[HEXAGON_GDB_LC1] = ctx->lc1;
	regs[HEXAGON_GDB_M0] = ctx->m0;
	regs[HEXAGON_GDB_M1] = ctx->m1;
	regs[HEXAGON_GDB_USR] = ctx->usr;
	__asm__ volatile("%0 = c11:10\n\t"
			 "%1 = c13:12\n\t"
			 "%2 = c15:14\n\t"
			 "%3 = c17:16\n\t"
			 "%4 = c19:18\n\t"
			 "%5 = c31:30"
			 : "=r"(ctrl[0]), "=r"(ctrl[1]), "=r"(ctrl[2]), "=r"(ctrl[3]),
			   "=r"(ctrl[4]), "=r"(ctrl[5]));
	memcpy(&regs[HEXAGON_GDB_UGP], ctrl, sizeof(ctrl));
	regs[HEXAGON_GDB_GELR] = ctx->gelr;
	regs[HEXAGON_GDB_GSR] = ctx->gsr;
	regs[HEXAGON_GDB_GOSP] = ctx->gosp;
	regs[HEXAGON_GDB_BADVA] = ctx->badva;
}

static void regs_to_ctx(struct event_context *ctx)
{
	const uint32_t *regs = debug_ctx.regs;
	uint32_t *frame = event_frame(ctx);
	uint64_t ctrl[(HEXAGON_GDB_CS1 + 1U - HEXAGON_GDB_UGP) / 2U];

	memcpy(ctx, regs, HEXAGON_GDB_R16 * sizeof(uint32_t));
	memcpy(ctx->r16_r27, &regs[HEXAGON_GDB_R16], sizeof(ctx->r16_r27));
	ctx->r28 = regs[HEXAGON_GDB_R28];
	if (!stop_user) {
		ctx->sp = regs[HEXAGON_GDB_SP];
	}
	frame[0] = regs[HEXAGON_GDB_FP];
	frame[1] = regs[HEXAGON_GDB_LR];
	ctx->gelr = regs[HEXAGON_GDB_PC];
	ctx->pred_regs = regs[HEXAGON_GDB_P3_0];
	ctx->sa0 = regs[HEXAGON_GDB_SA0];
	ctx->lc0 = regs[HEXAGON_GDB_LC0];
	ctx->sa1 = regs[HEXAGON_GDB_SA1];
	ctx->lc1 = regs[HEXAGON_GDB_LC1];
	ctx->m0 = regs[HEXAGON_GDB_M0];
	ctx->m1 = regs[HEXAGON_GDB_M1];
	ctx->usr = regs[HEXAGON_GDB_USR];
	memcpy(ctrl, &regs[HEXAGON_GDB_UGP], sizeof(ctrl));
	__asm__ volatile("c11:10 = %0\n\t"
			 "c13:12 = %1"
			 : : "r"(ctrl[0]), "r"(ctrl[1]));
}

/* Report a stop at pc and run the debugger loop */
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
	(void)z_gdb_main_loop(&debug_ctx);

	regs_to_ctx(ctx);
	pc = debug_ctx.regs[HEXAGON_GDB_PC];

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

/* Put back the stepped-over breakpoint and resume at pc */
static void step_over_done(struct event_context *ctx, uint32_t pc)
{
	step_disarm(ctx);
	bps_insert(0U);
	text_set_writable(false);
	watch_install();
	ctx->gelr = pc;
}

static void watch_step_over(struct event_context *ctx)
{
	uint32_t pc = ctx->gelr;

	watch_uninstall();
	if (step_hw) {
		ctx->gsr |= GSR_SS;
	} else if (step_bp_count == 0U) {
		regs_from_ctx(ctx, pc);
		step_silent = step_arm(ctx, pc);
	} else {
		/* The step breakpoints are still inserted */
	}
	text_set_writable(false);
}

bool z_hexagon_gdb_trap(struct event_context *ctx)
{
	uint32_t cause = FIELD_GET(GSR_CAUSE, ctx->gsr);
	uint32_t pc = ctx->gelr;
	uint32_t trap_pc = pc - sizeof(uint32_t);

	if (in_stub) {
		return false;
	}

	if (cause == ABORT_CAUSE) {
		gdb_enter(ctx, pc, GDB_SIGABRT);
		return true;
	}

	if (cause != BREAK_CAUSE) {
		return false;
	}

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
	case CAUSE_PC_MISALIGNED:
	case CAUSE_MISALIGNED_LD:
	case CAUSE_MISALIGNED_ST:
		return GDB_EXCEPTION_MEMORY_FAULT;
	case CAUSE_FETCH_NO_X:
	case CAUSE_FETCH_NO_UX:
	case CAUSE_NO_READ:
	case CAUSE_NO_WRITE:
	case CAUSE_NO_UREAD:
	case CAUSE_NO_UWRITE:
	case CAUSE_STACK_LIMIT:
		return GDB_EXCEPTION_INVALID_MEMORY;
	default:
		/* Invalid packet, privilege and unknown causes */
		return GDB_EXCEPTION_INVALID_INSTRUCTION;
	}
}

/* Resuming with a signal takes the fatal path */
static bool fault_stop(struct event_context *ctx, unsigned int sig)
{
	gdb_enter(ctx, ctx->gelr, sig);

	return resume_sig == 0U;
}

bool z_hexagon_gdb_fault(unsigned int event_num, struct event_context *ctx)
{
	uint32_t cause = FIELD_GET(GSR_CAUSE, ctx->gsr);
	unsigned int sig;
	bool handled;

	if (!stub_ready || in_stub) {
		return false;
	}

	/* HVX traps on first use, for z_hexagon_hvx_trap() */
	if (IS_ENABLED(CONFIG_HEXAGON_HVX) && (event_num == HEXAGON_EVENT_GENERAL_EXCEPTION) &&
	    (cause == CAUSE_NO_COPROC)) {
		return false;
	}

	/* GELR is the next packet */
	if ((event_num == HEXAGON_EVENT_DEBUG) && step_hw && step_silent) {
		step_over_done(ctx, ctx->gelr);
		return true;
	}

	sig = fault_signal(event_num, cause);
	if (watch_installed && (event_num == HEXAGON_EVENT_GENERAL_EXCEPTION) &&
	    ((cause == CAUSE_NO_READ) || (cause == CAUSE_NO_WRITE)) && watch_page(ctx->badva)) {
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

	handled = fault_stop(ctx, sig);
#if MAX_WATCHPOINTS > 0
	stop_wp = NULL;
#endif

	return handled;
}

void z_hexagon_gdb_abort(unsigned int reason)
{
	register uint32_t r0 __asm__("r0") = reason;

	if (stub_ready && !in_stub) {
		__asm__ volatile("trap0(#%1)" : : "r"(r0), "i"(ABORT_CAUSE) : "memory");
	}
}

void arch_gdb_resume_signal(struct gdb_ctx *ctx, uint8_t sig)
{
	ARG_UNUSED(ctx);

	resume_sig = sig;
}

void arch_gdb_init(void)
{
	stub_ready = true;
	__asm__ volatile("trap0(#%0)" : : "i"(BREAK_CAUSE) : "memory");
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

	if ((type >= WP_WRITE) && (type <= WP_ACCESS)) {
		return watch_add(type, addr, kind);
	}

	/* HVM has no debug registers, so hardware breakpoints are software ones */
	if ((type != BP_SW) && (type != BP_HW)) {
		return BP_UNSUPPORTED;
	}

	if ((addr == 0U) || !IS_ALIGNED(addr, sizeof(uint32_t))) {
		return BP_ERROR;
	}

	if (bp_find(breakpoints, ARRAY_SIZE(breakpoints), addr) != NULL) {
		return BP_OK;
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
		return BP_ERROR;
	}

	/* Inserted on resume */
	bp->addr = addr;
	bp->patch = patch;
	bp->inserted = false;

	return BP_OK;
}

int arch_gdb_remove_breakpoint(struct gdb_ctx *ctx, uint8_t type, uintptr_t addr, uint32_t kind)
{
	struct hexagon_gdb_bp *bp;

	ARG_UNUSED(ctx);

	if ((type >= WP_WRITE) && (type <= WP_ACCESS)) {
		return watch_remove(type, addr, kind);
	}

	if ((type != BP_SW) && (type != BP_HW)) {
		return BP_UNSUPPORTED;
	}

	bp = bp_find(breakpoints, ARRAY_SIZE(breakpoints), addr);
	if (bp == NULL) {
		return BP_ERROR;
	}

	/* Not inserted while the stub runs */
	bp->addr = 0U;

	return BP_OK;
}

void arch_gdb_post_memory_write(uintptr_t addr, size_t len, uint8_t align)
{
	ARG_UNUSED(align);

	(void)hexagon_vm_cache_idsync(addr, len);
}

uint32_t arch_gdb_num_watchpoints(void)
{
	return MAX_WATCHPOINTS;
}

size_t arch_gdb_stop_info(struct gdb_ctx *ctx, char *buf, size_t buflen)
{
	static const char *const keys[] = {
		[WP_WRITE] = "watch",
		[WP_READ] = "rwatch",
		[WP_ACCESS] = "awatch",
	};
	int len;

	ARG_UNUSED(ctx);

	if (stop_wp == NULL) {
		return 0;
	}

	len = snprintf(buf, buflen, "%s:%08" PRIx32 ";", keys[stop_wp->type], stop_wp->addr);

	return ((len < 0) || ((size_t)len >= buflen)) ? 0 : (size_t)len;
}

void arch_gdb_detach(void)
{
	/* Not inserted while the stub runs */
	for (size_t i = 0; i < ARRAY_SIZE(breakpoints); i++) {
		breakpoints[i].addr = 0U;
	}

	watch_forget();
}

size_t arch_gdb_reg_info(uint32_t regno, char *buf, size_t buflen)
{
	/* Registers after r31, with the DWARF numbers of the Hexagon toolchain */
	static const struct {
		const char *name;
		uint8_t dwarf;
	} regs[HEXAGON_GDB_NUM_REGS] = {
		[HEXAGON_GDB_PC] = {"pc", 76},
		[HEXAGON_GDB_P3_0] = {"p3_0", 71},
		[HEXAGON_GDB_SA0] = {"sa0", 67},
		[HEXAGON_GDB_LC0] = {"lc0", 68},
		[HEXAGON_GDB_SA1] = {"sa1", 69},
		[HEXAGON_GDB_LC1] = {"lc1", 70},
		[HEXAGON_GDB_M0] = {"m0", 73},
		[HEXAGON_GDB_M1] = {"m1", 74},
		[HEXAGON_GDB_USR] = {"usr", 75},
		[HEXAGON_GDB_UGP] = {"ugp", 77},
		[HEXAGON_GDB_GP] = {"gp", 78},
		[HEXAGON_GDB_CS0] = {"cs0", 79},
		[HEXAGON_GDB_CS1] = {"cs1", 80},
		[HEXAGON_GDB_UPCYCLELO] = {"upcyclelo", 81},
		[HEXAGON_GDB_UPCYCLEHI] = {"upcyclehi", 82},
		[HEXAGON_GDB_FRAMELIMIT] = {"framelimit", 83},
		[HEXAGON_GDB_FRAMEKEY] = {"framekey", 84},
		[HEXAGON_GDB_PKTCOUNTLO] = {"pktcountlo", 85},
		[HEXAGON_GDB_PKTCOUNTHI] = {"pktcounthi", 86},
		[HEXAGON_GDB_UTIMERLO] = {"utimerlo", 97},
		[HEXAGON_GDB_UTIMERHI] = {"utimerhi", 98},
		[HEXAGON_GDB_GELR] = {"gelr", 220},
		[HEXAGON_GDB_GSR] = {"gsr", 221},
		[HEXAGON_GDB_GOSP] = {"gosp", 222},
		[HEXAGON_GDB_BADVA] = {"gbadva", 223},
	};
	static const char *const roles[HEXAGON_GDB_NUM_REGS] = {
		[HEXAGON_GDB_SP] = "alt-name:sp;generic:sp;",
		[HEXAGON_GDB_FP] = "alt-name:fp;generic:fp;",
		[HEXAGON_GDB_LR] = "alt-name:lr;generic:ra;",
		[HEXAGON_GDB_PC] = "generic:pc;",
	};
	const size_t size = sizeof(debug_ctx.regs[0]);
	char gpr[sizeof("r31")];
	const char *name = gpr;
	const char *set;
	uint32_t dwarf = regno;
	int len;

	if (regno >= HEXAGON_GDB_NUM_REGS) {
		return 0;
	}

	if (regno < HEXAGON_GDB_PC) {
		(void)snprintf(gpr, sizeof(gpr), "r%" PRIu32, regno);
	} else {
		name = regs[regno].name;
		dwarf = regs[regno].dwarf;
	}

	if (regno <= HEXAGON_GDB_PC) {
		set = "General Purpose Registers";
	} else if (regno < HEXAGON_GDB_GELR) {
		set = "Control Registers";
	} else {
		set = "Guest Registers";
	}

	len = snprintf(buf, buflen,
		       "name:%s;bitsize:%zu;offset:%zu;encoding:uint;format:hex;set:%s;"
		       "dwarf:%" PRIu32 ";%s",
		       name, size * BITS_PER_BYTE, regno * size, set, dwarf,
		       (roles[regno] != NULL) ? roles[regno] : "");

	return ((len < 0) || ((size_t)len >= buflen)) ? 0 : (size_t)len;
}

size_t arch_gdb_host_info(char *buf, size_t buflen)
{
	static const char triple[] = "hexagon-unknown-unknown-elf";
	static const char key[] = "triple:";
	size_t n = sizeof(key) - 1;
	size_t hex;
	int len;

	if (buflen <= n) {
		return 0;
	}

	memcpy(buf, key, n);
	hex = bin2hex((const uint8_t *)triple, sizeof(triple) - 1, buf + n, buflen - n);
	if (hex == 0) {
		return 0;
	}

	/* Watchpoints stop before the access */
	n += hex;
	len = snprintf(buf + n, buflen - n,
		       ";ptrsize:%zu;endian:little;watchpoint_exceptions_received:before;",
		       sizeof(void *));

	return ((len < 0) || ((size_t)len >= (buflen - n))) ? 0 : (n + (size_t)len);
}
