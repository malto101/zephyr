/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * HVM guest-mode event vectors.
 *
 * Zephyr runs as a guest OS under the Hexagon Virtual Machine (HVM).
 * The hypervisor dispatches events to the guest via the Guest Event
 * Vector Base (GEVB) table set by the vmsetvec trap1 call.
 *
 * GEVB layout (offsets from base):
 *   0  Reset
 *   1  Machine check
 *   2  General exception
 *   3  Debug
 *   5  Trap0 (syscall)
 *   7  Interrupt
 */

#include <zephyr/toolchain.h>
#include <zephyr/linker/sections.h>
#include <hexagon_vm.h>
#include <hexagon_page_table.h>
#include <zephyr/devicetree.h>
#include <zephyr/kernel/mm.h>

GTEXT(__start)
GTEXT(__reset_handler)
GTEXT(_machine_check_handler)
GTEXT(_general_exception_handler)
GTEXT(_debug_handler)
GTEXT(_trap0_handler)
GTEXT(_interrupt_handler)

/*
 * Guest Event Vector Base (GEVB) table.
 *
 * The hypervisor dispatches to PC = GEVB + offset.  Each entry is a
 * single 4-byte jump instruction (packet).
 *
 *   Offset  Event
 *   ------  -----
 *   0       Reset
 *   1       Machine check
 *   2       General exception
 *   3       Debug
 *   4       (reserved)
 *   5       Trap0 (syscall)
 *   6       (reserved)
 *   7       Interrupt
 */
SECTION_FUNC(reset, __start)
	.p2align 8
	/* 0: Reset */
	jump #__reset_handler
	/* 1: Machine check */
	jump #_machine_check_handler
	/* 2: General exception */
	jump #_general_exception_handler
	/* 3: Debug */
	jump #_debug_handler
	/* 4: Reserved */
	jump #_unhandled_event
	/* 5: Trap0 (syscall) */
	jump #_trap0_handler
	/* 6: Reserved */
	jump #_unhandled_event
	/* 7: Interrupt */
	jump #_interrupt_handler


/*
 * Main reset handler.
 *
 * HVM starts the guest at the physical load address with VA == PA, so
 * until _virt_entry the kernel's link addresses are converted with
 * K_MEM_PHYS_ADDR(). They differ only with
 * CONFIG_HEXAGON_KERNEL_NON_IDENTITY_MAP.
 */
SECTION_FUNC(TEXT, __reset_handler)
	/*
	 * Set the guest event vector base via the HVM vmsetvec call.
	 * Under H2, trap1 is handled by the hypervisor which sets GEVB.
	 */
	r0 = ##K_MEM_PHYS_ADDR(__start)
	trap1(#HEXAGON_VM_vmsetvec)

	/*
	 * Set up initial stack pointer -- must be done before
	 * _setup_page_table because allocframe needs a valid
	 * (guest-accessible) stack.  Under H2, r29 initially points
	 * to the boot-VM's stack which is outside the guest's fence
	 * range.
	 */
	r29 = ##K_MEM_PHYS_ADDR(_interrupt_stack_end)

	/* Clear frame pointer */
	r30 = #0

	/* Disable FRAMELIMIT until the first thread switch loads c16. */
	r0 = #0
	c16 = r0

#ifdef CONFIG_SMP
	r0 = ##z_hexagon_gp_blocks
	gp = r0
#endif

	/*
	 * Initialize BSS section BEFORE page table setup.
	 * The page table lives in BSS (.bss.page_table), so we must
	 * zero it first, then write the PDE entries and call vmnewmap.
	 * This runs under the initial linear mapping provided by H2.
	 */
	r0 = ##K_MEM_PHYS_ADDR(__bss_start)
	r1 = ##K_MEM_PHYS_ADDR(__bss_end)
	r2 = #0

	/* BSS clear using word stores (BSS end is ALIGN(4)) */
	r3 = sub(r1, r0)
	r3 = lsr(r3, #2)        /* number of 4-byte words */
	p0 = cmp.gt(r3, #0)
	if (!p0) jump #_bss_done

	loop0(_bss_loop, r3)
_bss_loop:
	{
		memw(r0++#4) = r2
	} :endloop0

_bss_done:

#ifdef CONFIG_MMU
	/* MMU mappings setup -- must follow BSS init (page table is in BSS) */
	call ##_setup_page_table
#endif

#ifdef CONFIG_HEXAGON_KERNEL_NON_IDENTITY_MAP
	/* Continue at the link address */
	r0 = ##_virt_entry
	jumpr r0

_virt_entry:
	r29 = ##_interrupt_stack_end
	r0 = ##__start
	trap1(#HEXAGON_VM_vmsetvec)
#endif

	/* Jump to C initialization */
	call ##z_prep_c

	/* Should never reach here */
	jump #_hang

_mmu_error:
	jump #_fatal_error


/* Event vector table marker */
SECTION_FUNC(event_vectors, _event_vector_table)

SECTION_FUNC(TEXT, _unhandled_event)
	r0 = #0xFF
	jump ##z_hexagon_fatal_error

SECTION_FUNC(TEXT, _machine_check_handler)
	jump ##z_hexagon_enhanced_machine_check

SECTION_FUNC(TEXT, _debug_handler)
	jump ##z_hexagon_enhanced_debug

/*
 * General exception handler.
 * Route through the enhanced handler which saves full volatile context,
 * calls z_hexagon_exception_handler(), and handles preemption on exit.
 */
SECTION_FUNC(TEXT, _general_exception_handler)
	jump ##z_hexagon_enhanced_exception

/*
 * Trap0 (syscall) handler.
 * Route through the enhanced handler so that trap0 events get full
 * context save/restore.  The C handler z_hexagon_trap0_handler()
 * dispatches based on r6 (syscall number).
 */
SECTION_FUNC(TEXT, _trap0_handler)
	jump ##z_hexagon_enhanced_trap0

SECTION_FUNC(TEXT, _interrupt_handler)
	jump ##z_hexagon_enhanced_interrupt

_fatal_error:
	r0 = #2  /* VM_STOP_HALT */
	trap1(#HEXAGON_VM_vmstop)
	jump #_hang

_hang:
	jump #_hang

#ifdef CONFIG_MMU
#define HVM_KERNEL_BASE    DT_REG_ADDR(DT_NODELABEL(hvm_kernel))
#define HVM_KERNEL_SIZE    DT_REG_SIZE(DT_NODELABEL(hvm_kernel))

#if (HVM_KERNEL_SIZE % HEXAGON_MMU_L1_SIZE) != 0
#error "hvm_kernel devicetree node size must be a multiple of 4MB"
#endif

/*
 * 4MB block attributes. Image and console are U for user code and
 * trap0 console output; the console is shared to skip HVM guestmap.
 */
#define IMAGE_BLOCK_ATTR                                                                           \
	(__HVM_PTE_R | __HVM_PTE_W | __HVM_PTE_X | __HVM_PTE_U |                                   \
	 (__HEXAGON_C_WB_L2 << __HVM_PTE_C_SHIFT) | __HVM_PDE_S_4MB)
#define CONSOLE_BLOCK_ATTR                                                                         \
	(__HVM_PTE_R | __HVM_PTE_W | __HVM_PTE_U | __HVM_PTE_SHARED |                              \
	 (__HEXAGON_C_DEV << __HVM_PTE_C_SHIFT) | __HVM_PDE_S_4MB)
#define HVM_BLOCK_ATTR                                                                             \
	(__HVM_PTE_R | __HVM_PTE_W | __HVM_PTE_X | (__HEXAGON_C_WB_L2 << __HVM_PTE_C_SHIFT) |      \
	 __HVM_PDE_S_4MB)

SECTION_FUNC(TEXT, _setup_page_table)
	allocframe(#8)

	/*
	 * Use only volatile registers (r0-r15) -- callee-saved r16-r27
	 * must not be clobbered since this is called from __reset_handler
	 * before the C runtime is fully up.
	 *
	 * r5 = page table base address (kept across the function)
	 * r6 = number of 4MB blocks to map
	 * r7 = first 4MB block of the image, physical
	 * r8 = first block's PDE
	 */
	r5 = ##K_MEM_PHYS_ADDR(_hexagon_page_table)

	{
		r1 = ##_image_ram_end
		r2 = ##__start
	}
	r1 = sub(r1, r2)
	r1 = add(r1, ##(HEXAGON_MMU_L1_SIZE - 1))
	r6 = lsr(r1, #HEXAGON_MMU_L1_SHIFT)

	r7 = ##K_MEM_PHYS_ADDR(__start)
	r2 = ##(~(HEXAGON_MMU_L1_SIZE - 1))
	r7 = and(r7, r2)

	r8 = add(r7, ##IMAGE_BLOCK_ATTR)
	r0 = add(r7, ##K_MEM_VIRT_OFFSET)
	call #_map_blocks

#ifdef CONFIG_HEXAGON_KERNEL_NON_IDENTITY_MAP
	/* Also 1:1 until __reset_handler jumps to the link address */
	r0 = r7
	call #_map_blocks
#endif

#if DT_HAS_CHOSEN(zephyr_console)
	r0 = add(r5, #HVM_CONSOLE_PDE_OFFSET)
	r1 = ##(HVM_CONSOLE_MAP_BASE | CONSOLE_BLOCK_ATTR)
	memw(r0+#0) = r1
#endif

	/* Map HVM kernel code and data */
	r0 = ##HVM_KERNEL_BASE
	r6 = ##(HVM_KERNEL_SIZE >> HEXAGON_MMU_L1_SHIFT)
	r8 = ##(HVM_KERNEL_BASE | HVM_BLOCK_ATTR)
	call #_map_blocks

	/* Use trap1 for vmnewmap -- handled by the hypervisor */
	r0 = r5
	r1 = #VM_TRANS_TYPE_TABLE
	r2 = #VM_TLB_INVALIDATE_TRUE
	trap1(#HEXAGON_VM_vmnewmap)

	p0 = cmp.eq(r0, #0)
	if (!p0) jump #_mmu_error

	deallocframe
	jumpr r31

/* Write r6 consecutive 4MB block PDEs, the first r8, from VA r0 */
_map_blocks:
	r0 = lsr(r0, #HEXAGON_MMU_L1_SHIFT)
	r0 = addasl(r5, r0, #2)   /* PDE address */
	r1 = r8
	r2 = ##HEXAGON_MMU_L1_SIZE

	p0 = cmp.gt(r6, #0)
	if (!p0) jumpr r31

	loop0(_pte_loop, r6)
_pte_loop:
	{
		memw(r0++#4) = r1
		r1 = add(r1, r2)
	} :endloop0

	jumpr r31

	.section .bss.page_table, "aw", @nobits
	.align 4096
_hexagon_page_table:
	.skip 4096
#endif /* CONFIG_MMU */
