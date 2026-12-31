/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/arch/exception.h>
#include <zephyr/kernel.h>
#include <kernel_arch_data.h>
#include <gen_offset.h>
#include <kernel_offsets.h>

GEN_OFFSET_SYM(_thread_arch_t, swap_return_value);
GEN_OFFSET_SYM(_thread_arch_t, flags);
#ifdef CONFIG_HW_STACK_PROTECTION
GEN_OFFSET_SYM(_thread_arch_t, framelimit);
#ifdef CONFIG_USERSPACE
GEN_OFFSET_SYM(_thread_arch_t, user_framelimit);
#endif
#endif
#if defined(CONFIG_SMP) && defined(CONFIG_USERSPACE)
GEN_OFFSET_SYM(_thread_arch_t, kernel_gp);
/*
 * EVENT_ENTRY reloads kernel_gp from r30 + 8, r30 being priv_stack_top - 8.
 * The asserts keep kernel_gp directly above priv_stack and the stack size a
 * multiple of ARCH_STACK_PTR_ALIGN, so the anchor lands on it.
 */
BUILD_ASSERT(offsetof(_thread_arch_t, kernel_gp) ==
	     offsetof(_thread_arch_t, priv_stack) + CONFIG_PRIVILEGED_STACK_SIZE);
BUILD_ASSERT((CONFIG_PRIVILEGED_STACK_SIZE % ARCH_STACK_PTR_ALIGN) == 0,
	     "CONFIG_PRIVILEGED_STACK_SIZE must be a multiple of ARCH_STACK_PTR_ALIGN");
#endif

GEN_OFFSET_SYM(_callee_saved_t, r16);
GEN_OFFSET_SYM(_callee_saved_t, r18);
GEN_OFFSET_SYM(_callee_saved_t, r20);
GEN_OFFSET_SYM(_callee_saved_t, r22);
GEN_OFFSET_SYM(_callee_saved_t, r24);
GEN_OFFSET_SYM(_callee_saved_t, r26);
GEN_OFFSET_SYM(_callee_saved_t, r29_sp);
GEN_OFFSET_SYM(_callee_saved_t, r30_fp);
GEN_OFFSET_SYM(_callee_saved_t, r31_lr);
GEN_OFFSET_SYM(_callee_saved_t, ugp);
GEN_OFFSET_SYM(_callee_saved_t, gosp);

GEN_OFFSET_STRUCT(z_hexagon_gp_block, cpu);
GEN_OFFSET_STRUCT(z_hexagon_gp_block, current);
GEN_OFFSET_STRUCT(z_hexagon_gp_block, nested);

#ifdef CONFIG_HEXAGON_HVX
GEN_OFFSET_STRUCT(_hvx_context, v);
GEN_OFFSET_STRUCT(_hvx_context, q);
#ifdef HEXAGON_HVX_QFEXT
GEN_OFFSET_STRUCT(_hvx_context, qfext);
GEN_ABSOLUTE_SYM(__struct__hvx_context_v31_OFFSET, offsetof(struct _hvx_context, v[31]));
#endif
#endif

GEN_ABS_SYM_END
