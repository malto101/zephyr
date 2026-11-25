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

GEN_ABS_SYM_END
