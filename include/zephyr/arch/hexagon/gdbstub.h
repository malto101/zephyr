/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_INCLUDE_ARCH_HEXAGON_GDBSTUB_H_
#define ZEPHYR_INCLUDE_ARCH_HEXAGON_GDBSTUB_H_

#ifndef _ASMLANGUAGE

#include <stdbool.h>
#include <stdint.h>

/** trap0 immediate used for software breakpoints, as lldb does. */
#define HEXAGON_GDB_BREAK_CAUSE 0xdbU

/** trap0 immediate of a fatal error stopping for the debugger, reason in r0 */
#define HEXAGON_GDB_ABORT_CAUSE 0xdcU

/** trap0(#0xdb) as a single-instruction packet. */
#define HEXAGON_GDB_BREAK_INSN 0x5400db0cU

/*
 * Register file: r0-r31 and pc as in the coredump, the control registers,
 * then the guest registers of the event.
 */
enum hexagon_gdb_reg {
	HEXAGON_GDB_R0 = 0,
	HEXAGON_GDB_R16 = 16,
	HEXAGON_GDB_R27 = 27,
	HEXAGON_GDB_R28 = 28,
	HEXAGON_GDB_SP = 29,
	HEXAGON_GDB_FP = 30,
	HEXAGON_GDB_LR = 31,
	HEXAGON_GDB_PC = 32,
	HEXAGON_GDB_P3_0,
	HEXAGON_GDB_SA0,
	HEXAGON_GDB_LC0,
	HEXAGON_GDB_SA1,
	HEXAGON_GDB_LC1,
	HEXAGON_GDB_M0,
	HEXAGON_GDB_M1,
	HEXAGON_GDB_USR,
	HEXAGON_GDB_UGP,
	HEXAGON_GDB_GP,
	HEXAGON_GDB_CS0,
	HEXAGON_GDB_CS1,
	HEXAGON_GDB_UPCYCLELO,
	HEXAGON_GDB_UPCYCLEHI,
	HEXAGON_GDB_FRAMELIMIT,
	HEXAGON_GDB_FRAMEKEY,
	HEXAGON_GDB_PKTCOUNTLO,
	HEXAGON_GDB_PKTCOUNTHI,
	HEXAGON_GDB_UTIMERLO,
	HEXAGON_GDB_UTIMERHI,
	HEXAGON_GDB_GELR,
	HEXAGON_GDB_GSR,
	HEXAGON_GDB_GOSP,
	HEXAGON_GDB_BADVA,
	HEXAGON_GDB_NUM_REGS
};

struct gdb_ctx {
	/** GDB signal number of the stop */
	unsigned int exception;
	/** Registers, indexed by enum hexagon_gdb_reg */
	uint32_t regs[HEXAGON_GDB_NUM_REGS];
};

struct event_context;

/**
 * @brief Enter the GDB stub from a trap0 event.
 *
 * @param ctx Event context of the trap.
 *
 * @retval true The trap was a breakpoint and was handled.
 * @retval false The trap was not a breakpoint.
 */
bool z_hexagon_gdb_trap(struct event_context *ctx);

/**
 * @brief Enter the GDB stub on a fault event, if a debugger is attached.
 *
 * @param event_num Event number, HEXAGON_EVENT_*.
 * @param ctx Event context of the fault.
 *
 * @retval true The debugger resumed without a signal: retry at its PC.
 * @retval false Take the fatal error path.
 */
bool z_hexagon_gdb_fault(unsigned int event_num, struct event_context *ctx);

/**
 * @brief Stop for the debugger on a fatal error, if one is attached.
 *
 * @param reason K_ERR_ reason, reported in r0.
 */
void z_hexagon_gdb_abort(unsigned int reason);

/** Event context of the interrupt being handled, NULL if none */
extern struct event_context *z_hexagon_gdb_irq_ctx;

#endif /* _ASMLANGUAGE */

#endif /* ZEPHYR_INCLUDE_ARCH_HEXAGON_GDBSTUB_H_ */
