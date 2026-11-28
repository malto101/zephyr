/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Power management for HVM guests
 *
 * HVM owns the real low-power states. A guest can only wait for an
 * interrupt or give its time slice away.
 */

#include <zephyr/kernel.h>
#include <zephyr/pm/pm.h>
#include <zephyr/arch/hexagon/arch.h>
#include <zephyr/arch/cpu.h>
#include <hexagon_vm.h>

void pm_state_set(enum pm_state state, uint8_t substate_id __maybe_unused)
{
	switch (state) {
	case PM_STATE_RUNTIME_IDLE:
		arch_cpu_idle();
		break;

	case PM_STATE_SUSPEND_TO_IDLE: {
		unsigned int key = arch_irq_lock();

		hexagon_vm_wait();
		arch_irq_unlock(key);
		break;
	}

	case PM_STATE_STANDBY: {
		unsigned int key = arch_irq_lock();

		hexagon_vm_yield();
		arch_irq_unlock(key);
		break;
	}

	default:
		break;
	}
}

void pm_state_exit_post_ops(enum pm_state state __maybe_unused,
			    uint8_t substate_id __maybe_unused)
{
	/*
	 * Every pm_state_set() path above returns with interrupts on, but the
	 * PM core expects this hook to turn them on. A key of 0 means enabled.
	 */
	irq_unlock(0);
}
