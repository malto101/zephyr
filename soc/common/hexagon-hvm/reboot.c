/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/kernel.h>
#include <zephyr/sys/reboot.h>
#include <hexagon_vm.h>

void sys_arch_reboot(int type)
{
	ARG_UNUSED(type);

	/* There is no reset line to pull, so ask HVM to restart the guest. */
	hexagon_vm_stop(VM_STOP_RESTART);
}
