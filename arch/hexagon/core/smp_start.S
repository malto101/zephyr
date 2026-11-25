/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/toolchain.h>
#include <zephyr/linker/sections.h>

GTEXT(z_hexagon_secondary_entry)
GTEXT(z_hexagon_secondary_c)

SECTION_FUNC(TEXT, z_hexagon_secondary_entry)
	{
		r0 = #0
		r30 = #0
		r31 = #0
	}
	c16 = r0
	c17 = r0
	jump z_hexagon_secondary_c
