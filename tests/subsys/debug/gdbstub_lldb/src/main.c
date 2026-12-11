/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Target of the LLDB script in pytest/: each function is a step of it.
 * Nothing here checks itself; the script reads the results.
 */

#include <zephyr/kernel.h>

/*
 * Watched by the script, alone on its page. The alignment puts it in a
 * large page of the kernel map, which also maps the data after it.
 */
union {
	volatile uint32_t val;
	uint8_t page[4096];
} watched __aligned(0x10000);
/* Misaligned load target */
static volatile uint32_t fault_words[2];
/* Results read by the script */
volatile int add_result;
volatile uint32_t fault_result;

__noinline int test_add(int a, int b)
{
	return a + b;
}

__noinline void test_watch(void)
{
	watched.val = 1U;
	watched.val = 2U;
}

__noinline uint32_t test_fault(volatile uint32_t *p)
{
	return *p;
}

int main(void)
{
	add_result = test_add(10, 20);
	test_watch();
	fault_result = test_fault((volatile uint32_t *)((uintptr_t)fault_words + 1U));
	k_panic();

	return 0;
}
