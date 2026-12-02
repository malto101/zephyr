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

#define WORKER_STACK_SIZE 1024
#define WORKER_PRIO       5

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
/* Set by the script to leave the Ctrl-C loop */
volatile uint32_t spin_done;
/* Results read by the script */
volatile int add_result;
volatile uint32_t fault_result;

K_SEM_DEFINE(worker_sem, 0, 1);

static void worker(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	(void)k_sem_take(&worker_sem, K_FOREVER);
}

K_THREAD_DEFINE(worker_thread, WORKER_STACK_SIZE, worker, NULL, NULL, NULL, WORKER_PRIO, 0, 0);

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

__noinline void test_spin(void)
{
	while (spin_done == 0U) {
	}
}

int main(void)
{
	/* Let idle be switched out by the timer event */
	k_msleep(1);
	add_result = test_add(10, 20);
	test_watch();
	fault_result = test_fault((volatile uint32_t *)((uintptr_t)fault_words + 1U));
	test_spin();
	k_panic();

	return 0;
}
