/*
 * Copyright (c) 2020 Intel Corporation.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/kernel.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/sys/__assert.h>
#include <kernel_internal.h>

static const struct device *uart_dev;

#ifdef CONFIG_GDBSTUB_INTERRUPT
/* Packet start received by the interrupt handler, -1 if none */
static int pending_char = -1;

/*
 * While the target runs, Ctrl-C stops it, and so does the start of a
 * packet from a debugger that is not attached yet.
 */
static void gdb_uart_isr(const struct device *dev, void *user_data)
{
	uint8_t ch;

	ARG_UNUSED(user_data);

	uart_irq_update(dev);

	while (uart_irq_rx_ready(dev) > 0) {
		if (uart_fifo_read(dev, &ch, 1) != 1) {
			break;
		}

		if ((ch == GDB_CTRL_C) || ((ch == '$') && !z_gdb_attached())) {
			if (ch == '$') {
				pending_char = ch;
			}

			z_gdb_break_in();
		}
	}
}
#endif

int z_gdb_backend_init(void)
{
	int ret = 0;
	static const struct uart_config uart_cfg = {
		.baudrate = 115200,
		.parity = UART_CFG_PARITY_NONE,
		.stop_bits = UART_CFG_STOP_BITS_1,
		.data_bits = UART_CFG_DATA_BITS_8,
		.flow_ctrl = UART_CFG_FLOW_CTRL_NONE
	};

#ifdef CONFIG_GDBSTUB_TRACE
	printk("gdbstub_serial:%s enter\n", __func__);
#endif

	if (uart_dev == NULL) {
		uart_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_gdbstub_uart));

		__ASSERT(device_is_ready(uart_dev), "uart device is not ready");

		ret = uart_configure(uart_dev, &uart_cfg);
		__ASSERT(ret == 0, "Could not configure uart device");

#ifdef CONFIG_GDBSTUB_INTERRUPT
		ret = uart_irq_callback_set(uart_dev, gdb_uart_isr);
		__ASSERT(ret == 0, "Could not set uart callback");
		uart_irq_rx_enable(uart_dev);
#endif
	}

#ifdef CONFIG_GDBSTUB_TRACE
	printk("gdbstub_serial:%s exit\n", __func__);
#endif
	return ret;
}

void z_gdb_putchar(unsigned char ch)
{
	uart_poll_out(uart_dev, ch);
}

unsigned char z_gdb_getchar(void)
{
	unsigned char ch;

#ifdef CONFIG_GDBSTUB_INTERRUPT
	if (pending_char >= 0) {
		ch = (unsigned char)pending_char;
		pending_char = -1;
		return ch;
	}
#endif

	while (uart_poll_in(uart_dev, &ch) < 0) {
	}

	return ch;
}
