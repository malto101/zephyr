/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>

static struct bt_conn *link;
static int64_t link_since;

static void connected(struct bt_conn *conn, uint8_t err)
{
	if ((err == 0U) && (link == NULL)) {
		link = bt_conn_ref(conn);
		link_since = k_uptime_get();
	}
}

static void disconnected(struct bt_conn *conn, uint8_t reason)
{
	if (conn == link) {
		bt_conn_unref(link);
		link = NULL;
	}
}

BT_CONN_CB_DEFINE(conn_callbacks) = {
	.connected = connected,
	.disconnected = disconnected,
};

static int cmd_link(const struct shell *sh, size_t argc, char **argv)
{
	struct bt_conn_info info;
	char addr[BT_ADDR_STR_LEN];

	if ((link == NULL) || (bt_conn_get_info(link, &info) != 0)) {
		shell_print(sh, "no link");
		return 0;
	}

	if (info.type == BT_CONN_TYPE_BR) {
		bt_addr_to_str(info.br.dst, addr, sizeof(addr));
	} else {
		bt_addr_le_to_str(info.le.dst, addr, sizeof(addr));
	}

	shell_print(sh, "peer %s, security level %d, up %lld s", addr,
		    (int)bt_conn_get_security(link), (k_uptime_get() - link_since) / 1000);
	return 0;
}

static int cmd_board(const struct shell *sh, size_t argc, char **argv)
{
	shell_print(sh, "%s, %s", CONFIG_BOARD_TARGET, CONFIG_ARCH);
	return 0;
}

SHELL_CMD_REGISTER(link, NULL, "Show the Bluetooth link", cmd_link);
SHELL_CMD_REGISTER(board, NULL, "Show the board target", cmd_board);

int main(void)
{
	return 0;
}
