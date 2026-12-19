/* SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef BT_HOST_H
#define BT_HOST_H
#ifdef ESP_PLATFORM
#include "sdkconfig.h"
#endif
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

/* Five DH1 payloads fit one RFCOMM frame including both headers and FCS. */
#ifdef CONFIG_IDF_TARGET_ESP32C3
#define BT_HOST_MTU 27
#define BT_HOST_QUEUE 400
#else
#define BT_HOST_MTU 24
#define BT_HOST_QUEUE 80
#endif
#define BT_RFCOMM_MTU (5 * BT_HOST_MTU - 8)
struct bt_acl { uint8_t llid, len, data[BT_HOST_MTU]; };
struct bt_host {
	uint8_t rx[1024];
	size_t used;
	struct bt_acl queue[BT_HOST_QUEUE];
	unsigned head, count;
	uint16_t peer[2];
	uint8_t ident;
	bool open;
};
bool bt_host_receive(struct bt_host *h, uint8_t llid, const uint8_t *p, size_t n);
bool bt_host_queue(struct bt_host *h, uint8_t llid, const uint8_t *p, size_t n);
void bt_host_ack(struct bt_host *h);
#endif
