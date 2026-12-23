/* SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef BT_HOST_H
#define BT_HOST_H
#ifdef ESP_PLATFORM
#include "sdkconfig.h"
#endif
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

/* A full DH1 payload. */
#define BT_HOST_MTU 27
/* The experiment in c3/ keeps a whole second of replies here. The component has the application's buffer. */
#if defined(CONFIG_IDF_TARGET_ESP32C3) && !defined(CONFIG_CLASSIC_SPP_RADIO)
#define BT_HOST_QUEUE 400
#else
#define BT_HOST_QUEUE 80
#endif
/* Without credits: five fragments hold one frame with its headers and FCS. */
#define BT_RFCOMM_MTU (5 * BT_HOST_MTU - 8)
struct bt_acl { uint8_t llid, len, data[BT_HOST_MTU]; };
/* Largest RFCOMM payload with credit based flow control: 24 fragments, two five slot packets, hold the
 * L2CAP header (4), RFCOMM header with a two byte length (4), credits and FCS. */
#define BT_RFCOMM_CFC_MTU (24 * BT_HOST_MTU - 10)
#define BT_RFCOMM_MAX_CREDITS 32
struct bt_host {
	/* Application data path, set after zeroing the struct. Without it the
	 * host echoes every RFCOMM payload and refuses credit based flow control. */
	size_t (*rx_space)(void *ctx);
	void (*rx_data)(void *ctx, const uint8_t *p, size_t n);
	void *ctx;
	const char *service_name;
	bool cfc;             /* credit based flow control negotiated */
	bool peer_stopped;    /* MSC flow control bit, used without credits */
	uint16_t mtu;         /* RFCOMM payload limit of the open channel */
	unsigned tx_credits;  /* frames we may send */
	unsigned rx_credits;  /* frames the peer may still send */
	uint8_t rx[1024];
	size_t used;
	struct bt_acl queue[BT_HOST_QUEUE];
	unsigned head, count;
	uint16_t peer[2];
	uint8_t ident;
	bool open;
	bool initiator;       /* bt_host_connect() was called */
	uint8_t dlci;         /* of the serial channel, 0: 2, that is server channel 1 */
	uint8_t configured;   /* L2CAP channel 65: bit 0 by us, bit 1 by the peer */
};
bool bt_host_receive(struct bt_host *h, uint8_t llid, const uint8_t *p, size_t n);
bool bt_host_queue(struct bt_host *h, uint8_t llid, const uint8_t *p, size_t n);
void bt_host_ack(struct bt_host *h);
/* Open RFCOMM server channel 1..30 of the peer. h->open tells when it is done. */
bool bt_host_connect(struct bt_host *h, uint8_t channel);
/* True while a whole incoming frame fits. Credits already bound the peer when negotiated. */
bool bt_host_rx_ready(const struct bt_host *h);
/* Payload bytes bt_host_send() takes now (0: closed, no credit or queue busy). */
size_t bt_host_send_room(const struct bt_host *h);
bool bt_host_send(struct bt_host *h, const uint8_t *p, size_t n);
/* Return credits to the peer once the application has made room. */
void bt_host_grant(struct bt_host *h);
#endif
