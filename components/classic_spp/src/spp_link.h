/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Radio engine: page and inquiry scan, paging, and the ACL link in both roles. */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#include "classic_spp.h"
#include "spp_ring.h"

struct spp_link {
	/* Set before spp_link_init(). */
	const char *name, *service;
	uint32_t class_of_device;
	int rx_gain;
	unsigned tx_power;
	struct spp_ring rx, tx;
	/* Runs on the radio task and must return within a few microseconds. */
	void (*rx_ready)(void);
	void (*tx_ready)(void);
	void (*changed)(bool open, const uint8_t peer[6]);
	/* Requests from other tasks. */
	volatile bool stop, disconnect, discoverable;
	/* Connect as central: target and channel first, then connect. Cleared when the attempt or the link ended. */
	uint8_t target[6], channel;
	volatile bool connect;
	/* State for other tasks. */
	volatile bool open;
	volatile unsigned queued;   /* baseband packets not acknowledged yet */
	classic_spp_stats_t stats;
	/* Payload CRC errors and valid headers per RF channel, for diagnostics. */
	uint16_t channel_bad[79], channel_rx[79];
};

/* Bring the radio up and calibrate all channels. 0 or a negative errno. */
int spp_link_init(struct spp_link *l);
/* Accept or make connections one after the other until l->stop. 0, or a negative errno when the radio failed. */
int spp_link_run(struct spp_link *l);
