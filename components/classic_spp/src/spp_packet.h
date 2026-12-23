/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Demodulates and decodes one packet at the known slot timing from its samples as they come. */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "bt_br/bt_bb.h"

#define SPS 16                                /* receive samples per symbol */
#define LEAD_SAMPLES (8*SPS)                  /* captured before the nominal slot edge */
#define HEAD_SAMPLES (LEAD_SAMPLES + 24 + SPS*126)
struct packet {
	const uint8_t *ac;
	bool page;                  /* an ID, or the FHS of a page response, which the caller decodes */
	uint8_t head[54];
	uint8_t lt_addr, uap, clk6;
	bool found;                 /* a header for us */
	int shift, mean;
	unsigned amp;
	int doubt;                  /* a symbol closer to the threshold is weak: 1/16 of the mean distance */
	unsigned weak;              /* weak payload symbols: interference, even if the CRC is right by chance */
	bool synced;
	struct bt_header h;
	uint8_t raw[BT_DH_RAW_MAX];
	size_t bytes;               /* payload bytes on the air, once known */
	size_t bit;                 /* payload bits decoded */
	size_t start;               /* sample of the first payload symbol */
	size_t part;                /* samples of a symbol cut by the end of a run */
	uint32_t cut[SPS] __attribute__((aligned(16)));
};

/* Slots a packet type occupies. */
unsigned packet_slots(unsigned type);
/* Clear for a new packet, except the payload of the last one. */
void packet_begin(struct packet *k, const uint8_t *ac, uint8_t lt_addr, uint8_t uap, uint8_t clk6);
/* Samples from .. from + count, from 0 on without gaps, HEAD_SAMPLES at least in the first run. words is
 * aligned to 16 bytes at samples that are multiples of 4. Returns how many samples the packet needs in all,
 * which may shrink from call to call but never grows. */
size_t packet_feed(struct packet *k, const uint32_t *words, size_t from, size_t count);
/* The complete payload if its CRC is right. data points into k or a static buffer. */
bool packet_payload(struct packet *k, uint8_t *llid, uint8_t **data, size_t *size);
/* The 294 symbols after the access code of an FHS. */
void packet_symbols(const struct packet *k, uint8_t *after);
