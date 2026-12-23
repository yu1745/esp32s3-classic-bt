/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Packet decoder on modulated samples: every type, cut into runs at arbitrary points, with timing and
 * frequency offsets, noise and a second transmitter a few MHz away. */
#include "spp_packet.h"
#include "bt_br/bt_gfsk.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define MAX_BITS 2870
#define TOTAL (LEAD_SAMPLES + SPS*MAX_BITS + 4096)
static uint32_t words[TOTAL] __attribute__((aligned(16)));

static float gauss(void)
{
	return sqrtf(-2*logf((rand() + 1.f)/(RAND_MAX + 1.f)))*cosf(6.2831853f*rand()/RAND_MAX);
}

static int trial(unsigned type, size_t len, float amp, float noise, float jam, float jam_mhz)
{
	static float si[TOTAL], sq[TOTAL], ji[TOTAL], jq[TOTAL];
	static uint8_t bits[MAX_BITS + 1], jb[TOTAL/SPS];
	uint8_t data[339], raw[BT_DH_RAW_MAX], ac[68];
	const uint8_t uap = rand(), clk = rand() & 63, llid = 1 + rand() % 2;
	const uint32_t lap = 0x9e8b33 ^ (rand() & 0xffff);
	for (size_t i = 0; i < len; i++) data[i] = rand();
	struct bt_header h = { .lt_addr = 3, .type = type, .flow = 1, .arqn = rand() & 1, .seqn = rand() & 1 };
	size_t n = bt_encode_packet(lap, uap, clk, &h, NULL, llid, data, type == BT_TYPE_DM1 ? len : 0, bits);
	if (bt_dh_max(type)) {
		const size_t bytes = bt_dh_encode(type, uap, clk, llid, data, len, raw);
		for (size_t k = 0; k < 8*bytes; k++) bits[126 + k] = raw[k/8] >> k%8 & 1;
		n = 126 + 8*bytes;
	}
	bt_id_packet(lap, ac);
	memset(si, 0, sizeof(si)); memset(sq, 0, sizeof(sq));
	/* The radio path delivers a packet 8 samples before its nominal time. */
	const int off = LEAD_SAMPLES - 8 + rand() % 9 - 4;
	bt_gfsk_modulate(bits, n, SPS, 0.32f, 0.5f, (rand() % 60 - 30)*1e3f, 1.f, si + off, sq + off);
	for (size_t i = 0; i < sizeof(jb); i++) jb[i] = rand() & 1;
	bt_gfsk_modulate(jb, sizeof(jb), SPS, 0.32f, 0.5f, 0, 0, ji, jq);
	for (int i = 0; i < TOTAL; i++) {
		const float w = 6.2831853f*jam_mhz*i/16, c = cosf(w), s = sinf(w);
		const int I = lrintf(amp*si[i] + noise*gauss() + jam*(ji[i]*c - jq[i]*s));
		const int Q = lrintf(amp*sq[i] + noise*gauss() + jam*(ji[i]*s + jq[i]*c));
		words[i] = (I & 1023) << 10 | (Q & 1023) | (uint32_t)rand() << 20;
	}
	static struct packet k;
	memset(k.raw, 0, sizeof(k.raw));
	packet_begin(&k, ac, 3, uap, clk);
	size_t need = packet_feed(&k, words, 0, HEAD_SAMPLES), at = HEAD_SAMPLES;
	while (at < need) {
		size_t run = 1 + rand() % 1500;
		if (run > need - at) run = need - at;
		/* A run may start anywhere, its buffer keeps the alignment of the ring. */
		static uint32_t copy[1600] __attribute__((aligned(16)));
		memcpy(copy + at%4, words + at, 4*run);
		const size_t before = need;
		need = packet_feed(&k, copy + at%4, at, run);
		if (need > before) return 4;
		at += run;
	}
	if (!k.found || k.h.type != type || k.h.arqn != h.arqn || k.h.seqn != h.seqn) return 1;
	if (type == BT_TYPE_NULL) return need != 0;
	uint8_t l, *d;
	size_t size;
	if (!packet_payload(&k, &l, &d, &size)) return 2;
	if (type != BT_TYPE_DM1 && need > LEAD_SAMPLES + 4 + SPS*n + SPS) return 4;
	return l != llid || size != len || memcmp(d, data, len) ? 3 : 0;
}

/* Of 60 packets with interference. The ESP32-C3 decides on fewer samples. */
#ifdef BT_SOFT_FAST
#define JAMMED_MAX 35
#else
#define JAMMED_MAX 25
#endif

int main(void)
{
	static const struct { unsigned type; size_t max; } t[] = {
		{BT_TYPE_NULL, 0}, {BT_TYPE_DM1, 17}, {BT_TYPE_DH1, 27}, {BT_TYPE_DH3, 183}, {BT_TYPE_DH5, 339} };
	int bad = 0;
	srand(3);
	bt_dh_init();
	for (unsigned i = 0; i < 5; i++) {
		unsigned r[5] = {0}, jammed = 0;
		for (int n = 0; n < 60; n++) r[trial(t[i].type, n & 1 ? t[i].max : rand() % (t[i].max + 1), 150, 8, 0, 0)]++;
		for (int n = 0; n < 60; n++) jammed += trial(t[i].type, t[i].max, 100, 4, 60, 2 + rand() % 3) != 0;
		printf("type %2u: ok %u, header %u, crc %u, data %u, length %u; with interference %u of 60 lost\n",
		       t[i].type, r[0], r[1], r[2], r[3], r[4], jammed);
		bad += r[0] != 60 || jammed > JAMMED_MAX;
	}
	puts(bad ? "packet tests FAILED" : "packet tests passed");
	return bad != 0;
}
