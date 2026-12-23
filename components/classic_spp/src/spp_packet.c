/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "spp_packet.h"

#include <stdlib.h>
#include <string.h>

#include "bt_br/bt_rx.h"

/* Most wrong bits accepted in the 64 bit sync word. Noise has about 32. */
#define SYNC_MAX_ERRORS 10
/* A noise header passes the 8 bit HEC once in 256 times and its ARQN bit would acknowledge data the
 * central never got. Its 1/3 FEC repairs about 13 of 54 bits, a real header rarely more than two. */
#define HEADER_MAX_FIXED 5

/* A packet at the known slot timing. p: first sample of the access code, 16 byte aligned.
 * The sync word (symbols 4..67) is balanced, so its mean is the carrier offset. */
static int32_t soft[294];

static int sync_corr(const uint32_t *p, const uint8_t *ac, int from, int n, int32_t *v)
{
	int corr = 0;
	bt_timed_soft(p + SPS*from, v, n);
	for (int k = 0; k < n; k++) corr += ac[from + k] ? v[k] : -v[k];
	return corr;
}

/* Hard decisions for n symbols from symbol from after the access code. */
static void slice(const uint32_t *p, uint8_t *dst, int from, int n, int mean)
{
	bt_timed_soft(p + SPS*(72 + from), soft, n);
	for (int k = 0; k < n; k++) dst[from + k] = soft[k] > mean;
}

/* Slice n symbols after the access code. v holds the 64 values of the sync word. */
static bool timed_bits(const uint32_t *p, const uint8_t *ac, const int32_t *v, uint8_t *dst, int n, int *offset)
{
	int mean = 0, errors = 0;
	for (int k = 0; k < 64; k++) mean += v[k];
	mean /= 64;
	for (int k = 0; k < 64; k++) errors += (v[k] > mean) != ac[4 + k];
	if (errors > SYNC_MAX_ERRORS) return false;
	*offset = mean;
	slice(p, dst, 0, n, mean);
	return true;
}

/* Mean |I|+|Q| over the sync word. */
static unsigned level(const uint32_t *p)
{
	unsigned s = 0;
	for (int j = 4; j < 68; j += 2) s += abs(bt_rx_word_i(p[SPS*j])) + abs(bt_rx_word_q(p[SPS*j]));
	return s/32;
}

unsigned packet_slots(unsigned type)
{
	return type == BT_TYPE_DH5 || type == 14 ? 5 : type == BT_TYPE_DH3 || type == 10 ? 3 : 1;
}

/* Sync, header and payload start from the first run, which holds HEAD_SAMPLES at least. */
static void packet_head(struct packet *k, const uint32_t *words)
{
	/* Track the slot edge with early, on-time and late access code correlations. */
	uint8_t *after = k->head;
	int32_t v[64];
	int best = 0;
	const uint32_t *p = words + LEAD_SAMPLES - 8;
	const int range = k->page ? 20 : 4; /* the first packets of a link may be off by a microsecond */
	for (int off = -range; off <= range; off += 4) {
		int32_t edge[16];
		const int corr = sync_corr(p + off, k->ac, 4, 16, edge);
		if (corr > best) { best = corr; k->shift = off; memcpy(v, edge, sizeof(edge)); }
	}
	p += k->shift;
	sync_corr(p, k->ac, 20, 48, v + 16);
	k->amp = level(p);
	k->synced = best && timed_bits(p, k->ac, v, after, 54, &k->mean);
	if (!k->synced) return;
	int distance = 0;
	for (int i = 0; i < 64; i++) distance += abs(v[i] - k->mean)/64;
	k->doubt = distance/16;
	k->start = p - words + SPS*126;
	if (k->page) { k->bytes = 30; return; }
	bool ok;
	int fixed = 0;
	bt_decode_header(after, k->clk6, k->uap, &k->h, &ok, &fixed);
	k->found = ok && fixed <= HEADER_MAX_FIXED && k->h.lt_addr == k->lt_addr;
	k->bytes = !k->found ? 0 : bt_dh_max(k->h.type) || k->h.type == BT_TYPE_DM1 ? 2 : 0;
}

static void packet_bits(struct packet *k, const uint32_t *words, size_t n)
{
	int32_t v[24];
	while (n) {
		const size_t m = n < 24 ? n : 24; /* with 7 bits before them they fit a word */
		bt_timed_soft(words, v, m);
		const int mean = k->mean, doubt = k->doubt;
		unsigned weak = 0, at = k->bit & 7;
		uint32_t bits = 0;
		for (size_t i = 0; i < m; i++) {
			const int d = v[i] - mean;
			bits |= (uint32_t)(d > 0) << i;
			weak += abs(d) < doubt;
		}
		bits <<= at;
		for (uint8_t *to = k->raw + (k->bit >> 3); bits; bits >>= 8) *to++ |= bits;
		k->bit += m;
		k->weak += weak;
		words += SPS*m;
		n -= m;
	}
}

/* Samples from .. from + count. Returns how many the packet needs in all. */
size_t packet_feed(struct packet *k, const uint32_t *words, size_t from, size_t count)
{
	if (!from) packet_head(k, words);
	for (;;) {
		const size_t end = k->start + 8*SPS*k->bytes;
		if (!k->bytes) return 0;
		size_t at = k->start + SPS*k->bit + k->part;
		const size_t stop = from + count < end ? from + count : end;
		if (at < stop && k->part) {
			while (k->part < SPS && at < stop) k->cut[k->part++] = words[at++ - from];
			if (k->part == SPS) { k->part = 0; packet_bits(k, k->cut, 1); }
		}
		if (at < stop && !k->part) {
			const size_t n = (stop - at)/SPS;
			packet_bits(k, words + (at - from), n);
			at += SPS*n;
			while (at < stop) k->cut[k->part++] = words[at++ - from];
		}
		if (k->bit < 8*k->bytes) {
			/* The capture stops at what we ask for: before the length is known, ask for the longest. */
			return k->bytes == 2 ? k->start + 8*SPS*(k->h.type == BT_TYPE_DM1 ? 30 : bt_dh_max(k->h.type) + 4) : end;
		}
		/* The payload header is in: now the length is known. */
		const size_t bytes = k->bytes != 2 ? k->bytes
			: k->h.type == BT_TYPE_DM1 ? bt_dm1_bytes(k->clk6, k->raw) : bt_dh_bytes(k->h.type, k->clk6, k->raw);
		if (bytes == k->bytes) return end;
		k->bytes = bytes;
	}
}

/* The 294 symbols after the access code of an FHS. */
void packet_symbols(const struct packet *k, uint8_t *after)
{
	memcpy(after, k->head, 54);
	for (int i = 0; i < 240; i++) after[54 + i] = k->raw[i >> 3] >> (i & 7) & 1;
}

/* CRC of the complete packet. */
bool packet_payload(struct packet *k, uint8_t *llid, uint8_t **data, size_t *size)
{
	if (!k->bytes || k->bit < 8*k->bytes) return false;
	if (k->h.type != BT_TYPE_DM1) return bt_dh_decode(k->h.type, k->uap, k->clk6, k->raw, llid, data, size);
	static uint8_t out[20];
	*data = out;
	return bt_dm1_decode(k->uap, k->clk6, k->raw, llid, out, size);
}

void packet_begin(struct packet *k, const uint8_t *ac, uint8_t lt_addr, uint8_t uap, uint8_t clk6)
{
	memset(k, 0, offsetof(struct packet, raw));
	k->ac = ac;
	k->lt_addr = lt_addr;
	k->uap = uap;
	k->clk6 = clk6;
	k->bytes = k->bit = k->start = k->part = 0;
}
