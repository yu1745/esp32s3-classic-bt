/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Application data path of the host layer: credits, long frames, SDP. Also the LMP answers and byte ring. */
#include "bt_br/bt_host.h"
#include "spp_lmp.h"
#include "spp_ring.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>

static size_t space;
static uint8_t got[4096];
static size_t got_n;
static size_t rx_space(void *c) { (void)c; return space; }
static void rx_data(void *c, const uint8_t *p, size_t n) { (void)c; memcpy(got+got_n, p, n); got_n += n; }

static size_t drain(struct bt_host *h, uint8_t *out)
{
	size_t n = 0;
	assert(h->count && h->queue[h->head].llid == 2);
	do {
		struct bt_acl *a = &h->queue[h->head];
		memcpy(out+n, a->data, a->len);
		n += a->len;
		bt_host_ack(h);
	} while (h->count && h->queue[h->head].llid == 1);
	assert((size_t)(out[0] | out[1]<<8)+4 == n);
	return n;
}

static uint8_t crc(const uint8_t *p, unsigned n)
{
	uint8_t r = 0xff;
	while (n--) { r ^= *p++; for (int k = 0; k < 8; k++) r = (r>>1) ^ ((r&1) ? 0xe0 : 0); }
	return 0xff-r;
}

static void feed(struct bt_host *h, unsigned cid, const uint8_t *p, size_t n)
{
	uint8_t b[1100] = { n, n>>8, cid, cid>>8 };
	memcpy(b+4, p, n);
	for (size_t i = 0; i < n+4; i += 27) bt_host_receive(h, i ? 1 : 2, b+i, n+4-i < 27 ? n+4-i : 27);
}

static void uih(struct bt_host *h, int credit, const uint8_t *p, size_t n)
{
	uint8_t f[700] = { 2<<2|3, credit >= 0 ? 0xff : 0xef };
	size_t at = 2;
	if (n < 128) f[at++] = n<<1|1; else { f[at++] = n<<1; f[at++] = n>>7; }
	if (credit >= 0) f[at++] = credit;
	if (n) memcpy(f+at, p, n);
	at += n;
	f[at++] = crc(f, 2);
	feed(h, 65, f, at);
}

static void open_channel(struct bt_host *h, unsigned mtu, unsigned credits)
{
	uint8_t out[1100], pn[] = {3,0xef,21,0x83,17,2,0xf0,7,0,mtu,mtu>>8,0,credits,0x70}, sabm[] = {2<<2|3,0x3f,1,0};
	memset(h, 0, sizeof(*h));
	h->rx_space = rx_space; h->rx_data = rx_data; h->peer[1] = 0x46; h->peer[0] = 0x45;
	feed(h, 65, pn, sizeof(pn));
	assert(drain(h, out) == 18 && out[7] == 0x81 && out[10] == 0xe0);
	assert(h->cfc && h->tx_credits == credits && out[16] == h->rx_credits);
	assert((unsigned)(out[13] | out[14]<<8) == h->mtu);
	sabm[3] = crc(sabm, 3);
	feed(h, 65, sabm, sizeof(sabm));
	assert(h->open);
	drain(h, out); drain(h, out);
	assert(!h->count);
}

static void credits(void)
{
	static struct bt_host h;
	uint8_t p[1000], out[1100];
	for (unsigned i = 0; i < sizeof(p); i++) p[i] = i*7;
	space = 8192;
	open_channel(&h, 1000, 2);
	assert(h.mtu == BT_RFCOMM_CFC_MTU && h.rx_credits == 7);
	/* A small window opens once half of it is gone, then stays quiet. */
	bt_host_grant(&h);
	size_t n = drain(&h, out);
	assert(n == 9 && out[5] == 0xff && out[6] == 1 && 7u+out[7] == h.rx_credits);
	bt_host_grant(&h);
	assert(!h.count);
	/* Long frame in, byte exact. */
	const unsigned before = h.rx_credits;
	got_n = 0;
	uih(&h, -1, p, h.mtu);
	assert(got_n == h.mtu && !memcmp(got, p, got_n) && h.rx_credits == before-1);
	uih(&h, 3, NULL, 0);
	assert(h.tx_credits == 5 && got_n == h.mtu && h.rx_credits == before-1);
	uih(&h, 1, p, 5);
	assert(h.tx_credits == 6 && got_n == h.mtu+5u);
	/* Out: fits exactly 24 fragments, uses a credit, stops at zero. */
	assert(bt_host_send(&h, p, h.mtu));
	assert(h.count == 24 && h.tx_credits == 5);
	n = drain(&h, out);
	assert(n <= 24*BT_HOST_MTU && !(out[6]&1) && (unsigned)(out[6]>>1 | out[7]<<7) == h.mtu);
	h.tx_credits = 1;
	assert(bt_host_send(&h, p, 10) && !bt_host_send_room(&h) && !bt_host_send(&h, p, 1));
	drain(&h, out);
	/* No room at the application: no credits handed out, however often asked. */
	space = 0; h.rx_credits = 0;
	bt_host_grant(&h);
	assert(!h.count);
	/* Corrupt check byte and truncated length are dropped. */
	got_n = 0;
	uint8_t bad[] = {2<<2|3,0xef,3,'a',0x12}, shrt[] = {2<<2|3,0xef,200,1,0};
	feed(&h, 65, bad, sizeof(bad)); feed(&h, 65, shrt, sizeof(shrt));
	assert(!got_n);
}

static void plain(void)
{
	/* No parameter negotiation: no credits, limited by room and the MSC flow bit. */
	static struct bt_host h;
	uint8_t out[1100], sabm[] = {2<<2|3,0x3f,1,0}, msc[] = {3,0xef,9,0xe3,5,2<<2|3,0x8f,0x70};
	memset(&h, 0, sizeof(h));
	h.rx_space = rx_space; h.rx_data = rx_data; h.peer[1] = 0x46;
	sabm[3] = crc(sabm, 3);
	feed(&h, 65, sabm, sizeof(sabm));
	drain(&h, out); drain(&h, out);
	assert(h.open && !h.cfc && h.mtu == 127 && bt_host_send_room(&h) == 127);
	space = 300; assert(bt_host_rx_ready(&h));
	space = 200; assert(!bt_host_rx_ready(&h));
	feed(&h, 65, msc, sizeof(msc));
	drain(&h, out);
	assert(h.peer_stopped && !bt_host_send_room(&h));
}

static void sdp(void)
{
	static struct bt_host h;
	uint8_t out[1100];
	memset(&h, 0, sizeof(h));
	h.peer[0] = 0x45; h.service_name = "Sensor";
	uint8_t u16[] = {6,0,1,0,15,0x35,3,0x19,0x11,1,4,0,0x35,5,0x0a,0,0,0xff,0xff,0};
	feed(&h, 64, u16, sizeof(u16));
	size_t n = drain(&h, out);
	assert(out[4] == 7 && !memcmp(out+n-7, "Sensor", 6));
	uint8_t u128[] = {6,0,1,0,29,0x35,17,0x1c,0,0,0x11,1,0,0,0x10,0,0x80,0,0,0x80,0x5f,0x9b,0x34,0xfb,
			  4,0,0x35,5,0x0a,0,0,0xff,0xff,0};
	feed(&h, 64, u128, sizeof(u128));
	assert(drain(&h, out) == n && out[4] == 7);
	u128[23] ^= 1; /* another vendor's UUID: an empty list, not an error */
	feed(&h, 64, u128, sizeof(u128));
	assert(drain(&h, out) == 14 && out[4] == 7 && out[12] == 0);
	uint8_t search[] = {2,0,1,0,8,0x35,3,0x19,0x11,1,0,9,0};
	feed(&h, 64, search, sizeof(search));
	assert(drain(&h, out) == 18 && out[4] == 3 && out[14] == 1 && out[16] == 1);
	uint8_t attr[] = {4,0,1,0,14,0,1,0,1,4,0,0x35,5,0x0a,0,0,0xff,0xff,0};
	feed(&h, 64, attr, sizeof(attr));
	assert(drain(&h, out) == n-2 && out[4] == 5);
	/* Malformed requests must answer with an error or nothing. */
	srand(1);
	for (int i = 0; i < 200000; i++) {
		uint8_t r[40];
		size_t len = rand() % sizeof(r);
		memcpy(r, i&1 ? u128 : attr, i&1 ? sizeof(u128) : sizeof(attr));
		for (int k = 0; k < 3; k++) r[rand() % sizeof(r)] = rand();
		if (len > 5 && i&2) { r[3] = 0; r[4] = len-5; }
		feed(&h, i&4 ? 65 : 64, r, len);
		h.head = h.count = 0;
		h.peer[1] = 0x46;
	}
}

static void lmp(void)
{
	uint8_t out[17];
	const uint8_t q0[] = {1<<1, 0}, q14[] = {1<<1, 14}, past[] = {1<<1, 200}, sniff[] = {23<<1|1};
	const char *name = "a name longer than fourteen";
	assert(spp_lmp_answer(name, q0, 2, out) == 17 && out[0] == 4 && out[2] == strlen(name) && !memcmp(out+3, name, 14));
	assert(spp_lmp_answer(name, q14, 2, out) == 17 && out[1] == 14 && !memcmp(out+3, name+14, strlen(name)-14+1));
	assert(spp_lmp_answer(name, past, 2, out) == 17 && !out[3]);
	assert(spp_lmp_answer(name, sniff, 1, out) == 3 && out[0] == (4<<1|1) && out[1] == 23);
	assert(!spp_lmp_answer(name, q0, 0, out));
}

static void ring(void)
{
	uint8_t store[64], a[100], b[100];
	struct spp_ring r = { store, sizeof(store), 0xffffffe0u, 0xffffffe0u, 0xffffffe0u };
	unsigned in = 0, out = 0;
	srand(2);
	for (int i = 0; i < 100000; i++) {
		size_t n = rand() % sizeof(a);
		for (size_t j = 0; j < n; j++) a[j] = in+j;
		in += spp_ring_push(&r, a, n);
		assert(spp_ring_used(&r) == in-out && in-out <= sizeof(store));
		n = spp_ring_pop(&r, b, rand() % sizeof(b));
		for (size_t j = 0; j < n; j++) assert(b[j] == (uint8_t)(out+j));
		out += n;
		if (i % 97 == 0) {
			spp_ring_drop(&r);
			assert(!spp_ring_used(&r) && spp_ring_space(&r) == sizeof(store));
			out = in;
		}
	}
}

/* Carry whole packets between two hosts until both are silent. */
static void exchange(struct bt_host *a, struct bt_host *b)
{
	while (a->count || b->count) {
		struct bt_host *const from = a->count ? a : b, *const to = a->count ? b : a;
		const struct bt_acl p = from->queue[from->head];
		bt_host_ack(from);
		bt_host_receive(to, p.llid, p.data, p.len);
	}
}

static void client(void)
{
	static struct bt_host c, s;
	uint8_t p[1000];
	for (unsigned i = 0; i < sizeof(p); i++) p[i] = i*11;
	memset(&c, 0, sizeof(c)); memset(&s, 0, sizeof(s));
	c.rx_space = s.rx_space = rx_space; c.rx_data = s.rx_data = rx_data;
	space = 8192;
	assert(!bt_host_connect(&c, 0) && !bt_host_connect(&c, 31) && bt_host_connect(&c, 1) && !bt_host_connect(&c, 1));
	exchange(&c, &s);
	assert(c.open && s.open && c.cfc && s.cfc && c.mtu == s.mtu && c.mtu == BT_RFCOMM_CFC_MTU);
	for (int i = 0; i < 200; i++) {
		struct bt_host *const from = i & 1 ? &c : &s, *const to = i & 1 ? &s : &c;
		const size_t n = 1 + (i*37) % from->mtu;
		got_n = 0;
		assert(bt_host_send(from, p, n));
		exchange(&c, &s);
		assert(got_n == n && !memcmp(got, p, n));
		bt_host_grant(to);
		exchange(&c, &s);
	}
	/* A server without that channel refuses. */
	memset(&c, 0, sizeof(c)); memset(&s, 0, sizeof(s));
	c.rx_space = s.rx_space = rx_space;
	assert(bt_host_connect(&c, 7));
	exchange(&c, &s);
	assert(!c.open && !s.open);
}

int main(void)
{
	client(); credits(); plain(); sdp(); lmp(); ring();
	puts("link layer host tests passed");
}
