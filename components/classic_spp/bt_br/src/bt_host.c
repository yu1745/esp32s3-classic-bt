/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "bt_br/bt_host.h"
#include <string.h>


static unsigned le(const uint8_t *p) { return p[0] | p[1]<<8; }
static void put(uint8_t *p, unsigned v) { p[0] = v; p[1] = v>>8; }

bool bt_host_queue(struct bt_host *h, uint8_t llid, const uint8_t *p, size_t n)
{
	unsigned mtu = llid == 3 ? 17 : BT_HOST_MTU;
	if (!n || n > (BT_HOST_QUEUE-h->count)*mtu) return false;
	while (n) {
		struct bt_acl *a = &h->queue[(h->head+h->count++) % BT_HOST_QUEUE];
		a->llid = llid;
		a->len = n > mtu ? mtu : n;
		memcpy(a->data, p, a->len);
		p += a->len;
		n -= a->len;
		llid = 1;
	}
	return true;
}

void bt_host_ack(struct bt_host *h)
{
	if (h->count) { h->head = (h->head+1)%BT_HOST_QUEUE; h->count--; }
}

static bool send_sdu(struct bt_host *h, unsigned cid, const uint8_t *payload, size_t n)
{
	uint8_t buf[1024];
	if (n > sizeof(buf)-4) return false;
	put(buf, n);
	put(buf+2, cid);
	memcpy(buf+4, payload, n);
	return bt_host_queue(h, 2, buf, n+4);
}

static void signal_reply(struct bt_host *h, unsigned op, unsigned id, const uint8_t *p, size_t n)
{
	uint8_t cmd[680];
	if (n > sizeof(cmd)-4) return;
	cmd[0] = op; cmd[1] = id;
	put(cmd+2, n);
	memcpy(cmd+4, p, n);
	send_sdu(h, 1, cmd, n+4);
}

static bool rf_send(struct bt_host *h, unsigned dlci, unsigned ctrl, const uint8_t *p, size_t n);
static unsigned serial_dlci(const struct bt_host *h) { return h->dlci ? h->dlci : 2; }

/* Both directions of our L2CAP channel are configured: start RFCOMM. */
static void configured(struct bt_host *h, unsigned who)
{
	if (!h->initiator || h->configured == 3) return;
	h->configured |= who;
	if (h->configured == 3) rf_send(h, 0, 0x3f, NULL, 0);
}

bool bt_host_connect(struct bt_host *h, uint8_t channel)
{
	const uint8_t req[] = { 3, 0, 65, 0 }; /* RFCOMM, our channel id */
	if (h->initiator || h->peer[1] || !channel || channel > 30) return false;
	h->initiator = true;
	h->dlci = channel << 1;
	if (++h->ident == 0) h->ident++;
	signal_reply(h, 2, h->ident, req, sizeof(req));
	return true;
}

static void signal_command(struct bt_host *h, unsigned op, unsigned id, const uint8_t *p, size_t n)
{
	uint8_t v[12] = {0};
	switch (op) {
	case 2: { /* Connection Request */
		if (n != 4) return;
		unsigned psm = le(p), peer = le(p+2), i = psm == 3;
		put(v+2, peer);
		if (psm != 1 && psm != 3) put(v+4, 2);
		else if (peer < 64 || h->peer[i]) put(v+4, 4);
		else { put(v, 64+i); h->peer[i] = peer; }
		signal_reply(h, 3, id, v, 8);
		if (!le(v+4)) {
			put(v, peer); put(v+2, 0);
			if (++h->ident == 0) h->ident++;
			signal_reply(h, 4, h->ident, v, 4);
		}
		break;
	}
	case 3: /* Connection Response */
		if (n != 8 || !h->initiator || le(p+2) != 65 || le(p+4) || h->peer[1]) return;
		h->peer[1] = le(p);
		put(v, h->peer[1]);
		if (++h->ident == 0) h->ident++;
		signal_reply(h, 4, h->ident, v, 4);
		break;
	case 4: { /* Configuration Request */
		if (n < 4 || le(p)<64 || le(p)>65) return;
		put(v, h->peer[le(p)-64]);
		signal_reply(h, 5, id, v, 6);
		if (le(p) == 65) configured(h, 2);
		break;
	}
	case 5: /* Configuration Response */
		if (n >= 6 && le(p) == 65 && !le(p+4)) configured(h, 1);
		break;
	case 6:
		if (n != 4 || le(p)<64 || le(p)>65 || le(p+2) != h->peer[le(p)-64]) return;
		signal_reply(h, 7, id, p, n);
		h->peer[le(p)-64] = 0;
		if (le(p)==65) h->open = h->cfc = false;
		break;
	case 8: signal_reply(h, 9, id, p, n); break;
	case 10:
		if (n != 2) return;
		put(v, le(p));
		if (le(p) != 2) put(v+2, 1);
		signal_reply(h, 11, id, v, le(p)==2 ? 8 : 4);
		break;
	case 1: case 7: case 11: break;
	default: signal_reply(h, 1, id, v, 2);
	}
}

/* SDP server for the single Serial Port service: search, attribute and combined requests. */
#define SDP_HANDLE 0x00010001u

static unsigned be(const uint8_t *p, unsigned n)
{
	unsigned v = 0;
	while (n--) v = v<<8 | *p++;
	return v;
}

/* Service search pattern at p: bytes used (0: malformed), *match when the record has every UUID. */
static size_t sdp_pattern(const uint8_t *p, size_t n, bool *match)
{
	static const uint8_t base[12] = {0,0,0x10,0,0x80,0,0,0x80,0x5f,0x9b,0x34,0xfb};
	if (n < 2 || p[0] != 0x35 || p[1] > n-2 || !p[1]) return 0;
	size_t end = 2+p[1], i = 2;
	*match = true;
	while (i < end) {
		unsigned size = p[i] == 0x19 ? 2 : p[i] == 0x1a ? 4 : p[i] == 0x1c ? 16 : 0;
		if (!size || size > end-i-1) return 0;
		unsigned uuid = be(p+i+1, size > 4 ? 4 : size);
		if ((size == 16 && memcmp(p+i+5, base, sizeof(base))) ||
		    (uuid != 0x1101 && uuid != 0x1002 && uuid != 3 && uuid != 0x100)) *match = false;
		i += 1+size;
	}
	return end;
}

static void sdp(struct bt_host *h, const uint8_t *p, size_t n)
{
	static const uint8_t record[] = {
		0x09,0,0, 0x0a,0,1,0,1,                     /* handle */
		0x09,0,1, 0x35,3,0x19,0x11,1,                /* Serial Port */
		0x09,0,4, 0x35,12, 0x35,3,0x19,1,0,          /* L2CAP */
		                  0x35,5,0x19,0,3,0x08,1,    /* RFCOMM channel 1 */
		0x09,0,5, 0x35,3,0x19,0x10,2,                /* public browse group */
		0x09,0,9, 0x35,8,0x35,6,0x19,0x11,1,0x09,1,0,
		0x09,1,0, 0x25                               /* name follows */
	};
	const char *name = h->service_name ? h->service_name : "S3-SPP";
	size_t nl = strlen(name);
	if (nl > 64) nl = 64;
	uint8_t rsp[sizeof(record)+1+64+12];
	if (n < 5) return;
	const uint8_t *q = p+5;
	size_t left = n-5, used = 0, bytes = 0, at = 7;
	bool match = false;
	unsigned error = 3, limit = 0;
	rsp[1] = p[1]; rsp[2] = p[2];
	if (be(p+3, 2) != left) goto fail;
	if (p[0] == 2 || p[0] == 6) {
		used = sdp_pattern(q, left, &match);
		if (!used) goto fail;
	} else if (p[0] == 4) {
		if (left < 4) goto fail;
		match = be(q, 4) == SDP_HANDLE;
		used = 4;
		if (!match) { error = 2; goto fail; }
	} else goto fail;
	if (left < used+3) goto fail;
	limit = be(q+used, 2);
	if (p[n-1]) { error = 5; goto fail; } /* answers never need a continuation */
	if (p[0] == 2) {
		if (left != used+3) goto fail;
		rsp[0] = 3;
		rsp[5] = 0; rsp[6] = match;
		rsp[7] = 0; rsp[8] = match;
		at = 9;
		if (match) { rsp[9] = 0; rsp[10] = 1; rsp[11] = 0; rsp[12] = 1; at = 13; }
	} else {
		const size_t rec = sizeof(record)+1+nl;
		rsp[0] = p[0]+1;
		if (p[0] == 6) { rsp[at++] = 0x35; rsp[at++] = match ? rec+2 : 0; }
		if (match) {
			rsp[at++] = 0x35; rsp[at++] = rec;
			memcpy(rsp+at, record, sizeof(record)); at += sizeof(record);
			rsp[at++] = nl;
			memcpy(rsp+at, name, nl); at += nl;
		}
		bytes = at-7;
		if (limit < bytes) goto fail;
		rsp[5] = 0; rsp[6] = bytes;
	}
	rsp[at++] = 0;
	rsp[3] = 0; rsp[4] = at-5;
	send_sdu(h, h->peer[0], rsp, at);
	return;
fail:
	rsp[0] = 1; rsp[3] = 0; rsp[4] = 2; rsp[5] = 0; rsp[6] = error;
	send_sdu(h, h->peer[0], rsp, 7);
}

static uint8_t fcs(const uint8_t *p, unsigned n)
{
	uint8_t r = 0xff;
	while (n--) {
		r ^= *p++;
		for (int k = 0; k < 8; k++) r = (r >> 1) ^ ((r & 1) ? 0xe0 : 0);
	}
	return 0xff-r;
}

/* C/R is 1 in the initiator's commands, UIH included, and in the responses to them.
 * A UIH frame with credits sets P/F and carries one extra octet the length does not count. */
static bool rf_send_credits(struct bt_host *h, unsigned dlci, unsigned ctrl, unsigned credits,
			    const uint8_t *p, size_t n)
{
	uint8_t frame[BT_RFCOMM_CFC_MTU+6];
	size_t at = 0;
	if (n > BT_RFCOMM_CFC_MTU) return false;
	const bool command = ctrl == 0xef || ctrl == 0x3f || ctrl == 0x53;
	frame[at++] = (dlci<<2) | (command == h->initiator ? 3 : 1);
	frame[at++] = credits ? ctrl | 0x10 : ctrl;
	if (n < 128) frame[at++] = 2*n+1;
	else { frame[at++] = 2*n; frame[at++] = n>>7; }
	const size_t head = at;
	if (credits) frame[at++] = credits;
	if (n) memcpy(frame+at, p, n);
	at += n;
	frame[at++] = fcs(frame, ctrl == 0xef ? 2 : head);
	return send_sdu(h, h->peer[1], frame, at);
}

static bool rf_send(struct bt_host *h, unsigned dlci, unsigned ctrl, const uint8_t *p, size_t n)
{
	return rf_send_credits(h, dlci, ctrl, 0, p, n);
}

/* Credits to hand back now, counted as granted. */
static unsigned take_grant(struct bt_host *h)
{
	if (!h->cfc) return 0;
	size_t want = h->rx_space(h->ctx) / h->mtu;
	if (want > BT_RFCOMM_MAX_CREDITS) want = BT_RFCOMM_MAX_CREDITS;
	if (want <= h->rx_credits) return 0;
	unsigned extra = want - h->rx_credits;
	h->rx_credits = want;
	return extra;
}

void bt_host_grant(struct bt_host *h)
{
	/* A frame per returned credit would double the traffic: wait for half the window. */
	if (!h->open || !h->cfc || h->count > BT_HOST_QUEUE/2) return;
	if (h->rx_credits > BT_RFCOMM_MAX_CREDITS/2) return;
	size_t want = h->rx_space(h->ctx) / h->mtu;
	if (want > BT_RFCOMM_MAX_CREDITS) want = BT_RFCOMM_MAX_CREDITS;
	if (want <= h->rx_credits || (h->rx_credits && want - h->rx_credits < 4)) return;
	unsigned extra = take_grant(h);
	if (extra && !rf_send_credits(h, serial_dlci(h), 0xef, extra, NULL, 0)) h->rx_credits -= extra;
}

size_t bt_host_send_room(const struct bt_host *h)
{
	if (!h->open || h->count > 26) return 0;
	if (h->cfc ? !h->tx_credits : h->peer_stopped) return 0;
	return h->mtu;
}

bool bt_host_send(struct bt_host *h, const uint8_t *p, size_t n)
{
	if (!n || n > bt_host_send_room(h)) return false;
	unsigned extra = take_grant(h);
	if (!rf_send_credits(h, serial_dlci(h), 0xef, extra, p, n)) { h->rx_credits -= extra; return false; }
	if (h->cfc) h->tx_credits--;
	return true;
}

bool bt_host_rx_ready(const struct bt_host *h)
{
	/* Leave room in the queue for the longest reply to a complete SDU. */
	if (h->count > BT_HOST_QUEUE - 8) return false;
	return !h->rx_data || !h->open || h->cfc || h->rx_space(h->ctx) >= 2u*h->mtu;
}

static void rf_opened(struct bt_host *h)
{
	h->open = true;
	h->peer_stopped = false;
	if (!h->mtu) h->mtu = 127; /* no parameter negotiation */
	const uint8_t msc[] = {0xe3, 5, (serial_dlci(h)<<2)|3, 0x8d};
	rf_send(h, 0, 0xef, msc, sizeof(msc));
}

static unsigned initial_credits(const struct bt_host *h, unsigned mtu)
{
	const size_t fit = h->rx_space(h->ctx) / mtu;
	return fit > 7 ? 7 : fit;
}

/* The multiplexer answered our SABM: negotiate credits and frame size for the serial channel. */
static void rf_negotiate(struct bt_host *h)
{
	h->rx_credits = initial_credits(h, BT_RFCOMM_CFC_MTU);
	uint8_t pn[] = {0x83, 0x11, h->dlci, 0xf0, 7, 0, 0, 0, 0, h->rx_credits};
	put(pn+6, BT_RFCOMM_CFC_MTU);
	rf_send(h, 0, 0xef, pn, sizeof(pn));
}

static void rf_receive(struct bt_host *h, const uint8_t *p, size_t n)
{
	if (n < 4 || !(p[0]&1)) return;
	unsigned dlci = p[0]>>2, ctrl = p[1], head = 3;
	size_t len = p[2]>>1;
	if (!(p[2]&1)) { len |= (size_t)p[3]<<7; head = 4; }
	const bool uih = (ctrl & ~0x10u) == 0xef;
	const bool credit = ctrl == 0xff && dlci && h->cfc;
	if (len+head+credit+1 != n) return;
	if (p[n-1] != fcs(p, uih ? 2 : head)) return;
	if (ctrl == 0x3f || ctrl == 0x53) { /* SABM / DISC */
		if (dlci && dlci != serial_dlci(h)) { rf_send(h, dlci, 0x1f, NULL, 0); return; }
		rf_send(h, dlci, 0x73, NULL, 0);
		if (!dlci || ctrl == 0x53) {
			h->open = h->cfc = false;
			return;
		}
		rf_opened(h);
		return;
	}
	if (h->initiator && ctrl == 0x73 && !h->open) { /* UA */
		if (!dlci) rf_negotiate(h);
		else if (dlci == h->dlci) rf_opened(h);
		return;
	}
	if (ctrl == 0x1f) h->open = h->cfc = false; /* DM */
	if (!uih) return;
	p += head;
	if (dlci) {
		if (dlci != serial_dlci(h) || !h->open) return;
		if (credit) h->tx_credits += *p++;
		if (!len) return;
		if (!h->rx_data) { rf_send(h, dlci, 0xef, p, len); return; }
		if (h->rx_credits) h->rx_credits--;
		h->rx_data(h->ctx, p, len);
		return;
	}
	n = len;
	if (h->initiator && !h->open && n == 10 && p[0] == 0x81 && p[2] == h->dlci) { /* PN response */
		const unsigned mtu = le(p+6);
		h->cfc = (p[3]&0xf0) == 0xe0;
		h->mtu = mtu > BT_RFCOMM_CFC_MTU ? BT_RFCOMM_CFC_MTU : mtu;
		h->tx_credits = h->cfc ? p[9]&7 : 0;
		if (h->mtu >= 23) rf_send(h, h->dlci, 0x3f, NULL, 0);
		return;
	}
	if (n < 2 || n > 127 || !(p[0]&2) || !(p[1]&1) || (p[1]>>1)+2u != n) return;
	uint8_t ans[127];
	memcpy(ans, p, n);
	ans[0] &= ~2;
	switch (p[0]) {
	case 0x83: { /* PN */
		if (n != 10 || p[2] != serial_dlci(h)) return;
		const bool cfc = h->rx_data && (p[3]&0xf0) == 0xf0;
		unsigned mtu = le(p+6), limit = cfc ? BT_RFCOMM_CFC_MTU : BT_RFCOMM_MTU;
		if (mtu < 23) return; /* below the specified minimum */
		if (mtu > limit) mtu = limit;
		if (!h->open) {
			h->mtu = mtu;
			h->cfc = cfc;
			h->tx_credits = cfc ? p[9]&7 : 0;
			h->rx_credits = 0;
			if (cfc) h->rx_credits = initial_credits(h, mtu);
		}
		ans[3] = cfc ? 0xe0 : 0;
		put(ans+6, mtu);
		ans[9] = h->rx_credits;
		break;
	}
	case 0xe3:
		if (n >= 4 && p[2]>>2 == serial_dlci(h)) h->peer_stopped = p[3]&2;
		break;
	case 0x23: break; /* TEST */
	default: ans[0] = 0x11; ans[1] = 3; ans[2] = p[0]; n = 3;
	}
	rf_send(h, 0, 0xef, ans, n);
}

static void receive_sdu(struct bt_host *h, unsigned cid, const uint8_t *p, size_t n)
{
	if (cid == 64 && h->peer[0]) sdp(h, p, n);
	else if (cid == 65 && h->peer[1]) rf_receive(h, p, n);
	else if (cid == 1) {
		while (n >= 4) {
			size_t len = le(p+2);
			if (!p[1] || len > n-4) return;
			signal_command(h, p[0], p[1], p+4, len);
			p += len+4; n -= len+4;
		}
	}
}

bool bt_host_receive(struct bt_host *h, uint8_t llid, const uint8_t *p, size_t n)
{
	if (llid == 2) h->used = 0;
	else if (llid != 1 || !h->used) return false;
	if (n > sizeof(h->rx)-h->used) { h->used = 0; return false; }
	memcpy(h->rx+h->used, p, n);
	h->used += n;
	if (h->used < 4) return true;
	size_t total = 4+le(h->rx);
	if (total > sizeof(h->rx) || h->used > total) { h->used = 0; return false; }
	if (h->used == total) {
		receive_sdu(h, le(h->rx+2), h->rx+4, total-4);
		h->used = 0;
	}
	return true;
}
