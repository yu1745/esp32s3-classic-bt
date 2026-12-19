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
	case 4: { /* Configuration Request */
		if (n < 4 || le(p)<64 || le(p)>65) return;
		put(v, h->peer[le(p)-64]);
		signal_reply(h, 5, id, v, 6);
		break;
	}
	case 6:
		if (n != 4 || le(p)<64 || le(p)>65 || le(p+2) != h->peer[le(p)-64]) return;
		signal_reply(h, 7, id, p, n);
		h->peer[le(p)-64] = 0;
		if (le(p)==65) h->open = false;
		break;
	case 8: signal_reply(h, 9, id, p, n); break;
	case 10:
		if (n != 2) return;
		put(v, le(p));
		if (le(p) != 2) put(v+2, 1);
		signal_reply(h, 11, id, v, le(p)==2 ? 8 : 4);
		break;
	case 1: case 5: case 7: case 11: break;
	default: signal_reply(h, 1, id, v, 2);
	}
}

/* SDP ServiceSearchAttribute for the single Serial Port service. */
static void sdp(struct bt_host *h, const uint8_t *p, size_t n)
{
	static const uint8_t record[] = {
		0x09,0,0, 0x0a,0,1,0,1,                     /* handle */
		0x09,0,1, 0x35,3,0x19,0x11,1,                /* Serial Port */
		0x09,0,4, 0x35,12, 0x35,3,0x19,1,0,          /* L2CAP */
		                  0x35,5,0x19,0,3,0x08,1,    /* RFCOMM channel 1 */
		0x09,0,5, 0x35,3,0x19,0x10,2,                /* public browse group */
		0x09,0,9, 0x35,8,0x35,6,0x19,0x11,1,0x09,1,0,
		0x09,1,0, 0x25,6,'S','3','-','S','P','P'
	};
	if (n < 5) return;
	uint8_t rsp[sizeof(record)+12] = {1, p[1], p[2], 0, 2, 0, 3};
	if (p[0] != 6 || n < 16 || 5u+256*p[3]+p[4] != n ||
	    p[5] != 0x35 || p[6] != 3 || p[7] != 0x19 || p[n-1] != 0) {
		send_sdu(h, h->peer[0], rsp, 7);
		return;
	}
	unsigned uuid = p[8]*256+p[9];
	bool match = uuid == 0x1101 || uuid == 0x1002 || uuid == 3 || uuid == 0x100;
	unsigned bytes = match ? sizeof(record)+2 : 0;
	if (p[10]*256u+p[11] < bytes+2) { send_sdu(h,h->peer[0],rsp,7); return; }
	rsp[0] = 7; rsp[4] = bytes+5; rsp[6] = bytes+2;
	rsp[7] = 0x35; rsp[8] = bytes;
	if (match) {
		rsp[9] = 0x35; rsp[10] = sizeof(record);
		memcpy(rsp+11, record, sizeof(record));
	}
	send_sdu(h, h->peer[0], rsp, bytes+10);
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

/* Responder: CR=1 for UA/DM responses, 0 for outgoing UIH commands. */
static void rf_send(struct bt_host *h, unsigned dlci, unsigned ctrl, const uint8_t *p, size_t n)
{
	uint8_t frame[131];
	if (n > 127) return;
	frame[0] = (dlci<<2) | (ctrl == 0xef ? 1 : 3);
	frame[1] = ctrl;
	frame[2] = 2*n+1;
	if (n) memcpy(frame+3, p, n);
	frame[3+n] = fcs(frame, ctrl == 0xef ? 2 : 3);
	send_sdu(h, h->peer[1], frame, n+4);
}

static void rf_receive(struct bt_host *h, const uint8_t *p, size_t n)
{
	if (n < 4 || !(p[0]&1) || !(p[2]&1) || (p[2]>>1)+4u != n) return;
	unsigned dlci = p[0]>>2, ctrl = p[1];
	if (p[n-1] != fcs(p, ctrl == 0xef ? 2 : 3)) return;
	if (ctrl == 0x3f || ctrl == 0x53) { /* SABM / DISC */
		if (dlci && dlci != 2) { rf_send(h, dlci, 0x1f, NULL, 0); return; }
		rf_send(h, dlci, 0x73, NULL, 0);
		h->open = dlci && ctrl == 0x3f;
		if (h->open) {
			uint8_t msc[] = {0xe3, 5, (dlci<<2)|3, 0x8d};
			rf_send(h, 0, 0xef, msc, sizeof(msc));
		}
		return;
	}
	if (ctrl != 0xef) return;
	p += 3; n -= 4;
	if (dlci) {
		if (dlci == 2 && h->open && n) rf_send(h, dlci, 0xef, p, n);
		return;
	}
	if (n < 2 || !(p[0]&2) || !(p[1]&1) || (p[1]>>1)+2u != n) return;
	uint8_t ans[127];
	memcpy(ans, p, n);
	ans[0] &= ~2;
	switch (p[0]) {
	case 0x83: /* PN: basic mode, no credit octet, short UIH frames */
		if (n != 10 || p[2] != 2) return;
		ans[3] = 0;
		if (le(p+6) > BT_RFCOMM_MTU) put(ans+6, BT_RFCOMM_MTU);
		ans[9] = 0;
		break;
	case 0xe3: case 0x23: break; /* MSC, TEST */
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
