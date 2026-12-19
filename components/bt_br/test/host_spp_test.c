/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "bt_br/bt_host.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static void drain(struct bt_host *h, uint8_t *buf, size_t size)
{
	size_t i = 0;
	while (h->count) {
		struct bt_acl *a = &h->queue[h->head];
		assert(a->llid == (i ? 1 : 2));
		assert(i + a->len <= size);
		memcpy(buf+i, a->data, a->len);
		i += a->len;
		bt_host_ack(h);
	}
	assert(i == size);
}

int main(void)
{
	struct bt_host h = {0};
	uint8_t echo[52] = {48,0,1,0,8,7,44,0}, out[1024];
	for (int k = 8; k < 52; k++) echo[k] = k;
	for (unsigned split = 1; split < sizeof(echo); split++) {
		assert(!bt_host_receive(&h, 1, echo, split));
		assert(bt_host_receive(&h, 2, echo, split));
		assert(!h.count);
		assert(bt_host_receive(&h, 1, echo+split, sizeof(echo)-split));
		drain(&h, out, sizeof(echo));
		assert(out[4] == 9);
		out[4] = 8;
		assert(!memcmp(echo, out, sizeof(echo)));
	}
	uint8_t bad[] = {0xff,0xff,1,0};
	assert(!bt_host_receive(&h, 2, bad, sizeof(bad)));
	assert(!h.count && !h.used);
	h.peer[1] = 0x46;
	const uint8_t sabm[] = {4,0,65,0,3,0x3f,1,0x1c};
	assert(bt_host_receive(&h, 2, sabm, sizeof(sabm)));
	drain(&h, out, 8);
	assert(out[2] == 0x46 && out[5] == 0x73 && out[7] == 0xd7);
	h.open = true;
	uint8_t data[] = {7,0,65,0,11,0xef,7,'a',0,'b',0x9a};
	assert(bt_host_receive(&h, 2, data, sizeof(data)));
	drain(&h, out, sizeof(data));
	assert(out[4] == 9 && !memcmp(data+7,out+7,3));
	data[10] ^= 1;
	assert(bt_host_receive(&h, 2, data, sizeof(data)));
	assert(!h.count);
	/* PN request with credits: negotiate non-credit mode and 112-byte MTU. */
	uint8_t pn[] = {14,0,65,0,3,0xef,21,0x83,17,2,0xf0,7,0,0xff,1,0,7,0x70};
	assert(bt_host_receive(&h, 2, pn, sizeof(pn)));
	drain(&h, out, sizeof(pn));
	assert(out[7] == 0x81 && !out[10] && out[13] == BT_RFCOMM_MTU && !out[14] && !out[16]);
	uint8_t full[BT_RFCOMM_MTU + 8] = {BT_RFCOMM_MTU+4,0,65,0,11,0xef,2*BT_RFCOMM_MTU+1};
	for (unsigned j = 0; j < BT_RFCOMM_MTU; j++) full[7+j] = j;
	full[sizeof(full)-1] = 0x9a;
	for (unsigned pass = 0; pass < 20; pass++) {
		for (unsigned j = 0; j < sizeof(full); j += BT_HOST_MTU)
			assert(bt_host_receive(&h, j ? 1 : 2, full+j, BT_HOST_MTU));
		assert(h.count == 5);
		drain(&h, out, sizeof(full));
		assert(!memcmp(out+7, full+7, BT_RFCOMM_MTU));
	}
	puts("SPP host tests passed");
}
