/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "spp_link.h"

#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "esp_mac.h"
#include "esp_random.h"

#include "bt_br/bt_bb.h"
#include "bt_br/bt_host.h"
#include "bt_br/bt_rx.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "radio.h"
#include "spp_lmp.h"
#include "spp_packet.h"

#define SLOT        (625 * US)
#define FRAME       (2 * SLOT)     /* the peer's slot and our reply */
#define IDLE_FRAMES 2000           /* 2.5 s without a valid header: link lost */
#define START_FRAMES 32            /* the first header must arrive by then */
#define YIELD_FRAMES 1600          /* let the idle task run every 2 s: it feeds the task watchdog */
#define SCAN_GAIN   26
#define BUSY_FRAMES 40             /* as central: poll every frame this long after the last data, */
#define POLL_FRAMES 8              /* then only now and then */
#if CONFIG_CLASSIC_SPP_SLEEP
#define SLEEPS 1                   /* the idle task runs in the pauses, no need to yield for it */
#else
#define SLEEPS 0
#endif
#define PACKET_SAMPLES 6016
#define ID_SAMPLES 1344            /* an ID with 8 us before and after it */
#define TIMEOUTS_MAX 50            /* captures in a row an interrupt or cache miss may spoil */

/* One gain step is about 1 dB. Aim at a third of the ADC range: a fade or a stronger
 * channel then still fits. Each channel fades on its own. */
static uint8_t adapt(uint8_t gain, unsigned amp, bool synced)
{
	if (amp > 420) return gain > 6 ? gain - 6 : 0;
	if (amp > 300) return gain > 2 ? gain - 2 : 0;
	if (synced && amp < 110 && gain < RADIO_GAIN_MAX) return gain + 3 > RADIO_GAIN_MAX ? RADIO_GAIN_MAX : gain + 3;
	return gain;
}

/* The gain for a link from the level its first packet arrived with. */
static uint8_t settle(uint8_t gain, unsigned amp)
{
	for (unsigned a = amp; a > 300 && gain > 6; a /= 2) gain -= 6;
	for (unsigned a = amp ? amp : 1; a < 100 && gain < RADIO_GAIN_MAX - 6; a *= 2) gain += 6;
	return gain;
}

static struct packet packet;
static bool wake_rx;
static size_t rx_space(void *ctx) { return spp_ring_space(&((struct spp_link *)ctx)->rx); }

static void rx_data(void *ctx, const uint8_t *p, size_t n)
{
	struct spp_link *l = ctx;
	l->stats.rx_bytes += spp_ring_push(&l->rx, p, n);
	wake_rx = true;
}

/* Work done while the radio captures a packet, time the CPU would spend spinning. */
struct work {
	struct spp_link *l;
	struct bt_host *h;
	const struct bt_fhs *fhs;   /* of the central */
	bool master;                /* we are the central */
	bool deaf;                  /* as central: nothing sent in the last frame, so no answer comes */
	uint32_t central, c;        /* hop address, clock of the peer's slot */
	int seq;
	unsigned sent;              /* queue entries in the packet waiting for an acknowledgement */
	unsigned head;              /* entries in the packet at the queue head once it was on the air: a
	                             * repetition must not differ */
	unsigned entries;           /* in the predicted reply */
	unsigned max_slots;         /* the central lets us use */
	bool peer_flow, detach, open, was_open;
	uint8_t peer[6];
	uint8_t llid;               /* accepted payload, handled in the next capture */
	size_t size;
	const uint8_t *data;
	struct bt_header resp;      /* the predicted reply */
	int rc;
	struct packet *rx;
};

static void handle_payload(struct work *w)
{
	struct spp_link *l = w->l;
	struct bt_host *h = w->h;
	const size_t size = w->size;
	if (!size) return;
	w->size = 0;
	if (w->llid == 3) {
		uint8_t reply[17];
		/* The peripheral ends the setup after the central. */
		const bool last = w->master && w->data[0] >> 1 == LMP_SETUP_COMPLETE;
		const size_t n = last ? 0 : spp_lmp_answer(l->name, w->data, size, reply);
		if (n) bt_host_queue(h, 3, reply, n);
		if (w->master && size > 1 && w->data[0] >> 1 == LMP_ACCEPTED && w->data[1] == LMP_HOST_CONNECTION) {
			const uint8_t done = LMP_SETUP_COMPLETE << 1;
			bt_host_queue(h, 3, &done, 1);
		}
		if (w->data[0] >> 1 == LMP_SETUP_COMPLETE) {
			/* No FEC. Packet size 1: one slot, 3: five slots. */
			const uint8_t pref[] = { LMP_PREFERRED_RATE << 1 | !w->master, 1 | (SPP_MAX_SLOTS > 1 ? 3 : 1) << 1 };
			bt_host_queue(h, 3, pref, sizeof(pref));
			if (SPP_MAX_SLOTS > 1) {
				const uint8_t slots[] = { LMP_MAX_SLOT << 1 | !w->master, SPP_MAX_SLOTS };
				bt_host_queue(h, 3, slots, sizeof(slots));
			}
			if (w->master) bt_host_connect(h, l->channel);
		}
		if (w->data[0] >> 1 == LMP_MAX_SLOT && size > 1) w->max_slots = w->data[1];
	} else bt_host_receive(h, w->llid, w->data, size);
	if (h->open == w->open) return;
	w->open = h->open;
	w->was_open |= w->open;
	if (w->open) { spp_ring_drop(&l->rx); spp_ring_drop(&l->tx); l->stats.connections++; }
	l->open = w->open;
	l->changed(w->open, w->peer);
}

/* Handle the last payload, move one frame from the application to the baseband queue, return credits and wake tasks. */
static void serve_host(struct work *w)
{
	struct spp_link *l = w->l;
	struct bt_host *h = w->h;
	static uint8_t frame[BT_RFCOMM_CFC_MTU];
	handle_payload(w);
	if (wake_rx) { wake_rx = false; l->rx_ready(); }
	size_t n = l->open && !w->detach ? bt_host_send_room(h) : 0;
	if (n > sizeof(frame)) n = sizeof(frame);
	if (n && (n = spp_ring_pop(&l->tx, frame, n)) != 0) {
		bt_host_send(h, frame, n);
		l->stats.tx_bytes += n;
		l->tx_ready();
	}
	bt_host_grant(h);
	l->queued = h->count;
}

static void idle_work(void *arg)
{
	struct work *w = arg;
	serve_host(w);
}

/* Queue entries for one packet from entry at on, and its type. Fragments of one SDU are contiguous. */
static unsigned choose(const struct work *w, unsigned at, uint8_t *type)
{
	const struct bt_host *h = w->h;
	const struct bt_acl *first = &h->queue[(h->head + at) % BT_HOST_QUEUE];
	unsigned n = 1, limit = w->max_slots >= 5 ? 12 : w->max_slots >= 3 ? 6 : 1;
	*type = first->llid == 3 ? BT_TYPE_DM1 : BT_TYPE_DH1;
	if (first->llid == 3 || SPP_MAX_SLOTS == 1) return 1;
	if (!at && w->head) n = w->head;
	else while (n < limit && at + n < h->count && h->queue[(h->head + at + n) % BT_HOST_QUEUE].llid == 1) n++;
	if (n > 6) *type = BT_TYPE_DH5;
	else if (n > 1) *type = BT_TYPE_DH3;
	return n;
}

/* Predict the reply in the slot at clock c + 2 * slots and render it. */
static void render_reply(struct work *w, unsigned slots)
{
	struct bt_host *h = w->h;
	static uint8_t bits[400];
	const uint32_t c = w->c + 2*slots;
	/* Predict the acknowledgement so consecutive slots can carry distinct packets. */
	const unsigned advance = w->sent;
	const struct bt_acl *pkt = &h->queue[(h->head + advance) % BT_HOST_QUEUE];
	uint8_t type = BT_TYPE_NULL;
	w->entries = 0;
	if (h->count > advance && (w->peer_flow || pkt->llid == 3)) w->entries = choose(w, advance, &type);
	const bool ready = bt_host_rx_ready(h);
	w->resp = (struct bt_header){ .lt_addr = w->fhs->lt_addr,
		.flow = ready && h->count < BT_HOST_QUEUE - 26,
		.type = type, .seqn = w->seq ^ (advance != 0), .arqn = ready && !w->deaf };
	/* Only a packet from the central may be answered, a POLL must be. */
	if (w->master && type == BT_TYPE_NULL) w->resp.type = BT_TYPE_POLL;
	const unsigned mhz = 2402 + bt_hop_connection(w->central, c);
#if CONFIG_CLASSIC_SPP_MULTI_SLOT
	if (packet_slots(type) > 1) {
		static uint8_t data[339], raw[BT_DH_RAW_MAX];
		size_t len = 0;
		for (unsigned i = 0; i < w->entries; i++) {
			const struct bt_acl *a = &h->queue[(h->head + advance + i) % BT_HOST_QUEUE];
			memcpy(data + len, a->data, a->len);
			len += a->len;
		}
		bt_encode_packet(w->fhs->lap, w->fhs->uap, (c >> 1) & 63, &w->resp, NULL, 0, NULL, 0, bits);
		const size_t bytes = bt_dh_encode(type, w->fhs->uap, (c >> 1) & 63, pkt->llid, data, len, raw);
		w->rc = radio_stage_long(bits, raw, bytes, mhz);
		return;
	}
#endif
	const size_t len = bt_encode_packet(w->fhs->lap, w->fhs->uap, (c >> 1) & 63, &w->resp, NULL,
					    pkt->llid, pkt->data, w->entries ? pkt->len : 0, bits);
	w->rc = radio_stage(bits, len, mhz);
}

static void reply_work(void *arg)
{
	struct work *w = arg;
	serve_host(w);
	memset(w->rx->raw, 0, sizeof(w->rx->raw)); /* the last payload is handled */
	render_reply(w, 1);
}

#if CONFIG_CLASSIC_SPP_MULTI_SLOT
static size_t stream_work(void *arg, const uint32_t *words, size_t from, size_t count)
{
	struct work *w = arg;
	const size_t need = packet_feed(w->rx, words, from, count);
	/* A longer packet moves our slot, and with it whitening and frequency. */
	if (!from && w->rx->found && packet_slots(w->rx->h.type) > 1) render_reply(w, packet_slots(w->rx->h.type));
	return need;
}
#endif

struct link_start {
	const struct bt_fhs *fhs;   /* the central: address, LT_ADDR */
	uint32_t first;             /* clock of the peer's first slot, and its start */
	uint64_t epoch;
	uint8_t gain;
	bool master;
	int skew;                   /* as central: delay of the peer's slots */
	uint8_t peer[6];
};

/* Both roles are one loop over frames of the peer's slot and ours after it. Render our packet while listening, then
 * send it only if the received header confirms the predicted acknowledgement and any payload has a valid CRC.
 * The peripheral follows the central's slots, and stays silent if the prediction failed. The central keeps its own and
 * must send to get an answer: then it renders again. Without the time for that it stays silent for a frame, and in the
 * next one, deaf, it sends without listening. Returns 1 if the peer was never heard. */
static int link_run(struct spp_link *l, const struct link_start *s)
{
	static struct bt_host host;
	static uint8_t cac[68], gains[79];
	const struct bt_fhs *const fhs = s->fhs;
	const uint32_t central = ((fhs->uap & 15u) << 24) | fhs->lap, first = s->first;
	struct work work = { .l = l, .h = &host, .fhs = fhs, .master = s->master, .central = central,
		.peer_flow = true, .max_slots = 1, .rx = &packet };
	uint64_t epoch = s->epoch;
	bool detach = false, heard = false;
	int last_seq = -1, seq = 1, rc = 0, skew = s->skew;
	unsigned patience = 0, timeouts = 0;
	uint64_t last = 0, yielded = 0, detach_by = 0, busy = 0;
	const uint64_t start = radio_now(), slept = radio_slept;

	memcpy(work.peer, s->peer, sizeof(work.peer));
	bt_id_packet(fhs->lap, cac);
	memset(&host, 0, sizeof(host));
	host.rx_space = rx_space;
	host.rx_data = rx_data;
	host.ctx = l;
	host.service_name = l->service;
	memset(gains, l->rx_gain >= 0 ? l->rx_gain : s->gain, sizeof(gains));
	if (s->master) {
		const uint8_t pdu = LMP_HOST_CONNECTION << 1;
		bt_host_queue(&host, 3, &pdu, 1);
	}

	for (uint64_t k = 0; k - last < IDLE_FRAMES; k++) {
		const uint32_t c = (first + k*4) & 0xfffffff;
		uint64_t at = epoch + k*FRAME;
		const bool deaf = work.deaf;
		if (!heard && k > START_FRAMES) return 1;
		work.deaf = s->master; /* until we send */
		if (k - yielded > 2*YIELD_FRAMES) { /* no quiet moment so far, see below */
			yielded = k;
			if (!SLEEPS) vTaskDelay(1);
		}
		if (radio_now() + 12*US > at) { work.sent = 0; continue; }
		const unsigned ch = bt_hop_connection(central, c);
		radio_gain(gains[ch]);
		if ((rc = radio_tune(2402 + ch)) != 0) break;

		/* Without a serial channel there is no reason to keep a link we made. */
		if (s->master && !host.open && (work.was_open || k > 4000)) l->disconnect = true;
		if ((l->stop || l->disconnect) && !detach) {
			const uint8_t pdu[] = { LMP_DETACH << 1 | !s->master, 0x13 }; /* remote user terminated */
			detach = bt_host_queue(&host, 3, pdu, sizeof(pdu));
			if (!detach_by) detach_by = k + 400;
		}
		if (detach_by && (k > detach_by || (detach && !host.count))) break;

		work.c = c;
		work.seq = seq;
		work.detach = detach_by != 0;
		uint64_t t0;
		if (radio_now() > at - 8*US) { work.sent = 0; l->stats.late_slots++; continue; }
		const uint32_t *words;
		bool again = false;         /* as central: the rendered packet is wrong */
		if (deaf) {
			work.sent = 0;
			work.deaf = true;
			if (host.count || k - busy < BUSY_FRAMES || k % POLL_FRAMES == 0) {
				reply_work(&work);
				if ((rc = work.rc) != 0) break;
				packet.h = (struct bt_header){ .type = BT_TYPE_NULL };
			} else {
				serve_host(&work);
				radio_sleep_until((uint32_t)at);
				while (radio_now() < at) {
				}
				continue;
			}
		} else if (!s->master && k - last > 10) {
			/* Reacquire timing after an idle period: the central's clock drifts
			 * by several symbols while it is not polling. */
			rc = radio_capture(2688, at - 48*US, &words, &t0, idle_work, &work);
			if (rc == -ETIMEDOUT && ++timeouts < TIMEOUTS_MAX) {
				rc = 0;
				l->stats.late_slots++;
				continue;
			}
			if (rc) break;
			timeouts = 0;
			struct bt_rx_detect d;
			bt_rx_scan_fast(words, 2688, fhs->lap, &d);
			if (d.found && d.errors <= 5 && d.sample >= 64) {
				epoch = t0 + (d.sample - 64)*RADIO_SAMPLE - k*FRAME;
				last = k;
			} else l->stats.missed_slots++;
			work.sent = 0;
			continue;
		} else {
			work.deaf = false;
			packet_begin(&packet, cac, fhs->lt_addr, fhs->uap, (c >> 1) & 63);
#if CONFIG_CLASSIC_SPP_MULTI_SLOT
			rc = radio_stream(false, HEAD_SAMPLES, at + skew - 8*US, &t0, reply_work, stream_work, &work);
#else
			rc = radio_capture(PACKET_SAMPLES, at + skew - 8*US, &words, &t0, reply_work, &work);
#endif
			work.deaf = s->master;
			if (rc == -ETIMEDOUT && ++timeouts < TIMEOUTS_MAX) {
				rc = 0;
				work.sent = 0;
				l->stats.late_slots++;
				continue;
			}
			if (rc || (rc = work.rc) != 0) break;
			timeouts = 0;
#if !CONFIG_CLASSIC_SPP_MULTI_SLOT
			packet_feed(&packet, words, 0, PACKET_SAMPLES);
#endif
			if (l->rx_gain < 0) gains[ch] = adapt(gains[ch], packet.amp, packet.synced);
			l->stats.rx_gain = gains[ch];
			if (!packet.found) {
				l->stats.missed_slots++;
				if (!s->master) continue;
				again = true;
				packet.h = (struct bt_header){ .type = BT_TYPE_NULL };
			} else if (s->master) skew += packet.shift*RADIO_SAMPLE;
			else {
				epoch += packet.shift*RADIO_SAMPLE;
				at += packet.shift*RADIO_SAMPLE;
			}
			if (!again) {
				heard = true;
				last = k;
				work.peer_flow = packet.h.flow;
				l->stats.rx_packets++;
				l->channel_rx[ch]++;
			}
		}

		const struct bt_header h = packet.h;
		const unsigned slots = packet_slots(h.type);
		const uint64_t here = k;
		k += (slots + 1)/2 - 1; /* the frame ends with our slot, used or not */
		if (work.sent && !again) {
			if (h.arqn) {
				for (unsigned i = 0; i < work.sent; i++) bt_host_ack(&host);
				work.head = 0;
				seq ^= 1;
			} else l->stats.retransmits++;
			work.sent = 0;
		}

		uint8_t llid = 0, *data = NULL;
		size_t size = 0;
		const bool payload = h.type != BT_TYPE_POLL && h.type != BT_TYPE_NULL;
		/* One in 65536 damaged packets has a valid CRC. Nearly all of them also have weak symbols, and
		 * only 2 % of the good ones: ask for a repetition, less strictly each time. */
		bool good = !payload || packet_payload(&packet, &llid, &data, &size);
		if (good && payload && packet.weak > patience) {
			good = false;
			patience = 2*patience + 1;
		} else if (good && payload) patience = 0;
		if (!good) {
			l->stats.crc_errors++;
			l->channel_bad[ch]++;
			if (!s->master) continue;
			again = true;
		} else if (payload && work.resp.arqn && last_seq != h.seqn) {
			last_seq = h.seqn;
			work.llid = llid;
			work.data = data;
			work.size = size;
		}

		if (again) {
			work.sent = 0;
			work.seq = seq;
			work.deaf = true;
			render_reply(&work, slots);
			if ((rc = work.rc) != 0) break;
		}
		const struct bt_header resp = work.resp;
		const size_t pending = host.count;
		const bool detached = size && llid == 3 && data[0] >> 1 == LMP_DETACH;
		if (payload || pending) busy = k;
		if (s->master ? !deaf && !pending && k - busy > BUSY_FRAMES : h.type == BT_TYPE_NULL && !pending) goto idle;
		/* A refused acknowledgement invalidates the predicted packet. Stay silent for one slot. */
		if (resp.type != BT_TYPE_NULL && resp.type != BT_TYPE_POLL && (!pending || resp.seqn != seq)) continue;
		const uint64_t target = at + slots*SLOT;
		if ((int32_t)(target - radio_now())/US < RADIO_LEAD_US) { l->stats.late_slots++; continue; }
		const unsigned taken = packet_slots(resp.type);
		k = here + (slots + taken)/2 - 1;
		const unsigned next = bt_hop_connection(central, first + (k + 1)*4);
		radio_gain(gains[next]);
		rc = radio_send(target, 2402 + next);
		if (rc == -ETIME) {
			rc = 0;
			l->stats.late_slots++;
			continue;
		}
		if (rc) break;
		l->stats.tx_packets++;
		work.sent = work.head = work.entries;
		work.deaf = false;
		if (detached) break;
idle:
		/* Prefer a quiet moment, but do not wait for one longer than the watchdog allows. */
		if (k - yielded > (host.count ? YIELD_FRAMES + 800 : YIELD_FRAMES)) {
			yielded = k;
			l->stats.cpu_percent = 100 - 100*(radio_slept - slept)/(radio_now() - start);
			if (!SLEEPS) vTaskDelay(1);
		}
	}
	const uint64_t wall = radio_now() - start;
	if (wall) l->stats.cpu_percent = 100 - 100*(radio_slept - slept)/wall;
	handle_payload(&work);
	if (wake_rx) { wake_rx = false; l->rx_ready(); }
	l->queued = 0;
	l->disconnect = false;
	l->open = false;
	if (work.open) l->changed(false, work.peer);
	return rc;
}

/* Position of an ID packet in a capture around its slot, -1 if there is none. */
static int find_id(const uint32_t *words, size_t n, uint32_t lap)
{
	struct bt_rx_detect d;
	bt_rx_scan_fast(words, n, lap, &d);
	/* Judge a hit by its quality. Its amplitude depends on the distance and gain. */
	return d.found && d.errors <= 5 && d.sample >= 64 && fabsf(d.cfo_hz) < 150000 ? d.sample - 64 : -1;
}

#if RADIO_STREAM
static size_t page_work(void *arg, const uint32_t *words, size_t from, size_t count)
{
	return packet_feed(arg, words, from, count);
}
#endif

/* After the first page response: receive the central's FHS, acknowledge it and follow the link. */
static int page_response(struct spp_link *l, uint32_t addr, uint8_t uap, uint32_t clk, uint64_t target,
			 const uint8_t *id, uint8_t gain, bool *linked)
{
	uint64_t t0;
	static uint8_t after[294];
	struct bt_fhs fhs;
	const uint32_t tx = 2402 + bt_hop_page_response(addr, clk, 2, 1);
	uint64_t at = 0;
#if !RADIO_STREAM
	const uint32_t *words;
#endif
	int rc = radio_stage(id, 68, tx);

	if (rc) return rc;
	packet.synced = false;
	/* The central pages twice per slot and sends its FHS at the start of its next slot: half a slot after
	 * our response if we heard the second page, a slot after it if we heard the first. */
#if RADIO_STREAM
	for (int half = 1; half <= 2 && !packet.synced; half++) {
#else
	static unsigned turn; /* no time to look at both */
	for (int half = 2 - (++turn & 1), once = 1; once; once = 0) {
#endif
		at = target + half*SLOT/2;
		memset(&packet, 0, sizeof(packet));
		packet.ac = id;
		packet.page = true;
		if (radio_now() > at - 8*US) continue;
#if RADIO_STREAM
		/* The first run leaves the waveform of the acknowledgement in the shared bank alone. */
		rc = radio_stream(true, 3072, at - 8*US, &t0, NULL, page_work, &packet);
#else
		rc = radio_capture(PACKET_SAMPLES, at - 8*US, &words, &t0, NULL, NULL);
		if (!rc) packet_feed(&packet, words, 0, HEAD_SAMPLES);
#endif
		if (rc) return rc == -ETIMEDOUT ? 0 : rc;
	}
	if (!packet.synced || (RADIO_STREAM && packet.bit < 240)) return 0;
	/* The acknowledgement is due 250 us after the end of the FHS. Send it before decoding: cache misses can take
	 * longer than that. If the FHS turns out to be damaged, the central pages again after 20 ms. */
	const uint64_t ack = at + SLOT;
	if ((int32_t)(ack - radio_now())/US < RADIO_LEAD_US) return 0;
	if ((rc = radio_send(ack, tx)) != 0) return rc == -ETIME ? 0 : rc;
#if !RADIO_STREAM
	packet_feed(&packet, words + HEAD_SAMPLES, HEAD_SAMPLES, PACKET_SAMPLES - HEAD_SAMPLES);
	if (packet.bit < 240) return 0;
#endif
	packet_symbols(&packet, after);
	if (!bt_decode_page_fhs(after, 294, 32 | (((clk >> 12) + 1) & 31), uap, &fhs)) return 0;
	gain = settle(gain, packet.amp);
	const struct link_start s = {
		.fhs = &fhs, .first = ((fhs.clk27_2 + 1) << 2) & 0xfffffff, .epoch = ack + SLOT, .gain = gain,
		.peer = { fhs.nap >> 8, fhs.nap, fhs.uap, fhs.lap >> 16, fhs.lap >> 8, fhs.lap },
	};
	rc = link_run(l, &s);
	*linked = rc != 1;
	return rc == 1 ? 0 : rc;
}

/* A packet encoded in time and rendered while the radio listens: afterwards the time until its slot may be too short. */
struct ahead {
	uint8_t bits[366];
	size_t n;
	unsigned mhz;
	int rc;
};

static void ahead_work(void *arg)
{
	struct ahead *a = arg;
	a->rc = radio_stage(a->bits, a->n, a->mhz);
}

/* Listen for an ID at a cycle. 1: heard, 0: not, negative: the radio failed. */
static int page_listen(uint64_t at, const uint8_t *id, struct ahead *next)
{
	const uint32_t *words;
	uint64_t t0;
	const int rc = radio_capture(ID_SAMPLES, at - 8*US, &words, &t0, next ? ahead_work : NULL, next);
	if (rc) return rc == -ETIMEDOUT ? 0 : rc;
	if (next && next->rc) return next->rc;
	memset(&packet, 0, sizeof(packet));
	packet.ac = id;
	packet.page = true;
	packet_feed(&packet, words, 0, ID_SAMPLES);
	return packet.synced;
}

/* The nth FHS for the peer after its answer on page channel x. */
static void page_fhs(struct ahead *a, const struct bt_fhs *fhs, const uint8_t *peer, unsigned x, unsigned n)
{
	const struct bt_header h = { .type = BT_TYPE_FHS, .flow = 1 };
	const uint32_t lap = (peer[3] << 16) | (peer[4] << 8) | peer[5];
	a->n = bt_encode_packet(lap, peer[2], 32 | ((x + n) & 31), &h, fhs, 0, NULL, 0, a->bits);
	a->mhz = 2402 + bt_hop_page_response(((peer[2] & 15u) << 24) | lap, x << 12, 0, n);
}

/* Page l->target and run the link as its central. The peer may listen for only 11 ms every 1.28 s, so visit the 32 page
 * channels in 22 ms: two IDs, then listen for the answers, each due one slot after its ID. The FHS follows the first answer
 * after a slot, the second after half a slot. Its position and content define our clock, so the second ID need not be at
 * the middle of a slot: half a slot is too short to turn the radio around. */
static int page_out(struct spp_link *l, const struct bt_fhs *self, uint8_t gain)
{
	static uint8_t id[68];
	static struct ahead next;
	const uint8_t *const a = l->target;
	const uint32_t lap = (a[3] << 16) | (a[4] << 8) | a[5], addr = ((a[2] & 15u) << 24) | lap;
	const uint32_t central = ((self->uap & 15u) << 24) | self->lap;
	const uint32_t second = 350*US;
	const struct bt_header poll = { .type = BT_TYPE_POLL, .lt_addr = 1, .flow = 1 };
	struct bt_fhs fhs = *self;
	uint64_t t = radio_now(), yielded = t;
	const uint64_t end = t + 10000000ULL*US;

	fhs.lt_addr = 1;
	bt_id_packet(lap, id);
	radio_gain(gain);
	for (unsigned x = 0; !l->stop && !l->disconnect && t < end; x = (x + 2) & 31) {
		const uint32_t clk[2] = { x << 12, (x + 1) << 12 };
		int rc = radio_stage(id, 68, 2402 + bt_hop_page_scan(addr, clk[0]));
		if (rc) return rc;
		if (!SLEEPS && radio_now() - yielded > 100000ULL*US) {
			vTaskDelay(1);
			yielded = radio_now();
		}
		if (radio_now() + RADIO_EARLY_US*US > t) t = radio_now() + (RADIO_EARLY_US + 50)*US;
		fhs.clk27_2 = (t/FRAME) & 0x3ffffff;
		rc = radio_send(t, 2402 + bt_hop_page_scan(addr, clk[1]));
		if (!rc) rc = radio_stage(id, 68, 2402 + bt_hop_page_scan(addr, clk[1]));
		if (!rc) rc = radio_send(t + second, 2402 + bt_hop_page_response(addr, clk[0], 2, 0));
		unsigned hit = 0;
		if (!rc) {
			rc = page_listen(t + SLOT, id, NULL);
			if (rc == 1) {
				page_fhs(&next, &fhs, a, x, 1);
				ahead_work(&next);
				if (next.rc) return next.rc;
			} else if (!rc) {
				hit = 1;
				page_fhs(&next, &fhs, a, x + 1, 1);
				if ((rc = radio_tune(2402 + bt_hop_page_response(addr, clk[1], 2, 0))) != 0) return rc;
				rc = page_listen(t + second + SLOT, id, &next);
			}
		}
		t += hit && rc == 1 ? second + SLOT + SLOT/2 : FRAME;
		if (rc < 0 && rc != -ETIME) return rc;
		if (rc != 1) continue;

		/* Answered: send the FHS until it is acknowledged. Then both sides hop on our address and clock. */
		uint32_t first = 0;
		bool linked = false;
		for (unsigned n = 1; n <= 4 && !linked; n++, t += FRAME) {
			rc = radio_send(t, 2402 + bt_hop_page_response(addr, clk[hit], 2, n));
			if (rc && rc != -ETIME) return rc;
			const bool sent = !rc;
			first = ((fhs.clk27_2 + 1) << 2) & 0xfffffff;
			fhs.clk27_2 = (fhs.clk27_2 + 1) & 0x3ffffff;
			page_fhs(&next, &fhs, a, x + hit, n + 1);
			if (sent) {
				if ((rc = page_listen(t + SLOT, id, &next)) < 0) return rc;
				linked = rc;
			} else ahead_work(&next);
			if (next.rc) return next.rc;
		}
		if (!linked) continue;
		const size_t n = bt_encode_packet(self->lap, self->uap, (first >> 1) & 63, &poll, NULL, 0, NULL, 0, next.bits);
		if ((rc = radio_stage(next.bits, n, 2402 + bt_hop_connection(central, first))) != 0) return rc;
		rc = radio_send(t, 2402 + bt_hop_connection(central, first + 2));
		if (rc == -ETIME) continue;
		if (rc) return rc;
		struct link_start s = { .fhs = &fhs, .first = first + 2, .epoch = t + SLOT, .gain = settle(gain, packet.amp),
			.master = true, .skew = packet.shift*RADIO_SAMPLE };
		memcpy(s.peer, a, sizeof(s.peer));
		if ((rc = link_run(l, &s)) != 1) return rc;
		radio_gain(gain);
	}
	return 0;
}

int spp_link_init(struct spp_link *l)
{
	bt_dh_init();
	return radio_init(l->tx_power);
}

int spp_link_run(struct spp_link *l)
{
	static uint8_t bits[366];
	uint8_t mac[6];
	if (esp_read_mac(mac, ESP_MAC_BT) != ESP_OK) return -EINVAL;
	struct bt_fhs fhs = {
		.nap = (mac[0] << 8) | mac[1], .uap = mac[2],
		.lap = (mac[3] << 16) | (mac[4] << 8) | mac[5],
		.sr = 1, .class_of_device = l->class_of_device,
	};
	const struct bt_header hdr = { .type = BT_TYPE_FHS, .flow = 1 };
	const uint32_t addr = ((fhs.uap & 15u) << 24) | fhs.lap;
	const uint8_t gain = l->rx_gain >= 0 ? l->rx_gain : SCAN_GAIN;
	uint64_t yielded = radio_now(), turned = yielded;
	uint32_t train = 0;
	unsigned timeouts = 0;

	radio_gain(gain);
	while (!l->stop) {
		uint64_t now = radio_now();
		int rc;
		if (now - yielded > 100000ULL*US) {
			if (!SLEEPS) vTaskDelay(1);
			yielded = now = radio_now();
		}
		if (l->connect) {
			if ((rc = page_out(l, &fhs, gain)) != 0) return rc;
			l->connect = l->disconnect = false;
			radio_gain(gain);
			yielded = turned = radio_now();
			continue;
		}
		/* A quarter of the time goes to inquiry scan. */
		const bool page = !l->discoverable || (now / (100000*US)) % 4 != 0;
		uint32_t clk = (now / (SLOT/2)) & 0xfffffff;
		/* Interlaced scan visits the other train half a cycle away. */
		if (now - turned > 400000ULL*US) {
			train ^= 1u << 16;
			turned = now;
		}
		clk ^= train;
		/* Sample both halves of a page slot even when the local clock
		 * stays on one train for the entire page timeout. */
		if (page && (now / (50000*US)) % 2) clk ^= 1u << 12;
		const uint32_t rx = 2402 + (page ? bt_hop_page_scan(addr, clk) : bt_hop_inquiry_scan(clk));
		const uint32_t tx = 2402 + (page ? bt_hop_page_response(addr, clk, 2, 0) : bt_hop_inquiry_response(clk, 0));
		if ((rc = radio_tune(rx)) != 0) return rc;
		/* Predict the native clock at response time, including rendering. */
		fhs.clk27_2 = ((now + 1500*US) / FRAME) & 0x3ffffff;
		const size_t len = page ? bt_id_packet(fhs.lap, bits)
			: bt_encode_packet(BT_LAP_GIAC, BT_DCI, 0x20 | ((clk >> 12) & 31), &hdr, &fhs, 0, NULL, 0, bits);
		const uint32_t *words;
		uint64_t t0;
		if ((rc = radio_stage(bits, len, tx)) != 0) return rc;
		rc = radio_capture(RADIO_SCAN_SAMPLES, 0, &words, &t0, NULL, NULL);
		if (rc == -ETIMEDOUT && ++timeouts < TIMEOUTS_MAX) continue;
		if (rc) return rc;
		timeouts = 0;
		const int sample = find_id(words, RADIO_SCAN_SAMPLES, page ? fhs.lap : BT_LAP_GIAC);
		if (sample < 0) continue;
		const uint64_t target = t0 + sample*RADIO_SAMPLE + SLOT;
		rc = radio_send(target, page ? 2402 + bt_hop_page_response(addr, clk, 0, 1) : rx);
		if (rc == -ETIME) continue;
		if (rc) return rc;
		if (page) {
			bool linked = false;
			if ((rc = page_response(l, addr, fhs.uap, clk, target, bits, gain, &linked)) != 0) return rc;
			/* A near central is also heard on channels 16 MHz away, where the sample rate folds it onto
			 * ours. Those often belong to the other train: without an answer try that one. */
			if (!linked) {
				train ^= 1u << 16;
				turned = radio_now();
			}
			radio_gain(gain);
		} else {
			vTaskDelay(pdMS_TO_TICKS(10 + esp_random() % 630) + 1);
		}
		yielded = radio_now();
	}
	return 0;
}
