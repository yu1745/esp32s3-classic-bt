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
#include "bt_br/bt_tx.h"
#include "esp_sdr/esp_sdr.h"
#include "sdr_os.h"
#include "spp_lmp.h"
#include "spp_packet.h"

#define RATE        ESP_SDR_RATE_16MSPS
#define US          240            /* CPU cycles per microsecond */
#define SLOT        (625 * US)
#define FRAME       (2 * SLOT)     /* central slot and our reply */
#define SYMBOL      (SPS * 15)     /* cycles */
#define LEAD_US     112            /* least time from the reply decision to its first sample: retuning takes 108 */
#define EARLY_US    175            /* when there is time: cache misses can add 25 to the retuning */
#define IDLE_FRAMES 2000           /* 2.5 s without a valid header: link lost */
#define YIELD_FRAMES 1600          /* let the idle task run every 2 s: it feeds the task watchdog */
#define SCAN_GAIN   26
#define GAIN_MAX    60
#define SCAN_SAMPLES 3072
#define PACKET_SAMPLES 6016
#define TIMEOUTS_MAX 50            /* captures in a row an interrupt or cache miss may spoil */


/* One gain step is about 1 dB. Aim at a third of the ADC range: a fade or a stronger
 * channel then still fits. Each channel fades on its own. */
static uint8_t adapt(uint8_t gain, unsigned amp, bool synced)
{
	if (amp > 420) return gain > 6 ? gain - 6 : 0;
	if (amp > 300) return gain > 2 ? gain - 2 : 0;
	if (synced && amp < 110 && gain < GAIN_MAX) return gain + 3 > GAIN_MAX ? GAIN_MAX : gain + 3;
	return gain;
}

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
	const struct bt_fhs *fhs;
	uint32_t central, c, tx;    /* hop address, clock of the central's slot, reply frequency */
	int seq;
	unsigned sent;              /* queue entries in the packet waiting for an acknowledgement */
	unsigned head;              /* entries in the packet at the queue head once it was on the air: a
	                             * repetition must not differ */
	unsigned entries;           /* in the predicted reply */
	unsigned max_slots;         /* the central lets us use */
	bool peer_flow, detach, open;
	uint8_t peer[6];
	uint8_t llid;               /* accepted payload, handled in the next capture */
	size_t size;
	const uint8_t *data;
	struct bt_header resp;      /* the predicted reply */
	struct bt_tx_report tr;
	int rc;
	uint32_t cycles;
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
		const size_t n = spp_lmp_answer(l->name, w->data, size, reply);
		if (n) bt_host_queue(h, 3, reply, n);
		if (w->data[0] >> 1 == LMP_SETUP_COMPLETE) {
			/* No FEC. Packet size 1: one slot, 3: five slots. */
			const uint8_t pref[] = { LMP_PREFERRED_RATE << 1 | 1, 1 | (SPP_MAX_SLOTS > 1 ? 3 : 1) << 1 };
			bt_host_queue(h, 3, pref, sizeof(pref));
			if (SPP_MAX_SLOTS > 1) {
				const uint8_t slots[] = { LMP_MAX_SLOT << 1 | 1, SPP_MAX_SLOTS };
				bt_host_queue(h, 3, slots, sizeof(slots));
			}
		}
		if (w->data[0] >> 1 == LMP_MAX_SLOT && size > 1) w->max_slots = w->data[1];
	} else bt_host_receive(h, w->llid, w->data, size);
	if (h->open == w->open) return;
	w->open = h->open;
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
	const uint32_t begin = sdr_cycles32();
	serve_host(w);
	w->cycles = sdr_cycles32() - begin;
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
		.type = type, .seqn = w->seq ^ (advance != 0), .arqn = ready };
	memset(&w->tr, 0, sizeof(w->tr));
	w->tx = 2402 + bt_hop_connection(w->central, c);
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
		w->rc = bt_tx_stage_long(bits, raw, bytes, w->tx, &w->tr);
		return;
	}
#endif
	const size_t len = bt_encode_packet(w->fhs->lap, w->fhs->uap, (c >> 1) & 63, &w->resp, NULL,
					    pkt->llid, pkt->data, w->entries ? pkt->len : 0, bits);
	w->rc = bt_tx_stage_receiving(bits, len, w->tx, &w->tr);
}

static void reply_work(void *arg)
{
	struct work *w = arg;
	const uint32_t begin = sdr_cycles32();
	serve_host(w);
	memset(w->rx->raw, 0, sizeof(w->rx->raw)); /* the last payload is handled */
	render_reply(w, 1);
	w->cycles += sdr_cycles32() - begin;
}

#if CONFIG_CLASSIC_SPP_MULTI_SLOT
static size_t stream_work(void *arg, const uint32_t *words, size_t from, size_t count)
{
	struct work *w = arg;
	const uint32_t begin = sdr_cycles32();
	const size_t need = packet_feed(w->rx, words, from, count);
	/* A longer packet moves our slot, and with it whitening and frequency. */
	if (!from && w->rx->found && packet_slots(w->rx->h.type) > 1) render_reply(w, packet_slots(w->rx->h.type));
	w->cycles += sdr_cycles32() - begin;
	return need;
}
#endif

/* Render the reply while listening, then send it only if the received header confirms the
 * predicted acknowledgement and any payload has a valid CRC. */
static int link_run(struct spp_link *l, const struct bt_fhs *fhs, uint32_t first, uint64_t epoch,
		    uint32_t *tail, uint8_t gain)
{
	static struct bt_host host;
	static uint8_t cac[68], gains[79];
	static struct packet packet;
	struct work work = { .l = l, .h = &host, .fhs = fhs, .peer_flow = true, .max_slots = 1, .rx = &packet,
		.peer = { fhs->nap >> 8, fhs->nap, fhs->uap, fhs->lap >> 16, fhs->lap >> 8, fhs->lap } };
	const uint32_t central = ((fhs->uap & 15u) << 24) | fhs->lap;
	bool detach = false;
	int last_seq = -1, seq = 1, rc = 0;
	unsigned patience = 0, timeouts = 0;
	uint64_t last = 0, yielded = 0, detach_by = 0, waited = 0;
	const uint64_t start = sdr_cycles64();

	work.central = central;
	bt_id_packet(fhs->lap, cac);
	memset(&host, 0, sizeof(host));
	host.rx_space = rx_space;
	host.rx_data = rx_data;
	host.ctx = l;
	host.service_name = l->service;
	memset(gains, l->rx_gain >= 0 ? l->rx_gain : gain, sizeof(gains));

	for (uint64_t k = 0; k - last < IDLE_FRAMES; k++) {
		const uint32_t c = (first + k*4) & 0xfffffff;
		uint64_t at = epoch + k*FRAME;
		if (k - yielded > 2*YIELD_FRAMES) { /* no quiet moment so far, see below */
			yielded = k;
			vTaskDelay(1);
		}
		if (sdr_cycles64() + 12*US > at) { work.sent = 0; continue; }
		const unsigned ch = bt_hop_connection(central, c);
		const uint32_t rx = 2402 + ch;
		esp_sdr_rx_preset_gain(gains[ch]);
		if (esp_sdr_get_freq() != rx && (rc = esp_sdr_set_freq(rx)) != 0) break;

		if ((l->stop || l->disconnect) && !detach) {
			const uint8_t pdu[] = { LMP_DETACH << 1 | 1, 0x13 }; /* remote user terminated */
			detach = bt_host_queue(&host, 3, pdu, sizeof(pdu));
			if (!detach_by) detach_by = k + 400;
		}
		if (detach_by && (k > detach_by || (detach && !host.count))) break;

		work.c = c;
		work.seq = seq;
		work.detach = detach_by != 0;
		struct esp_sdr_rx_burst b;
		uint64_t t0, begin = sdr_cycles64();
		if (begin > at - 8*US) { work.sent = 0; l->stats.late_slots++; continue; }
		work.cycles = 0;
		if (k - last > 10) {
			/* Reacquire timing after an idle period: the central's clock drifts
			 * by several symbols while it is not polling. */
			rc = esp_sdr_rx_capture_dac1_work(RATE, 2688, &b, at - 48*US, 1500, &t0, idle_work, &work);
			if (rc == -ETIMEDOUT && ++timeouts < TIMEOUTS_MAX) {
				rc = 0;
				l->stats.late_slots++;
				continue;
			}
			if (rc) break;
			timeouts = 0;
			waited += sdr_cycles64() - begin - work.cycles;
			struct bt_rx_detect d;
			bt_rx_scan_fast(b.words, b.count, fhs->lap, &d);
			if (d.found && d.errors <= 5 && d.sample >= 64) {
				epoch = t0 + (d.sample - 64)*15 - k*FRAME;
				last = k;
			} else l->stats.missed_slots++;
			work.sent = 0;
			continue;
		}
		packet_begin(&packet, cac, fhs->lt_addr, fhs->uap, (c >> 1) & 63);
#if CONFIG_CLASSIC_SPP_MULTI_SLOT
		rc = esp_sdr_rx_stream(false, HEAD_SAMPLES, 1024, at - 8*US, &t0, reply_work, stream_work, &work);
#else
		rc = esp_sdr_rx_capture_dac1_work(RATE, PACKET_SAMPLES, &b, at - 8*US, 1500, &t0, reply_work, &work);
#endif
		if (rc == -ETIMEDOUT && ++timeouts < TIMEOUTS_MAX) {
			rc = 0;
			work.sent = 0;
			l->stats.late_slots++;
			continue;
		}
		if (rc || (rc = work.rc) != 0) break;
		timeouts = 0;
		waited += sdr_cycles64() - begin - work.cycles;
#if !CONFIG_CLASSIC_SPP_MULTI_SLOT
		packet_feed(&packet, b.words, 0, b.count);
#endif
		if (l->rx_gain < 0) gains[ch] = adapt(gains[ch], packet.amp, packet.synced);
		l->stats.rx_gain = gains[ch];
		if (!packet.found) { l->stats.missed_slots++; continue; }

		const struct bt_header h = packet.h;
		const unsigned slots = packet_slots(h.type);
		const uint64_t here = k;
		epoch += packet.shift*15;
		at += packet.shift*15;
		last = k;
		k += (slots + 1)/2 - 1; /* the frame ends with our slot, used or not */
		work.peer_flow = h.flow;
		l->stats.rx_packets++;
		l->channel_rx[ch]++;
		if (work.sent) {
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
			continue;
		}
		if (payload && work.resp.arqn && last_seq != h.seqn) {
			last_seq = h.seqn;
			work.llid = llid;
			work.data = data;
			work.size = size;
		}

		const struct bt_header resp = work.resp;
		const size_t pending = host.count;
		const bool detached = size && llid == 3 && data[0] >> 1 == LMP_DETACH;
		if (h.type == BT_TYPE_NULL && !pending) goto idle;
		/* A refused acknowledgement invalidates the predicted packet. Stay silent for one slot. */
		if (resp.type != BT_TYPE_NULL && (!pending || resp.seqn != seq)) continue;
		memset(tail, 0, ESP_SDR_SAMPLES_MIN*sizeof(*tail));
		const uint64_t target = at + slots*SLOT;
		if ((int32_t)(target - sdr_cycles64())/US < LEAD_US) { l->stats.late_slots++; continue; }
		const unsigned taken = packet_slots(resp.type);
		k = here + (slots + taken)/2 - 1;
		const unsigned next = bt_hop_connection(central, first + (k + 1)*4);
		esp_sdr_rx_preset_gain(gains[next]);
		/* A short packet of a long type leaves milliseconds. Do not open the transmitter early. */
		const uint64_t early = sdr_cycles64();
		while (sdr_cycles64() + EARLY_US*US < target) {
		}
		waited += sdr_cycles64() - early;
		rc = bt_tx_send((uint32_t)target, 2402 + next, &work.tr);
		if (rc) {
			if (work.tr.watchdog_fired || work.tr.session_over_limit) break;
			rc = 0;
			l->stats.late_slots++;
			continue;
		}
		waited += work.tr.t_fire_return - work.tr.t_begin_done;
		l->stats.tx_packets++;
		work.sent = work.head = work.entries;
		if (detached) break;
idle:
		/* Prefer a quiet moment, but do not wait for one longer than the watchdog allows. */
		if (k - yielded > (host.count ? YIELD_FRAMES + 800 : YIELD_FRAMES)) {
			yielded = k;
			l->stats.cpu_percent = 100 - 100*waited/(sdr_cycles64() - start);
			vTaskDelay(1);
		}
	}
	const uint64_t wall = sdr_cycles64() - start;
	if (wall) l->stats.cpu_percent = 100 - 100*waited/wall;
	handle_payload(&work);
	if (wake_rx) { wake_rx = false; l->rx_ready(); }
	l->queued = 0;
	l->disconnect = false;
	l->open = false;
	if (work.open) l->changed(false, work.peer);
	return rc;
}

/* After the first page response: receive the central's FHS, acknowledge it and follow the link. */
static size_t page_work(void *arg, const uint32_t *words, size_t from, size_t count)
{
	return packet_feed(arg, words, from, count);
}

static int page_response(struct spp_link *l, uint32_t addr, uint8_t uap, uint32_t clk, uint64_t target,
			 const uint8_t *id, uint32_t *tail, uint8_t gain, bool *linked)
{
	uint64_t t0;
	struct bt_tx_report tr = {0};
	static uint8_t after[294];
	static struct packet packet;
	packet.synced = false;
	struct bt_fhs fhs;
	const uint32_t tx = 2402 + bt_hop_page_response(addr, clk, 2, 1);
	uint64_t at = 0;

	if (bt_tx_stage(id, 68, tx, &tr)) return 0;
	/* The central pages twice per slot and sends its FHS at the start of its next slot: half a slot after
	 * our response if we heard the second page, a slot after it if we heard the first. */
	for (int half = 1; half <= 2 && !packet.synced; half++) {
		at = target + half*SLOT/2;
		memset(&packet, 0, sizeof(packet));
		packet.ac = id;
		packet.page = true;
		if (sdr_cycles64() > at - 8*US) continue;
		/* The first run leaves the waveform of the acknowledgement in the shared bank alone. */
		if (esp_sdr_rx_stream(true, 3072, 1024, at - 8*US, &t0, NULL, page_work, &packet)) return 0;
	}
	if (packet.bit < 240) return 0;
	/* The acknowledgement is due 250 us after the end of the FHS. Send it before decoding: cache misses can take
	 * longer than that. If the FHS turns out to be damaged, the central pages again after 20 ms. */
	const uint64_t ack = at + SLOT;
	memset(tail, 0, ESP_SDR_SAMPLES_MIN*sizeof(*tail));
	if ((int32_t)(ack - sdr_cycles64())/US < LEAD_US || bt_tx_send((uint32_t)ack, tx, &tr)) return 0;
	packet_symbols(&packet, after);
	if (!bt_decode_page_fhs(after, 294, 32 | (((clk >> 12) + 1) & 31), uap, &fhs)) return 0;
	const uint32_t first = ((fhs.clk27_2 + 1) << 2) & 0xfffffff;
	*linked = true;
	/* Start the link at the level this packet arrived with. */
	for (unsigned a = packet.amp; a > 300 && gain > 6; a /= 2) gain -= 6;
	for (unsigned a = packet.amp ? packet.amp : 1; a < 100 && gain < GAIN_MAX - 6; a *= 2) gain += 6;
	return link_run(l, &fhs, first, ack + SLOT, tail, gain);
}

int spp_link_init(struct spp_link *l)
{
	int rc = esp_sdr_init();
	const int gain = l->rx_gain >= 0 ? l->rx_gain : SCAN_GAIN;
	if (!rc) rc = esp_sdr_rx_set_lpf(0);
	if (!rc) rc = esp_sdr_rx_set_gain(gain);
	if (!rc) rc = bt_tx_init();
	if (!rc) rc = bt_tx_set_power(l->tx_power);
	if (rc) return rc;
	bt_dh_init();
	esp_sdr_fastlock_enable(1);
	esp_sdr_fastlock_set_settle(18);
	for (unsigned mhz = 2402; mhz <= 2480 && !rc; mhz++) rc = esp_sdr_set_freq(mhz);
	return rc;
}

int spp_link_run(struct spp_link *l)
{
	static uint8_t bits[366];
	uint8_t mac[6];
	size_t cap;
	uint32_t *tail = esp_sdr_tx_loop_buf(1, &cap);
	if (esp_read_mac(mac, ESP_MAC_BT) != ESP_OK || !tail || cap < PACKET_SAMPLES) return -EINVAL;
	struct bt_fhs fhs = {
		.nap = (mac[0] << 8) | mac[1], .uap = mac[2],
		.lap = (mac[3] << 16) | (mac[4] << 8) | mac[5],
		.sr = 1, .class_of_device = l->class_of_device,
	};
	const struct bt_header hdr = { .type = BT_TYPE_FHS, .flow = 1 };
	const uint32_t addr = ((fhs.uap & 15u) << 24) | fhs.lap;
	const uint8_t gain = l->rx_gain >= 0 ? l->rx_gain : SCAN_GAIN;
	uint32_t last_rx = 0;
	uint64_t yielded = sdr_cycles64(), turned = yielded;
	uint32_t train = 0;
	unsigned timeouts = 0;

	l->disconnect = false;
	esp_sdr_rx_preset_gain(gain);
	while (!l->stop) {
		uint64_t now = sdr_cycles64();
		if (now - yielded > 100000ULL*US) {
			vTaskDelay(1);
			yielded = now = sdr_cycles64();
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
		int rc;
		if (rx != last_rx) {
			if ((rc = esp_sdr_set_freq(rx)) != 0) return rc;
			last_rx = rx;
			continue;
		}
		/* Predict the native clock at response time, including rendering. */
		fhs.clk27_2 = ((now + 1500*US) / FRAME) & 0x3ffffff;
		const size_t len = page ? bt_id_packet(fhs.lap, bits)
			: bt_encode_packet(BT_LAP_GIAC, BT_DCI, 0x20 | ((clk >> 12) & 31), &hdr, &fhs, 0, NULL, 0, bits);
		struct bt_tx_report tr = {0};
		struct esp_sdr_rx_burst b;
		uint64_t t0;
		if ((rc = bt_tx_stage(bits, len, tx, &tr)) != 0) return rc;
		rc = esp_sdr_rx_capture_dac1_at(RATE, SCAN_SAMPLES, &b, 0, 0, &t0);
		if (rc == -ETIMEDOUT && ++timeouts < TIMEOUTS_MAX) continue;
		if (rc) return rc;
		timeouts = 0;
		struct bt_rx_detect d;
		bt_rx_scan_fast(b.words, b.count, page ? fhs.lap : BT_LAP_GIAC, &d);
		/* Judge a hit by its quality. Its amplitude depends on the distance and gain. */
		if (!d.found || d.errors > 5 || d.sample < 64 || fabsf(d.cfo_hz) > 150000) continue;
		const uint64_t target = t0 + (d.sample - 64)*15 + SLOT;
		memset(tail, 0, ESP_SDR_SAMPLES_MIN*sizeof(*tail));
		if ((int32_t)(target - sdr_cycles64())/US < 160) continue;
		rc = bt_tx_send((uint32_t)target, page ? 2402 + bt_hop_page_response(addr, clk, 0, 1) : rx, &tr);
		if (rc) {
			if (tr.watchdog_fired || tr.session_over_limit) return rc;
			continue;
		}
		if (page) {
			bool linked = false;
			if ((rc = page_response(l, addr, fhs.uap, clk, target, bits, tail, gain, &linked)) != 0) return rc;
			/* A near central is also heard on channels 16 MHz away, where the sample rate folds it onto
			 * ours. Those often belong to the other train: without an answer try that one. */
			if (!linked) {
				train ^= 1u << 16;
				turned = sdr_cycles64();
			}
			esp_sdr_rx_preset_gain(gain);
			last_rx = 0;
		} else {
			sdr_sleep_ms(10 + esp_random() % 630);
		}
		yielded = sdr_cycles64();
	}
	return 0;
}
