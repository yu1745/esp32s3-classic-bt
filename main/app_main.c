/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* spp_slave: Bluetooth Classic BR SPP slave in software on the S3 radio.
 * Core 1 only. Console commands enable bounded inquiry/page scans and BR SPP echo. */
#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "esp_idf_version.h"
#include "esp_mac.h"
#include "esp_random.h"
#include "esp_system.h"

#include <esp_sdr/esp_sdr.h>

#include "bt_br/bt_bb.h"
#include "bt_br/bt_host.h"
#include "bt_br/bt_gfsk.h"
#include "bt_br/bt_rx.h"
#include "bt_br/bt_tx.h"
#include "lab_shell.h"
#include <stdbool.h>
#include "sdr_os.h"

#define P sdr_console_printf
#define CORE 1
#define CPU_US 240.0
#define NCAP 16380u
#define RATE ESP_SDR_RATE_16MSPS

/* Console benchmarks and active links are mutually exclusive. Borrow DAC
 * bank 2 for scratch so the diagnostic buffers cost no extra permanent RAM. */
struct bench_buffers {
	float b_i[1088], b_q[1088], b_freq[1024];
	int16_t b_si[1024], b_sq[1024];
	uint8_t b_bits[128], b_dec[128];
	struct bt_gfsk_tx b_tx;
	uint32_t b_words[68 * 40];
	int16_t g_f[4096];
	int16_t g_f2[4096];
	struct bt_rx_blocks g_blk;
	uint64_t g_bits[BT_RX_PHASES][17];
};
_Static_assert(sizeof(struct bench_buffers) <= 65536, "benchmark scratch exceeds DAC bank");
static struct bench_buffers *bench;

static void cmd_bench(int reps)
{
	if (reps < 1) reps = 1;
	if (reps > 1000) reps = 1000;
	for (int i = 0; i < 64; i++)
		bench->b_bits[i] = (uint8_t)(((i * 7 + 3) >> 1) & 1);

	bt_gfsk_modulate(bench->b_bits, 64, 16, 0.32f, 0.5f, 0.0f, 0.0f, bench->b_i, bench->b_q);
	for (int i = 0; i < 1024; i++) {
		bench->b_si[i] = (int16_t)(bench->b_i[i] * 512.0f);
		bench->b_sq[i] = (int16_t)(bench->b_q[i] * 512.0f);
	}

	uint64_t t0 = sdr_cycles64();
	for (int r = 0; r < reps; r++)
		bt_gfsk_discriminator(bench->b_i, bench->b_q, 1024, bench->b_freq);
	uint64_t dt = sdr_cycles64() - t0;
	double cyc_samp = (double)dt / ((double)reps * 1024.0);
	P("bench: float discriminator (atan2f) %6.2f cyc/sample; 16380-sample bank %.1f us\n",
	  cyc_samp, cyc_samp * 16380.0 / CPU_US);

	t0 = sdr_cycles64();
	for (int r = 0; r < reps; r++)
		bt_gfsk_demod_bits(bench->b_freq, 1024, 0, 16, 64, 0.0f, bench->b_dec);
	dt = sdr_cycles64() - t0;
	double cyc_bit = (double)dt / ((double)reps * 64.0);
	int errb = 0;
	for (int i = 0; i < 64; i++)
		errb += bench->b_dec[i] != bench->b_bits[i];
	P("bench: integrate-and-dump 16sps %6.2f cyc/bit; 16380 samples (1024 bits) %.1f us (err=%d)\n",
	  cyc_bit, (double)cyc_bit * 1024.0 / CPU_US, errb);

	t0 = sdr_cycles64();
	for (int r = 0; r < reps; r++)
		bt_gfsk_modulate(bench->b_bits, 25, 40, 0.32f, 0.5f, 0.0f, 0.0f, bench->b_i, bench->b_q);
	dt = sdr_cycles64() - t0;
	double cyc_txbit = (double)dt / ((double)reps * 25.0);
	P("bench: float GFSK modulate 40sps %8.1f cyc/bit; 68b ID %.1f us, 366b max %.1f us\n",
	  cyc_txbit, cyc_txbit * 68.0 / CPU_US, cyc_txbit * 366.0 / CPU_US);

	volatile int32_t sink = 0;
	int32_t acc = 0;
	t0 = sdr_cycles64();
	for (int r = 0; r < reps; r++) {
		const int16_t *si = bench->b_si, *sq = bench->b_sq;
		for (int n = 1; n < 1024; n++) {
			acc += (int32_t)sq[n] * si[n - 1] - (int32_t)si[n] * sq[n - 1];
		}
		sink = acc;
	}
	dt = sdr_cycles64() - t0;
	double cyc_isamp = (double)dt / ((double)reps * 1023.0);
	P("bench: int16 cross discriminator %6.2f cyc/sample; 16380-sample bank %.1f us (acc=%ld)\n",
	  cyc_isamp, cyc_isamp * 16380.0 / CPU_US, (long)sink);

	if (bt_gfsk_tx_init(&bench->b_tx, 40, 0.32f, 0.5f, +1) != 0) {
		P("bench: tx_init failed\n");
		return;
	}
	t0 = sdr_cycles64();
	for (int r = 0; r < reps; r++)
		bt_gfsk_tx_synth(&bench->b_tx, bench->b_bits, 68, (uint32_t)r * 1234567u, bench->b_words);
	dt = sdr_cycles64() - t0;
	double cyc_fastbit = (double)dt / ((double)reps * 68.0);
	P("bench: fast TX synth 40sps %7.1f cyc/bit (%.1f cyc/sample); 68b ID %.1f us, 126b NULL %.1f us, 366b max %.1f us\n",
	  cyc_fastbit, cyc_fastbit / 40.0, cyc_fastbit * 68.0 / CPU_US,
	  cyc_fastbit * 126.0 / CPU_US, cyc_fastbit * 366.0 / CPU_US);
	P("bench:   (first word 0x%05lx, last word 0x%05lx)\n",
	  (unsigned long)bench->b_words[0], (unsigned long)bench->b_words[68 * 40 - 1]);
}

/* Fill an RX bank with deterministic noise plus a GIAC ID packet at sample 1024. */
static void fill_bench_capture(uint32_t *w, size_t n)
{
	uint32_t st = 0x12345678u;
	for (size_t i = 0; i < n; i++) {
		st = st * 1664525u + 1013904223u;
		int ii = ((int)((st >> 16) & 0x3ff) - 512) / 4;
		st = st * 1664525u + 1013904223u;
		int qq = ((int)((st >> 16) & 0x3ff) - 512) / 4;
		w[i] = (((uint32_t)ii & 0x3ffu) << 10) | ((uint32_t)qq & 0x3ffu);
	}
	uint8_t id[68];
	bt_id_packet(BT_LAP_GIAC, id);
	bt_gfsk_modulate(id, 68, 16, 0.32f, 0.5f, 30000.0f, 0.2f, bench->b_i, bench->b_q);
	const size_t off = 1024;
	for (size_t k = 0; k < 68 * 16; k++) {
		int ii = bt_rx_word_i(w[off + k]) + (int)lrintf(150.0f * bench->b_i[k]);
		int qq = bt_rx_word_q(w[off + k]) + (int)lrintf(150.0f * bench->b_q[k]);
		if (ii > 511) ii = 511;
		if (ii < -512) ii = -512;
		if (qq > 511) qq = 511;
		if (qq < -512) qq = -512;
		w[off + k] = (((uint32_t)ii & 0x3ffu) << 10) | ((uint32_t)qq & 0x3ffu);
	}
}

static void cmd_rxbench(int reps)
{
	if (!esp_sdr_ready) {
		P("rxbench: radio not initialized (run mscan once or use rxbench after init)\n");
		return;
	}
	if (reps < 1) reps = 1;
	if (reps > 200) reps = 200;
	uint32_t *w = esp_sdr_rx_burst_words();
	fill_bench_capture(w, NCAP);
	volatile int32_t sink = 0;
	uint64_t t0, dt;
	int cands = 0;

	t0 = sdr_cycles64();
	for (int r = 0; r < reps; r++) {
		const size_t fl = bt_rx_dec_disc(w, NCAP, bench->g_f, &bench->g_blk);
		sink = (int32_t)fl;
	}
	dt = sdr_cycles64() - t0;
	double c = (double)dt / ((double)reps * (double)NCAP);
	P("rxbench: boxcar4+disc+blocks %5.2f cyc/input; %.1f us/bank\n", c, c * NCAP / CPU_US);

	t0 = sdr_cycles64();
	int32_t mean = 0;
	for (int r = 0; r < reps; r++)
		mean = bt_rx_active_mean(bench->g_f, 4094, &bench->g_blk, NULL, NULL);
	dt = sdr_cycles64() - t0;
	c = (double)dt / ((double)reps * (double)NCAP);
	P("rxbench: active mean          %5.2f cyc/input; %.1f us/bank (mean=%ld)\n",
	  c, c * NCAP / CPU_US, (long)mean);

	t0 = sdr_cycles64();
	for (int r = 0; r < reps; r++)
		bt_rx_slice(bench->g_f, 4094, mean, bench->g_bits);
	dt = sdr_cycles64() - t0;
	c = (double)dt / ((double)reps * (double)NCAP);
	P("rxbench: slice 4 phases       %5.2f cyc/input; %.1f us/bank\n", c, c * NCAP / CPU_US);

	t0 = sdr_cycles64();
	int err = 64, ph = -1, sym = -1;
	for (int r = 0; r < reps; r++)
		err = bt_rx_sync_find(bench->g_bits, 1023, BT_LAP_GIAC, &ph, &sym, &cands);
	dt = sdr_cycles64() - t0;
	c = (double)dt / ((double)reps * (double)NCAP);
	P("rxbench: sync find 4x64b      %5.2f cyc/input; %.1f us/bank (err=%d sym=%d ph=%d cands=%d)\n",
	  c, c * NCAP / CPU_US, err, sym, ph, cands);

	struct bt_rx_detect d;
	t0 = sdr_cycles64();
	for (int r = 0; r < reps; r++)
		bt_rx_detect(w, NCAP, BT_LAP_GIAC, &d);
	dt = sdr_cycles64() - t0;
	c = (double)dt / ((double)reps * (double)NCAP);
	P("rxbench: total bt_rx_detect   %5.2f cyc/input; %.1f us/bank (found=%d err=%d sym=%d cfo=%.0f)\n",
	  c, c * NCAP / CPU_US, d.found, d.errors, d.sym, d.cfo_hz);
	(void)sink;
}

static void cmd_rxfastbench(int reps)
{
	if (!esp_sdr_ready) {
		P("rxfastbench: radio not initialized (run mscan once)\n");
		return;
	}
	if (reps < 1) reps = 1;
	if (reps > 200) reps = 200;
	uint32_t *w = esp_sdr_rx_burst_words();
	fill_bench_capture(w, NCAP);
	volatile int32_t sink = 0;
	uint64_t t0, dt;
	int cands = 0, minerr = 64;

	t0 = sdr_cycles64();
	for (int r = 0; r < reps; r++) {
		int32_t fsum = 0;
		size_t fl = bt_rx_dec_disc_fast(w, NCAP, bench->g_f, &fsum);
		sink = (int32_t)fl + fsum;
	}
	dt = sdr_cycles64() - t0;
	double c = (double)dt / ((double)reps * (double)NCAP);
	P("rxfast: dec_disc            %5.2f cyc/input; %.1f us/bank\n", c, c * NCAP / CPU_US);

	int32_t fsum_p = 0;
	t0 = sdr_cycles64();
	for (int r = 0; r < reps; r++) {
		size_t fl = bt_rx_dec_disc_pie(w, NCAP, bench->g_f2, &fsum_p);
		sink = (int32_t)fl + fsum_p;
	}
	dt = sdr_cycles64() - t0;
	c = (double)dt / ((double)reps * (double)NCAP);
	int32_t fsum_s = 0;
	const size_t lens[] = { NCAP, 1003, 20, 17 };
	for (unsigned li = 0; li < sizeof(lens) / sizeof(lens[0]); li++) {
		const size_t nl = lens[li];
		fsum_s = 0;
		size_t fl_s = bt_rx_dec_disc_fast(w, nl, bench->g_f, &fsum_s);
		size_t fl_p = bt_rx_dec_disc_pie(w, nl, bench->g_f2, &fsum_p);
		int mism = 0;
		for (size_t k = 0; k < fl_s && k < fl_p; k++) if (bench->g_f[k] != bench->g_f2[k]) mism++;
		P("rxfast: pie vs scalar len=%u: fl=%u/%u sum=%ld/%ld mism=%d\n",
		  (unsigned)nl, (unsigned)fl_p, (unsigned)fl_s, (long)fsum_p, (long)fsum_s, mism);
	}
	P("rxfast: dec_disc_pie        %5.2f cyc/input; %.1f us/bank\n", c, c * NCAP / CPU_US);
	int32_t fsum = 0;
	bt_rx_dec_disc_fast(w, NCAP, bench->g_f, &fsum);
	int32_t mean = fsum / 4094;
	t0 = sdr_cycles64();
	for (int r = 0; r < reps; r++)
		bt_rx_slice_fast(bench->g_f, 4094, mean, bench->g_bits);
	dt = sdr_cycles64() - t0;
	c = (double)dt / ((double)reps * (double)NCAP);
	P("rxfast: slice_fast         %5.2f cyc/input; %.1f us/bank (mean=%ld)\n",
	  c, c * NCAP / CPU_US, (long)mean);
	{
		static uint64_t obits[BT_RX_PHASES][17];
		bt_rx_slice(bench->g_f, 4094, mean, obits);
		int sd = 0;
		const uint32_t *a = (const uint32_t *)bench->g_bits, *bb = (const uint32_t *)obits;
		for (int i = 0; i < 4 * 34; i++) if (a[i] != bb[i]) sd++;
		P("rxfast: slice fast vs old   word_diffs=%d\n", sd);
	}

	t0 = sdr_cycles64();
	int nh = 0;
	for (int r = 0; r < reps; r++) {
		struct bt_rx_hit hits[BT_RX_MAX_HITS];
		nh = bt_rx_sync_find_all_fast(bench->g_bits, 1023, BT_LAP_GIAC, BT_RX_SYNC_MAX_ERR,
					     hits, BT_RX_MAX_HITS, &cands, &minerr);
		sink += nh;
	}
	dt = sdr_cycles64() - t0;
	c = (double)dt / ((double)reps * (double)NCAP);
	P("rxfast: sync fast          %5.2f cyc/input; %.1f us/bank (nh=%d minerr=%d cands=%d)\n",
	  c, c * NCAP / CPU_US, nh, minerr, cands);

	struct bt_rx_detect d;
	t0 = sdr_cycles64();
	for (int r = 0; r < reps; r++)
		bt_rx_scan_fast(w, NCAP, BT_LAP_GIAC, &d);
	dt = sdr_cycles64() - t0;
	c = (double)dt / ((double)reps * (double)NCAP);
	P("rxfast: total scan_fast    %5.2f cyc/input; %.1f us/bank (found=%d err=%d sym=%d ph=%d cfo=%.0f ratio=%.2f nh=%d)\n",
	  c, c * NCAP / CPU_US, d.found, d.errors, d.sym, d.phase, d.cfo_hz,
	  d.nhits ? d.hits[0].amp_ratio : 0.0f, d.nhits);

	struct bt_rx_detect o;
	bt_rx_detect(w, NCAP, BT_LAP_GIAC, &o);
	P("rxfast: old detect         found=%d err=%d sym=%d ph=%d cfo=%.0f ratio=%.2f nh=%d\n",
	  o.found, o.errors, o.sym, o.phase, o.cfo_hz, o.nhits ? o.hits[0].amp_ratio : 0.0f, o.nhits);
}

static int g_gain = 10;

static int radio_init(uint32_t mhz)
{
	int rc = esp_sdr_init();
	if (rc == 0) rc = esp_sdr_rx_set_lpf(0);
	if (rc == 0) rc = esp_sdr_rx_set_gain(g_gain);
	if (rc == 0) rc = esp_sdr_set_freq(mhz);
	return rc;
}

static void cmd_inqch(void)
{
	P("inqch: GIAC inquiry channels (X=0..31, Y1=0, addr=GIAC/DCI):\n");
	for (int x = 0; x < 32; x++) {
		uint8_t ch = bt_hop_kernel(0x09E8B33u, (uint8_t)x, 0, 0, 0, 0, 0);
		P("%s%u%s", (x % 8 == 0 && x) ? "\n" : (x % 8 == 0 ? "" : " "), 2402u + ch,
		  (x % 8 == 7) ? "" : "");
	}
	P("\n");
}

static void cmd_gain(int idx)
{
	g_gain = idx;
	int rc = esp_sdr_ready ? esp_sdr_rx_set_gain(idx) : 0;
	P("gain %d -> %d\n", idx, rc);
}

static void cmd_mscan(double secs, uint32_t mhz, int verbose, int maxcaps)
{
	if (secs <= 0.0) secs = 1.0;
	if (secs > 120.0) secs = 120.0;
	if (mhz < BT_CHANNEL_MIN_MHZ || mhz > BT_CHANNEL_MAX_MHZ) mhz = 2402;
	int rc = radio_init(mhz);
	if (rc != 0) {
		P("mscan: radio init/freq failed rc=%d\n", rc);
		return;
	}
	const uint64_t start = sdr_cycles64();
	const uint64_t dur = (uint64_t)(secs * 240000000.0);
	int caps = 0, raw_hits = 0, valid_hits = 0, valid_caps = 0, errs = 0;
	int near_err = 0, cands_sum = 0;
	double rss_sum = 0.0, rail_sum = 0.0, rail_max = 0.0;
	int rail_big = 0;
	/* Per-capture ADC rail fraction histogram. */
	int rh[5] = { 0, 0, 0, 0, 0 };
	while ((sdr_cycles64() - start) < dur && (maxcaps <= 0 || caps < maxcaps)) {
		struct esp_sdr_rx_burst b;
		uint64_t t0 = 0;
		rc = esp_sdr_rx_capture_at(RATE, NCAP, &b, 0, 0, &t0);
		if (rc != 0) {
			errs++;
			continue;
		}
		struct bt_rx_detect d;
		bt_rx_detect(b.words, b.count, BT_LAP_GIAC, &d);
		caps++;
		rss_sum += d.rss;
		rail_sum += d.rail_frac;
		if (d.rail_frac > rail_max) rail_max = d.rail_frac;
		if (d.rail_frac > 0.001f) rail_big++;
		if (d.rail_frac == 0.0f) rh[0]++;
		else if (d.rail_frac <= 1e-4f) rh[1]++;
		else if (d.rail_frac <= 1e-3f) rh[2]++;
		else if (d.rail_frac <= 1e-2f) rh[3]++;
		else rh[4]++;
		cands_sum += d.candidates;
		if (d.min_errors <= BT_RX_SYNC_MAX_ERR) near_err++;
		if (verbose)
			P("cap=%d t0=%llu rss=%.1f rail=%.5f nh=%d minerr=%d cands=%d act=%d\n",
			  caps, (unsigned long long)t0, d.rss, d.rail_frac, d.nhits,
			  d.min_errors, d.candidates, d.active_blocks);
		int cap_valid = 0;
		for (int i = 0; i < d.nhits; i++) {
			const struct bt_rx_hit *h = &d.hits[i];
			const bool valid = h->errors <= BT_RX_SYNC_MAX_ERR &&
				fabsf(h->cfo_hz) <= 150000.0f && h->amp_ratio >= 3.0f;
			raw_hits++;
			if (valid) {
				valid_hits++;
				cap_valid = 1;
			}
			/* Capture t0 is the 240 MHz cycle counter at trigger; sample time adds sample/16 us. */
			P("hit cap=%d t0=%llu at=%.2f i=%d off=%d sym=%d err=%d ph=%d cfo=%.0f ratio=%.2f amp=%.0f noise=%.0f rail=%.5f valid=%d\n",
			  caps, (unsigned long long)t0,
			  (double)t0 / 240.0 + (double)h->sample / 16.0, i, h->sample, h->sym, h->errors,
			  h->phase, h->cfo_hz, h->amp_ratio, h->local_amp, h->noise_amp,
			  d.rail_frac, (int)valid);
		}
		valid_caps += cap_valid;
	}
	const double elapsed = (double)(sdr_cycles64() - start) / 240000000.0;
	P("mscan: %d captures, %d raw hits, %d valid hits in %d captures, %d capture errors, %.2f s (limit %.1f s, maxcaps %d), ch %lu MHz\n",
	  caps, raw_hits, valid_hits, valid_caps, errs, elapsed, secs, maxcaps, (unsigned long)mhz);
	P("mscan: avg rss %.1f, avg rail %.6f, max rail %.5f, caps rail>0.1%% %d; caps minerr<=%d %d; avg cands %.1f\n",
	  caps ? rss_sum / caps : 0.0, caps ? rail_sum / caps : 0.0, rail_max,
	  rail_big, BT_RX_SYNC_MAX_ERR, near_err, caps ? (double)cands_sum / caps : 0.0);
	P("mscan: rail per-capture hist: 0=%d, <=1e-4=%d, <=1e-3=%d, <=1e-2=%d, >1e-2=%d (gain %d)\n",
	  rh[0], rh[1], rh[2], rh[3], rh[4], g_gain);
}


static int ensure_radio_tx(void)
{
	if (!esp_sdr_ready) {
		int rc = radio_init(2402);
		if (rc != 0) return rc;
	}
	return bt_tx_init();
}

static void cmd_txpower(int step)
{
	int rc = bt_tx_set_power(step);
	P("txpower: step=%d rc=%d (max %d)\n", bt_tx_get_power(), rc, BT_TX_MAX_POWER_STEP);
}

static void cmd_txsign(int sign)
{
	int rc = bt_tx_set_sign(sign);
	P("txsign: sign=%d rc=%d\n", bt_tx_get_sign(), rc);
}

static void cmd_fastlock(int on, int settle_us, uint32_t mhz)
{
	if (!on) {
		esp_sdr_fastlock_reset();
		P("fastlock: off\n");
		return;
	}
	if (!esp_sdr_ready) {
		int rc = radio_init(2402);
		if (rc != 0) {
			P("fastlock: radio init failed rc=%d\n", rc);
			return;
		}
	}
	if (settle_us < 0) settle_us = 0;
	if (settle_us > 3000) settle_us = 3000;
	esp_sdr_fastlock_reset();
	esp_sdr_fastlock_enable(1);
	esp_sdr_fastlock_set_settle((uint32_t)settle_us);
	int rc = 0;
	if (mhz && mhz >= BT_CHANNEL_MIN_MHZ && mhz <= BT_CHANNEL_MAX_MHZ)
		rc = esp_sdr_set_freq(mhz);
	P("fastlock: on settle=%lu us, learned mhz=%lu rc=%d\n",
	  (unsigned long)esp_sdr_retune_settle_us(), (unsigned long)esp_sdr_get_freq(), rc);
}

/* M2 turnaround measurement: RX bank capture -> staged ID TX -> RX capture again. */
static void cmd_turnbench(int reps, uint32_t mhz)
{
	if (reps < 1) reps = 1;
	if (reps > 100) reps = 100;
	if (mhz < BT_CHANNEL_MIN_MHZ || mhz > BT_CHANNEL_MAX_MHZ) mhz = 2402;
	if (ensure_radio_tx() != 0 || !esp_sdr_ready) {
		P("turnbench: radio/tx init failed\n");
		return;
	}
	int rc = esp_sdr_set_freq(mhz);
	if (rc != 0) {
		P("turnbench: set_freq %lu failed rc=%d\n", (unsigned long)mhz, rc);
		return;
	}
	uint8_t id[68];
	bt_id_packet(BT_LAP_GIAC, id);
	double s_rx_to_tx = 0, s_stage = 0, s_begin = 0, s_tx2rx = 0, s_end2rx = 0;
	double min_rx_to_tx = 1e9, max_rx_to_tx = 0, min_tx2rx = 1e9, max_tx2rx = 0;
	double sum_session = 0, min_session = 1e9, max_session = 0;
	int ok = 0, ferr = 0;
	P("turnbench: %d reps, ch %lu MHz, tx power step %d, sign %d, fastlock %d (settle %lu us), gain %d\n",
	  reps, (unsigned long)mhz, bt_tx_get_power(), bt_tx_get_sign(), esp_sdr_fastlock_is_on(),
	  (unsigned long)esp_sdr_retune_settle_us(), g_gain);
	for (int i = 0; i < reps; i++) {
		struct esp_sdr_rx_burst b;
		uint64_t rx_t0 = 0;
		uint64_t rx_start = sdr_cycles64();
		int rc_rx = esp_sdr_rx_capture_at(RATE, NCAP, &b, 0, 0, &rx_t0);
		uint64_t rx_ret = sdr_cycles64();
		if (rc_rx != 0) { P("turnbench: rx capture failed rc=%d\n", rc_rx); continue; }
		const uint64_t rx_end_nom = rx_t0 + (uint64_t)NCAP * (240ULL / 16ULL);
		struct bt_tx_report tr;
		memset(&tr, 0, sizeof(tr));
		/* Pre-render into the DAC banks before the TX session opens (CPU owns the banks). */
		int rc_s = bt_tx_stage(id, 68, mhz, &tr);
		if (rc_s != 0) {
			P("turnbench: stage refused/failed rc=%d (need valid mhz, fast-lock on, settle <= %u us)\n",
			  rc_s, BT_TX_MAX_SETTLE_US);
			ferr++;
			continue;
		}
		int rc_f = bt_tx_send(0, mhz, &tr);
		if (rc_f != 0) ferr++;
		struct esp_sdr_rx_burst b2;
		uint64_t rx2_t0 = 0;
		int rc_rx2 = esp_sdr_rx_capture_at(RATE, NCAP, &b2, 0, 0, &rx2_t0);
		uint64_t rx2_ret = sdr_cycles64();
		if (rc_rx2 != 0) { P("turnbench: rx2 capture failed rc=%d\n", rc_rx2); continue; }
		const int64_t tgt = (int64_t)tr.target_cycle;
		double rx_span = (double)(rx_ret - rx_start) / 240.0;
		double stage_us = (double)(tr.t_stage_done - tr.t_stage_start) / 240.0;
		double begin_us = (double)(tr.t_begin_done - tr.t_begin_start) / 240.0;
		double session_us = (double)tr.session_us;
		double air_us = (double)tr.air_cycles / 240.0;
		double rx_to_tx = ((double)(tgt - (int64_t)rx_end_nom)) / 240.0;
		double fire_rel = ((double)((int64_t)tr.t_fire_return - tgt)) / 240.0;
		double off_rel = ((double)((int64_t)tr.t_front_off - tgt)) / 240.0;
		double end_rel = ((double)((int64_t)tr.t_end_done - tgt)) / 240.0;
		double tx2rx = ((double)((int64_t)rx2_t0 - (tgt + tr.air_cycles))) / 240.0;
		double end2rx = ((double)((int64_t)rx2_t0 - (int64_t)tr.t_end_done)) / 240.0;
		double rx2_cap = (double)(rx2_ret - rx2_t0) / 240.0;
		P("turn %2d: rxcap=%.1f stage=%.1f begin=%.1f air=%.1f session=%.1f | rx_end->tx=%.1f fire_ret@+%.1f tx_off@+%.1f end@+%.1f rx2@+%.1f | tx_end->rx=%.1f end->rx=%.1f rx2cap=%.1f rc=%d/%d/%d/%d wd=%d\n",
		  i + 1, rx_span, stage_us, begin_us, air_us, session_us, rx_to_tx,
		  fire_rel, off_rel, end_rel, (double)((int64_t)rx2_t0 - tgt) / 240.0,
		  tx2rx, end2rx, rx2_cap, tr.rc_stage, tr.rc_begin, tr.rc_fire, tr.rc_end,
		  (int)tr.watchdog_fired);
		s_rx_to_tx += rx_to_tx; s_begin += begin_us; s_stage += stage_us;
		s_tx2rx += tx2rx; s_end2rx += end2rx; sum_session += session_us;
		if (rx_to_tx < min_rx_to_tx) min_rx_to_tx = rx_to_tx;
		if (rx_to_tx > max_rx_to_tx) max_rx_to_tx = rx_to_tx;
		if (tx2rx < min_tx2rx) min_tx2rx = tx2rx;
		if (tx2rx > max_tx2rx) max_tx2rx = tx2rx;
		if (session_us < min_session) min_session = session_us;
		if (session_us > max_session) max_session = session_us;
		ok++;
	}
	if (ok) {
		P("turnbench: n=%d failures=%d | rx_end->tx avg %.1f [%.1f..%.1f] us; stage avg %.1f, begin avg %.1f; session (front on->off) avg %.1f [%.1f..%.1f] us (limit %u); tx_end->rx avg %.1f [%.1f..%.1f] us; end->rx avg %.1f us\n",
		  ok, ferr, s_rx_to_tx / ok, min_rx_to_tx, max_rx_to_tx, s_stage / ok, s_begin / ok,
		  sum_session / ok, min_session, max_session, BT_TX_MAX_DURATION_US,
		  s_tx2rx / ok, min_tx2rx, max_tx2rx, s_end2rx / ok);
	}
	(void)rc;
}

/* M2 test-only inquiry master: send GIAC ID on scan channel c, switch to response channel
 * (same X, Y1=1) and listen for the AX200 FHS reply (expected 625 us after ID start). */
static void cmd_fhsprobe(double secs, int settle_us, int power_step, int verbose)
{
	if (secs <= 0.0) secs = 5.0;
	if (secs > 120.0) secs = 120.0;
	if (!esp_sdr_ready) {
		int rc = radio_init(2402);
		if (rc != 0) { P("fhsprobe: radio init failed rc=%d\n", rc); return; }
	}
	if (bt_tx_init() != 0) { P("fhsprobe: bt_tx_init failed\n"); return; }
	if (power_step >= 0) {
		if (bt_tx_set_power(power_step) != 0) {
			P("fhsprobe: bad power step %d (0..%d)\n", power_step, BT_TX_MAX_POWER_STEP);
			return;
		}
	}
	if (settle_us < 0) settle_us = 0;
	if (settle_us > 3000) settle_us = 3000;
	/* Fast-lock profiles for all 64 inquiry scan/response channels. */
	esp_sdr_fastlock_reset();
	esp_sdr_fastlock_enable(1);
	esp_sdr_fastlock_set_settle((uint32_t)settle_us);
	const uint32_t addr = ((uint32_t)BT_DCI << 24) | BT_LAP_GIAC;
	uint16_t scan_mhz[32], resp_mhz[32];
	bool seen[79] = { false };
	int nlearn = 0, learn_err = 0;
	uint64_t t_learn0 = sdr_cycles64();
	for (int x = 0; x < 32; x++) {
		scan_mhz[x] = (uint16_t)(2402U + bt_hop_kernel(addr, (uint8_t)x, 0, 0, 0, 0, 0));
		resp_mhz[x] = (uint16_t)(2402U + bt_hop_kernel(addr, (uint8_t)x, 1, 0, 0, 0, 0));
		uint16_t chs[2] = { scan_mhz[x], resp_mhz[x] };
		for (int k = 0; k < 2; k++) {
			unsigned idx = chs[k] - 2402U;
			if (idx < 79 && !seen[idx]) {
				seen[idx] = true;
				int rc = esp_sdr_set_freq(chs[k]);
				if (rc != 0) learn_err++;
				nlearn++;
			}
		}
	}
	uint64_t t_learn1 = sdr_cycles64();
	P("fhsprobe: %d channels learned in %.1f ms (%d err), settle %d us, power step %d, sign %d, gain %d, limit %.1f s\n",
	  nlearn, (double)(t_learn1 - t_learn0) / 240000.0, learn_err, settle_us,
	  bt_tx_get_power(), bt_tx_get_sign(), g_gain, secs);
	uint8_t id[68];
	bt_id_packet(BT_LAP_GIAC, id);
	/* Check the TX wrapper's preconditions through the wrapper itself before sweeping. */
	struct bt_tx_report tr0;
	memset(&tr0, 0, sizeof(tr0));
	int rc_probe = bt_tx_stage(id, 68, scan_mhz[0], &tr0);
	if (rc_probe != 0) {
		P("fhsprobe: bt_tx_stage refused rc=%d (fast-lock must be on, settle <= %u us)\n",
		  rc_probe, BT_TX_MAX_SETTLE_US);
		return;
	}
	const uint64_t start = sdr_cycles64();
	const uint64_t dur = (uint64_t)(secs * 240000000.0);
	int sweep = 0, trials = 0, rxerr = 0, txerr = 0;
	int found = 0;
	while (!found && (sdr_cycles64() - start) < dur) {
		double min_end = 1e9, max_end = 0, min_rx = 1e9, max_rx = 0, min_fire = 1e9, max_fire = 0;
		double min_off = 1e9, max_off = 0, min_sess = 1e9, max_sess = 0;
		int sweeps_hits = 0, best_err = 64;
		for (int x = 0; x < 32 && !found; x++) {
			if ((sdr_cycles64() - start) >= dur) break;
			uint32_t tx_mhz = scan_mhz[x], rx_mhz = resp_mhz[x];
			struct bt_tx_report tr;
			memset(&tr, 0, sizeof(tr));
			int rc_s = bt_tx_stage(id, 68, tx_mhz, &tr);
			int rc_f = rc_s == 0 ? bt_tx_send(0, rx_mhz, &tr) : rc_s;
			if (rc_f != 0) {
				txerr++;
				if (txerr <= 3)
					P("fhsprobe: tx error x=%d tx=%lu rx=%lu rc=%d/%d/%d/%d session=%.1f us wd=%d\n",
					  x, (unsigned long)tx_mhz, (unsigned long)rx_mhz, rc_s, tr.rc_begin,
					  tr.rc_fire, tr.rc_end, (double)tr.session_us, (int)tr.watchdog_fired);
				continue;
			}
			struct esp_sdr_rx_burst b;
			uint64_t rx_t0 = 0;
			int rc_rx = esp_sdr_rx_capture_at(RATE, NCAP, &b, 0, 0, &rx_t0);
			if (rc_rx != 0) { rxerr++; continue; }
			trials++;
			const int64_t tgt = (int64_t)tr.target_cycle;
			double fire_rel = ((double)((int64_t)tr.t_fire_return - tgt)) / 240.0;
			double off_rel = ((double)((int64_t)tr.t_front_off - tgt)) / 240.0;
			double end_rel = ((double)((int64_t)tr.t_end_done - tgt)) / 240.0;
			double rx_rel = ((double)((int64_t)rx_t0 - tgt)) / 240.0;
			double sess_us = (double)tr.session_us;
			if (fire_rel < min_fire) min_fire = fire_rel;
			if (fire_rel > max_fire) max_fire = fire_rel;
			if (off_rel < min_off) min_off = off_rel;
			if (off_rel > max_off) max_off = off_rel;
			if (end_rel < min_end) min_end = end_rel;
			if (end_rel > max_end) max_end = end_rel;
			if (rx_rel < min_rx) min_rx = rx_rel;
			if (rx_rel > max_rx) max_rx = rx_rel;
			if (sess_us < min_sess) min_sess = sess_us;
			if (sess_us > max_sess) max_sess = sess_us;
			struct bt_rx_detect d;
			bt_rx_detect(b.words, b.count, BT_LAP_GIAC, &d);
			if (d.min_errors < best_err) best_err = d.min_errors;
			for (int h = 0; h < d.nhits; h++) {
				const struct bt_rx_hit *hh = &d.hits[h];
				sweeps_hits++;
				/* FHS access code is 4 preamble + 64 sync (+4 trailer); hit.sample points at sync start. */
				double pkt_start_rel = rx_rel + ((double)hh->sample - 64.0) / 16.0;
				bool plausible = hh->errors <= BT_RX_SYNC_MAX_ERR &&
					fabsf(hh->cfo_hz) <= 150000.0f && hh->local_amp >= 300.0f;
				/* Decode the FHS payload to identify the responding device (BD_ADDR). */
				bool fhs_ok = false;
				struct bt_fhs fhs;
				uint8_t fhs_uap = 0, fhs_clk6 = 0;
				if (plausible) {
					static uint64_t pbits[BT_RX_PHASES][17];
					memset(&fhs, 0, sizeof(fhs));
					const size_t nsym = bt_rx_slice_capture(b.words, b.count, pbits);
					const int ph = hh->phase / 4;
					const int base_i = hh->sym + 68; /* after 4 preamble + 64 sync + 4 trailer */
					if (nsym > 0 && base_i >= 0 && (size_t)(base_i + 294) <= nsym) {
						uint8_t after[294];
						for (int k = 0; k < 294; k++) {
							const int idx = base_i + k;
							after[k] = (uint8_t)((pbits[ph][idx >> 6] >> (idx & 63)) & 1);
						}
						struct bt_header fh;
						fhs_ok = bt_decode_fhs(after, 294, &fh, &fhs, &fhs_uap, &fhs_clk6);
					}
				}
				if (verbose || plausible) {
					P("fhs hit: x=%d tx=%lu rx=%lu err=%d cfo=%.0f amp=%.0f noise=%.0f ratio=%.2f | stages: fire@+%.1f us tx_off@+%.1f us end@+%.1f us rx_cap@+%.1f us | session=%.1f us | fhs_start=ID+%.1f us (expect +625) plausible=%d\n",
					  x, (unsigned long)tx_mhz, (unsigned long)rx_mhz, hh->errors, hh->cfo_hz,
					  hh->local_amp, hh->noise_amp, hh->amp_ratio, fire_rel, off_rel, end_rel, rx_rel,
					  sess_us, pkt_start_rel, (int)plausible);
					if (plausible) {
						if (fhs_ok)
							P("fhs decode: ok BD_ADDR %02X:%02X:%02X:%02X:%02X:%02X class=0x%06lX clk27_2=0x%07lX lt_addr=%u eir=%u sr=%u uap=0x%02X clk6=0x%02X\n",
							  (unsigned)(fhs.nap >> 8), (unsigned)(fhs.nap & 0xff), (unsigned)fhs.uap,
							  (unsigned)((fhs.lap >> 16) & 0xff), (unsigned)((fhs.lap >> 8) & 0xff),
							  (unsigned)(fhs.lap & 0xff),
							  (unsigned long)fhs.class_of_device, (unsigned long)fhs.clk27_2,
							  (unsigned)fhs.lt_addr, (unsigned)fhs.eir, (unsigned)fhs.sr,
							  (unsigned)fhs_uap, (unsigned)fhs_clk6);
						else
							P("fhs decode: FAILED (header/FEC/CRC/parity)\n");
					}
				}
				if (plausible && !found) {
					found = 1;
					P("fhsprobe: FOUND FHS reply on x=%d tx=%lu rx=%lu after %.2f s, %d sweeps, %d trials\n",
					  x, (unsigned long)tx_mhz, (unsigned long)rx_mhz,
					  (double)(sdr_cycles64() - start) / 240000000.0, sweep + 1, trials);
				}
			}
		}
		sweep++;
		P("fhsprobe sweep %d: trials=%d hits=%d best_err=%d | fire@+[%.1f..%.1f] tx_off@+[%.1f..%.1f] end@+[%.1f..%.1f] rx_cap@+[%.1f..%.1f] us (want rx_cap<550, fhs +625) | session=[%.1f..%.1f] us | txerr=%d rxerr=%d elapsed=%.2f s\n",
		  sweep, trials, sweeps_hits, best_err, min_fire, max_fire, min_off, max_off, min_end, max_end,
		  min_rx, max_rx, min_sess, max_sess, txerr, rxerr,
		  (double)(sdr_cycles64() - start) / 240000000.0);
	}
	if (!found)
		P("fhsprobe: no FHS reply in %.2f s (%d sweeps, %d trials, txerr=%d rxerr=%d)\n",
		  (double)(sdr_cycles64() - start) / 240000000.0, sweep, trials, txerr, rxerr);
}

static void cmd_txid(uint32_t mhz, int delay_us)
{
	if (ensure_radio_tx() != 0) { P("txid: init failed\n"); return; }
	if (delay_us < 20) delay_us = 20;
	if (delay_us > 2000) delay_us = 2000;
	uint8_t id[68];
	bt_id_packet(BT_LAP_GIAC, id);
	struct bt_tx_report tr;
	memset(&tr, 0, sizeof(tr));
	int rc_s = bt_tx_stage(id, 68, mhz, &tr);
	if (rc_s != 0) {
		P("txid: refused mhz=%lu rc=%d (allowed %u..%u, fast-lock on with settle <= %u us)\n",
		  (unsigned long)mhz, rc_s, BT_CHANNEL_MIN_MHZ, BT_CHANNEL_MAX_MHZ, BT_TX_MAX_SETTLE_US);
		return;
	}
	uint64_t target64 = sdr_cycles64() + (uint64_t)delay_us * 240ULL;
	int rc_f = bt_tx_send((uint32_t)target64, mhz, &tr);
	P("txid: mhz=%lu step=%d sign=%d rc=%d/%d/%d/%d | stage=%.1f begin=%.1f air=%.1f session=%.1f us (limit %u) wd=%d | delay=%.1f fire_ret@+%.1f tx_off@+%.1f end@+%.1f us\n",
	  (unsigned long)mhz, tr.power_step, bt_tx_get_sign(), rc_s, tr.rc_begin, rc_f, tr.rc_end,
	  (double)(tr.t_stage_done - tr.t_stage_start) / 240.0,
	  (double)(tr.t_begin_done - tr.t_begin_start) / 240.0,
	  (double)tr.air_cycles / 240.0, (double)tr.session_us, BT_TX_MAX_DURATION_US,
	  (int)tr.watchdog_fired,
	  (double)((int64_t)target64 - (int64_t)tr.t_stage_done) / 240.0,
	  (double)((int64_t)tr.t_fire_return - (int64_t)tr.target_cycle) / 240.0,
	  (double)((int64_t)tr.t_front_off - (int64_t)tr.target_cycle) / 240.0,
	  (double)((int64_t)tr.t_end_done - (int64_t)tr.target_cycle) / 240.0);
}

/* Timed BR packets: compare IQ half a symbol apart. Use the balanced
 * access code to estimate the local frequency offset. */
static inline __attribute__((always_inline)) int timed_cross(const uint32_t *p)
{
	int i0 = bt_rx_word_i(p[0]) + bt_rx_word_i(p[1]);
	int q0 = bt_rx_word_q(p[0]) + bt_rx_word_q(p[1]);
	int i1 = bt_rx_word_i(p[8]) + bt_rx_word_i(p[9]);
	int q1 = bt_rx_word_q(p[8]) + bt_rx_word_q(p[9]);
	return i0*q1 - q0*i1;
}

extern void bt_timed_slice(const uint32_t *p, uint8_t *dst, int n, int mean);
static bool timed_bits(const uint32_t *p, const uint8_t *id, uint8_t *dst, int n)
{
	int sum = 0, corr = 0;
	for (int k = 4; k < 68; k++) {
		int v = timed_cross(p + 16*k);
		sum += v;
		corr += id[k] ? v : -v;
	}
	if (corr < 10000) return false;
	int mean = sum / 64;
	bt_timed_slice(p + 16*72, dst, n, mean);
	return true;
}

/* Single-slot BR link. Render the reply before listening, then gate it
 * on a valid header and (for data) verified CRC. */
static size_t lmp_answer(const uint8_t *p, size_t n, uint8_t *out)
{
	static const char name[] = "S3-SPP";
	if (!n) return 0;
	uint8_t op = p[0] >> 1, tid = p[0] & 1;
	memset(out, 0, 17);
	out[0] = p[0] + 2;
	switch (op) {
	case 1:
		if (n < 2 || p[1] >= sizeof(name)) return 0;
		out[1] = p[1];
		out[2] = sizeof(name)-1;
		memcpy(out+3, name+p[1], sizeof(name)-1-p[1]);
		return 17;
	case 5: return 3;
	case 37: out[1] = 3; out[2] = 0xff; out[3] = 0xff; return 6;
	case 39: out[2] = 4; return 9; /* channel quality driven data rate */
	case 35: case 36: return 0;
	case 51: case 46:
		out[0] = 6 | tid; out[1] = op; return 2;
	case 49: out[0] = 99; return 1;
	case 3: case 4: case 7: case 45: case 52: case 55: return 0;
	default: out[0] = 8 | tid; out[1] = op; out[2] = 0x1a; return 3;
	}
}

static void link_run(const struct bt_fhs *fhs, uint32_t first, uint64_t epoch, uint32_t *tail)
{
	uint32_t central = ((fhs->uap & 15u) << 24) | fhs->lap;
	uint8_t cac[68], bits[400], after[294], data[27], reply[17] = {0};
	bt_id_packet(fhs->lap, cac);
	static struct bt_host host;
	memset(&host, 0, sizeof(host));
	bool sent = false;
	int last_seq = -1, seq = 1;
	uint64_t last = 0;
	int best_lead = -999, measured = 0, room = 0;
	unsigned received = 0, sent_count = 0, late = 0, bad = 0;
	uint8_t trace[32] = {0};
	unsigned nt = 0;
	unsigned types[16] = {0}, nak=0, nulls=0, lost=0, mism=0;
	for (uint64_t k = 0; k - last < 1200; k++) {
		uint32_t c = (first + k*4) & 0xfffffff;
		uint64_t at = epoch + (uint64_t)k * 300000;
		if (sdr_cycles64() + 12*240 > at) { sent = false; continue; }
		uint32_t rx = 2402 + bt_hop_connection(central, c);
		uint32_t tx = 2402 + bt_hop_connection(central, c+2);
		if (esp_sdr_get_freq() != rx && esp_sdr_set_freq(rx)) break;
		/* Predict the ACK so consecutive slots can carry distinct frames.
		 * Send only when the received header confirms that prediction. */
		unsigned advance = sent ? 1 : 0;
		struct bt_acl *pkt = &host.queue[(host.head + advance) % BT_HOST_QUEUE];
		size_t pending = host.count > advance ? pkt->len : 0;
		/* Leave space for a complete incoming SDU before stopping
		 * the Central. Always let the reverse queue drain. */
		bool blocked = host.count > BT_HOST_QUEUE - 8;
		struct bt_header resp = { .lt_addr = fhs->lt_addr, .flow = host.count < BT_HOST_QUEUE - 26,
			.type = !pending ? BT_TYPE_NULL : pkt->llid == 3 ? BT_TYPE_DM1 : BT_TYPE_DH1,
			.seqn = seq ^ advance, .arqn = !blocked };
		uint64_t before = sdr_cycles64();
		size_t len = bt_encode_packet(fhs->lap, fhs->uap, ((c+2)>>1)&63,
					     &resp, NULL, pkt->llid, pkt->data, pending, bits);
		struct bt_tx_report tr = {0};
		if (bt_tx_stage(bits, len, tx, &tr)) break;
		if (pending == BT_HOST_MTU && (!measured || sent)) {
			measured = (int)(sdr_cycles64()-before)/240;
			room = (int32_t)(at-before)/240;
		}
		struct esp_sdr_rx_burst b;
		uint64_t t0;
		if (sdr_cycles64() > at - 8*240) { sent = false; late++; continue; }
		if (k - last > 10) {
			/* Reacquire timing after an idle period. The remote clock can
			 * drift several symbols while the Central is not polling. */
			if (esp_sdr_rx_capture_dac1_at(RATE, 2688, &b, at - 48*240, 1500, &t0)) break;
			struct bt_rx_detect d;
			bt_rx_scan_fast(b.words, b.count, fhs->lap, &d);
			if (d.found && d.errors <= 5 && d.sample >= 64) {
				epoch = t0 + (d.sample - 64)*15 - (uint64_t)k*300000;
				last = k;
			}
			continue;
		}
		if (esp_sdr_rx_capture_dac1_at(RATE, 6016, &b, at - 8*240, 1500, &t0)) break;
		/* Track the slot edge with early/on-time/late access code correlations. */
		int best = 10000, shift = 0, mean = 0;
		const uint32_t *p = b.words + 8*16 - 4;
		for (int off = -4; off <= 4; off += 4) {
			int corr = 0, sum = 0;
			for (int j = 4; j < 68; j += 2) {
				int v = timed_cross(p + off + 16*j);
				corr += cac[j] ? v : -v;
				sum += v;
			}
			if (corr > best) { best = corr; shift = off; mean = sum/32; }
		}
		if (best == 10000) { lost++; continue; }
		bt_timed_slice(p + shift + 16*72, after, 294, mean);
		struct bt_header h;
		bool ok;
		bt_decode_header(after, (c >> 1) & 63, fhs->uap, &h, &ok, NULL);
		if (!ok || h.lt_addr != fhs->lt_addr) continue;
		epoch += shift * 15;
		at += shift * 15;
		last = k;
		received++;
		types[h.type]++;
		if (sent && !h.arqn) { sent = false; nak++; }
		if (sent && h.arqn) {
			sent = false;
			bt_host_ack(&host);
			seq ^= 1;
		}
		uint8_t llid = 0;
		size_t size = 0;
		if (h.type != BT_TYPE_POLL && h.type != BT_TYPE_NULL) {
			if (!bt_decode_acl(after, 294, &h, fhs->uap, (c>>1)&63, &llid, data, &size, NULL)) {
				if (nt < sizeof(trace)) trace[nt++] = 0xf0 | h.type;
				bad++; continue;
			}
		}
		if (nt+1 < sizeof(trace)) {
			trace[nt++] = llid == 3 && size ? data[0] : 0x80 | h.type;
			trace[nt++] = (h.seqn<<7) | (h.arqn<<6) | (sent<<5) | pending;
		}
		bool fresh = size && last_seq != h.seqn;
		if (fresh && !blocked) {
			last_seq = h.seqn;
			if (llid == 3) {
				size_t n = lmp_answer(data, size, reply);
				if (n) bt_host_queue(&host, 3, reply, n);
				if ((data[0] >> 1) == 49) {
					const uint8_t pref[] = { (36 << 1) | 1, 3 }; /* DH1 */
					bt_host_queue(&host, 3, pref, sizeof(pref));
				}
			} else bt_host_receive(&host, llid, data, size);
		}
		pending = host.count ? host.queue[host.head].len : 0;
		if (h.type == BT_TYPE_NULL && !pending) continue;
		if (resp.type != BT_TYPE_NULL && (!pending || resp.seqn != seq)) { mism++; continue; }
		memset(tail, 0, ESP_SDR_SAMPLES_MIN*sizeof(*tail));
		uint64_t target = at + 625*240;
		int lead = (int32_t)(target - sdr_cycles64())/240;
		if (pending && lead > best_lead) best_lead = lead;
		if (lead < 96) { late++; continue; }
		int rc = bt_tx_send((uint32_t)target, 2402+bt_hop_connection(central,c+4), &tr);
		if (rc) { if (tr.watchdog_fired || tr.session_over_limit) break; late++; continue; }
		sent_count++;
		sent = resp.type != BT_TYPE_NULL;
		if (!sent) nulls++;
		if (llid == 3 && size && (data[0]>>1) == 7) break;
	}
	P("DM1=%u DH1=%u POLL=%u NULL=%u nak=%u nulls=%u lost=%u mism=%u\n",
	  types[3],types[4],types[1],types[0],nak,nulls,lost,mism);
	P("render=%d room=%d ", measured, room);
	P("link rx=%u tx=%u late=%u bad=%u lead=%d trace", received, sent_count, late, bad, best_lead);
	for (unsigned j=0; j<nt; j++) P(" %02x", trace[j]);
	P("\n");
}

static void page_probe(uint32_t addr, uint8_t uap, uint32_t clk, uint64_t target, const uint8_t *id,
		       uint32_t *tail)
{
	struct esp_sdr_rx_burst b;
	uint64_t t0;
	struct bt_tx_report tr = {0};
	uint32_t tx = 2402 + bt_hop_page_response(addr, clk, 2, 1);
	if (bt_tx_stage(id, 68, tx, &tr)) return;
	int rc = esp_sdr_rx_capture_dac1_at(RATE, 6016, &b, target + 618 * 240, 650, &t0);
	if (rc || t0 > target + 619 * 240) return;
	uint8_t after[294];
	struct bt_fhs fhs;
	uint8_t seed = 32 | (((clk >> 12) + 1) & 31);
	if (!timed_bits(b.words + 7*16 - 4, id, after, 294)) return;
	if (!bt_decode_page_fhs(after, 294, seed, uap, &fhs)) return;
	memset(tail, 0, ESP_SDR_SAMPLES_MIN * sizeof(*tail));
	uint32_t central = ((fhs.uap & 15u) << 24) | fhs.lap;
	uint32_t first = ((fhs.clk27_2 + 1) << 2) & 0xfffffff;
	uint32_t rx = 2402 + bt_hop_connection(central, first);
	uint64_t ack = target + 1250 * 240;
	int lead = (int32_t)(ack - sdr_cycles64()) / 240;
	rc = lead > 100 ? bt_tx_send((uint32_t)ack, rx, &tr) : -1;
	if (!rc) link_run(&fhs, first, ack + 625*240, tail);
}

/* Capture into DAC bank 1 so the staged waveform in bank 0 survives. */
enum scan_mode { INQUIRY_ONLY, PAGE_ONLY, BOTH };

static void cmd_scan(int seconds, enum scan_mode mode)
{
	enum { SAMPLES = 3072 };
	uint8_t mac[6], bits[366];
	if (seconds < 1 || seconds > 120 || esp_read_mac(mac, ESP_MAC_BT) != ESP_OK ||
	    (!esp_sdr_ready && radio_init(2402)) || bt_tx_init()) {
		P("discover: invalid duration (1..120) or init failure\n");
		return;
	}
	struct bt_fhs fhs = {
		.nap = (mac[0] << 8) | mac[1], .uap = mac[2],
		.lap = (mac[3] << 16) | (mac[4] << 8) | mac[5],
		.sr = 1, .class_of_device = 0x1f00,
	};
	const struct bt_header hdr = { .type = BT_TYPE_FHS, .flow = 1 };
	esp_sdr_fastlock_enable(1);
	esp_sdr_fastlock_set_settle(mode == INQUIRY_ONLY ? 50 : 18);
	size_t cap;
	uint32_t *tail = esp_sdr_tx_loop_buf(1, &cap);
	if (!tail || cap < 6016) { P("discover: bank layout unsupported\n"); return; }
	P("discover %02X:%02X:%02X:%02X:%02X:%02X power=%d\n",
	  mac[0], mac[1], mac[2], mac[3], mac[4], mac[5], bt_tx_get_power());
	uint32_t addr = ((fhs.uap & 15u) << 24) | fhs.lap;
	if (mode != INQUIRY_ONLY) {
		for (unsigned ch = 2402; ch <= 2480; ch++)
			if (esp_sdr_set_freq(ch)) { P("PLL tune failed at %u MHz\n", ch); return; }
	}
	uint64_t end = sdr_cycles64() + (uint64_t)seconds * sdr_cycles_per_sec();
	unsigned caps = 0, hits = 0, sent = 0, late = 0;
	uint32_t last_rx = 0;
	while (sdr_cycles64() < end) {
		uint64_t now = sdr_cycles64();
		/* Interleave page scan and inquiry scan while disconnected. */
		bool page = mode == PAGE_ONLY || (mode == BOTH && (now / 24000000) % 4 != 0);
		uint32_t clk = (now / 75000) & 0xfffffff;
		/* Interlaced scan visits the other train half a cycle away. */
		if (mode == BOTH && (now / 96000000) % 2) clk ^= 1u << 16;
		/* Sample both halves of a page slot even when the local clock
		 * stays on one train for the entire page timeout. */
		if (page && (now / 12000000) % 2) clk ^= 1u << 12;
		uint32_t rx = 2402 + (page ? bt_hop_page_scan(addr, clk) : bt_hop_inquiry_scan(clk));
		uint32_t tx = 2402 + (page ? bt_hop_page_response(addr, clk, 2, 0) : bt_hop_inquiry_response(clk, 0));
		if (rx != last_rx) {
			if (esp_sdr_set_freq(tx) || esp_sdr_set_freq(rx)) { P("tune failed\n"); break; }
			last_rx = rx;
			continue;
		}
		/* Predict the native clock at response time, including rendering. */
		fhs.clk27_2 = ((now + 1500 * 240) / 300000) & 0x3ffffff;
		size_t len = page ? bt_id_packet(fhs.lap, bits) : bt_encode_packet(BT_LAP_GIAC, BT_DCI, 0x20 | ((clk >> 12) & 31),
					      &hdr, &fhs, 0, NULL, 0, bits);
		struct bt_tx_report tr = {0};
		if (len != (page ? 68 : sizeof(bits)) || bt_tx_stage(bits, len, tx, &tr)) { P("stage failed\n"); break; }
		struct esp_sdr_rx_burst b;
		uint64_t t0;
		if (esp_sdr_rx_capture_dac1_at(RATE, SAMPLES, &b, 0, 0, &t0)) { P("capture failed\n"); break; }
		caps++;
		struct bt_rx_detect d;
		bt_rx_scan_fast(b.words, b.count, page ? fhs.lap : BT_LAP_GIAC, &d);
		if (!d.found || d.errors > 5 || fabsf(d.cfo_hz) > 150000 ||
		    d.hits[0].local_amp < 300 || d.sample < 64) continue;
		hits++;
		uint64_t target = t0 + (d.sample - 64) * 15 + 625 * 240;
		memset(tail, 0, ESP_SDR_SAMPLES_MIN * sizeof(*tail));
		int lead = (int32_t)(target - sdr_cycles64()) / 240;
		if (lead < 160) { late++; continue; }
		int rc = bt_tx_send((uint32_t)target, page ? 2402 + bt_hop_page_response(addr, clk, 0, 1) : rx, &tr);
		if (page && !rc) {
			page_probe(addr, fhs.uap, clk, target, bits, tail);
			last_rx = 0;
			sent++;
			continue;
		}
		P("%s %lu->%lu err=%d lead=%d rc=%d session=%lu us\n", page ? "page ID" : "FHS",
		  (unsigned long)rx, (unsigned long)tx, d.errors, lead, rc, (unsigned long)tr.session_us);
		if (rc == -ETIME && !tr.watchdog_fired && !tr.session_over_limit) { late++; continue; }
		if (rc) break;
		sent++;
		sdr_sleep_ms(10 + (esp_random() % 630));
	}
	P("discover caps=%u hits=%u sent=%u late=%u\n", caps, hits, sent, late);
}

static bool run(char **w, int n)
{
	if (!strcmp(w[0], "bench") || !strcmp(w[0], "rxbench") || !strcmp(w[0], "rxfastbench")) {
		size_t cap;
		esp_sdr_tx_cpu_own();
		bench = (struct bench_buffers *)esp_sdr_tx_loop_buf(2, &cap);
		if (!bench || cap * sizeof(uint32_t) < sizeof(*bench)) return false;
	}
	if (!strcmp(w[0], "bench")) cmd_bench(n >= 2 ? atoi(w[1]) : 50);
	else if (!strcmp(w[0], "rxbench")) cmd_rxbench(n >= 2 ? atoi(w[1]) : 50);
	else if (!strcmp(w[0], "rxfastbench")) cmd_rxfastbench(n >= 2 ? atoi(w[1]) : 50);
	else if (!strcmp(w[0], "mscan"))
		cmd_mscan(n >= 2 ? atof(w[1]) : 5.0,
			   n >= 3 ? (uint32_t)strtoul(w[2], NULL, 10) : 2402,
			   n >= 4 ? atoi(w[3]) : 0,
			   n >= 5 ? atoi(w[4]) : 0);
	else if (!strcmp(w[0], "discover")) cmd_scan(n >= 2 ? atoi(w[1]) : 15, INQUIRY_ONLY);
	else if (!strcmp(w[0], "page")) cmd_scan(n >= 2 ? atoi(w[1]) : 12, PAGE_ONLY);
	else if (!strcmp(w[0], "spp")) cmd_scan(n >= 2 ? atoi(w[1]) : 120, BOTH);
	else if (!strcmp(w[0], "inqch")) cmd_inqch();
	else if (!strcmp(w[0], "gain") && n >= 2) cmd_gain(atoi(w[1]));
	else if (!strcmp(w[0], "txpower") && n >= 2) cmd_txpower(atoi(w[1]));
	else if (!strcmp(w[0], "txsign") && n >= 2) cmd_txsign(atoi(w[1]));
	else if (!strcmp(w[0], "fastlock") && n >= 2)
		cmd_fastlock(atoi(w[1]), n >= 3 ? atoi(w[2]) : 50,
			     n >= 4 ? (uint32_t)strtoul(w[3], NULL, 10) : 0);
	else if (!strcmp(w[0], "txid") && n >= 2)
		cmd_txid((uint32_t)strtoul(w[1], NULL, 10), n >= 3 ? atoi(w[2]) : 200);
	else if (!strcmp(w[0], "turnbench"))
		cmd_turnbench(n >= 2 ? atoi(w[1]) : 20,
			      n >= 3 ? (uint32_t)strtoul(w[2], NULL, 10) : 2402);
	else if (!strcmp(w[0], "fhsprobe"))
		cmd_fhsprobe(n >= 2 ? atof(w[1]) : 5.0,
			     n >= 3 ? atoi(w[2]) : 50,
			     n >= 4 ? atoi(w[3]) : -1,
			     n >= 5 ? atoi(w[4]) : 0);
	else if (!strcmp(w[0], "help"))
		P("bench [reps] | rxbench [reps] | rxfastbench [reps] | mscan <sec> [MHz] [verbose] [maxcaps] | spp [sec] | page [sec] | discover [sec] | inqch | gain <idx>\n"
		  "txpower <0..8> | txsign <1|-1> | fastlock <0|1> [settle_us] [learn_mhz] | txid <MHz> [delay_us] | turnbench [reps] [MHz]\n"
		  "fhsprobe <sec> [settle_us] [power_step] [verbose] | help\n"
		  "bench: GFSK/baseband CPU benchmark. rxbench: RX scan stages (needs radio; run mscan first).\n"
		  "spp: inquiry + page + RFCOMM echo, 1..120 s scan window. discover/page: individual scans.\n"
		  "mscan: capture 16 MS/s banks and detect GIAC inquiry ID packets (RX only).\n"
		  "inqch: print the 32 GIAC inquiry hop channels. gain: set RX gain index.\n"
		  "turnbench: RX->timed ID TX->RX turnaround measurement. fhsprobe: M2 test-only inquiry master\n"
		  "  (sweeps GIAC IDs and listens for the AX200 FHS reply).\n");
	else return false;
	return true;
}


static void spp_task(void *arg)
{
	(void)arg;
	uint8_t mac[6] = { 0 };
	ESP_ERROR_CHECK_WITHOUT_ABORT(esp_read_mac(mac, ESP_MAC_BT));
	P("spp_slave idf %s reset=%d BD_ADDR %02X:%02X:%02X:%02X:%02X:%02X core %d\n", IDF_VER,
	  (int)esp_reset_reason(), mac[0], mac[1], mac[2], mac[3], mac[4], mac[5], CORE);
	static const struct lab_shell shell = {"spp_slave", run};
	lab_shell_run(&shell);
}

void app_main(void)
{
	sdr_os_init();
	esp_log_set_vprintf(sdr_console_vprintf);
	if (xTaskCreatePinnedToCore(spp_task, "spp", 16384, NULL, 5, NULL, CORE) != pdPASS)
		P("spp_slave: no memory for the task\n");
}
