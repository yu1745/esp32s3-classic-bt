/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Bluetooth BR RX front end: 4x boxcar decimation to 4 MS/s, integer discriminator,
 * hard-sliced bit streams and 64-bit sync search (always-on scan path).
 * Host-testable plain C (no IDF dependencies). RX words: Q bits 9:0, I bits 19:10. */
#ifndef BT_BR_BT_RX_H
#define BT_BR_BT_RX_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define BT_RX_SAMPLE_RATE 16000000u
#define BT_RX_DECIM 4
#define BT_RX_PHASES 4
#define BT_RX_BLOCK 16
#define BT_RX_MAX_BLOCKS 256
#define BT_RX_MAX_SYMS 1024
#define BT_RX_SYNC_MAX_ERR 7
#define BT_RX_MAX_HITS 8

struct bt_rx_blocks {
	/* Per block of BT_RX_BLOCK decimated samples: sum of |I|+|Q| of the boxcar sums
	 * and sum of the scaled discriminator values. Used to find signal blocks and the
	 * carrier offset mean without dilution by silent blocks. */
	uint32_t amp_sum[BT_RX_MAX_BLOCKS];
	int32_t f_sum[BT_RX_MAX_BLOCKS];
};

struct bt_rx_hit {
	int phase;        /* input-sample phase 0,4,8,12 (decimated phase * 4) */
	int sym;          /* bit-stream symbol index of the first sync bit */
	int sample;       /* 16*sym + phase (raw sample coordinate of sync start) */
	int errors;       /* Hamming distance of the 64-bit sync word */
	float cfo_hz;     /* carrier offset estimated from this packet's 68 ID symbols */
	float amp_ratio;  /* local packet |I|+|Q| amplitude / noise-block amplitude */
	float local_amp;  /* mean |I|+|Q| of boxcar sums during the packet */
	float noise_amp;  /* mean |I|+|Q| of boxcar sums outside the packet */
};

struct bt_rx_detect {
	bool found;
	int nhits;
	struct bt_rx_hit hits[BT_RX_MAX_HITS];
	/* First hit mirrored for convenience / bench. */
	int phase;
	int sym;
	int sample;
	int errors;
	float cfo_hz;
	int active_blocks;
	int candidates;   /* positions passing the 16-bit prefilter */
	int min_errors;   /* smallest 64-bit Hamming error among prefilter candidates (64 if none) */
	int32_t mean_cross;
	float rss;
	float rail_frac;  /* fraction of raw samples at ADC rails (|I| or |Q| >= 500) */
};

/* Stage 1: boxcar-sum 4 raw complex samples (16 -> 4 MS/s), cross-product discriminator
 * between consecutive decimated samples, scaled to int16 (>>8, saturated). Writes
 * nwords/4 - 1 values (max 4095) to f and returns that count. blk may be NULL. */
size_t bt_rx_dec_disc(const uint32_t *words, size_t nwords, int16_t *f, struct bt_rx_blocks *blk);

/* Estimate the mean discriminator value over signal blocks (blocks whose mean |I|+|Q|
 * exceeds twice the capture mean). mean_amp_out and active_out optional. */
int32_t bt_rx_active_mean(const int16_t *f, size_t flen, const struct bt_rx_blocks *blk,
			  int32_t *mean_amp_out, int *active_out);

/* Stage 2: subtract the per-window mean (4*mean), integrate-and-dump 4 decimated samples
 * per symbol at the 4 phases, hard slice, and pack 1024 symbol bits per phase into
 * bits[phase][0..16] (bit k at word k>>6, bit k&63; 17 words = 1088 bits). */
void bt_rx_slice(const int16_t *f, size_t flen, int32_t mean, uint64_t bits[BT_RX_PHASES][17]);

/* Stage 3: search packed bit streams for the 64-bit sync word of lap. A 16-bit
 * prefilter rejects almost all positions; candidates get the full 64-bit Hamming
 * check. Returns best error count (64 if none) and sets phase/sym. */
int bt_rx_sync_find(const uint64_t bits[BT_RX_PHASES][17], size_t nsym, uint32_t lap,
		    int *phase_out, int *sym_out, int *candidates_out);

/* Stage 3 multi-hit: all distinct sync hits (Hamming distance <= max_err), hits within
 * 32 raw samples of each other merged to the lowest error. Returns number of hits. */
int bt_rx_sync_find_all(const uint64_t bits[BT_RX_PHASES][17], size_t nsym, uint32_t lap,
			int max_err, struct bt_rx_hit *hits, int max_hits, int *candidates_out,
			int *min_err_out);

/* Whole always-on scan of one esp_sdr 16 MS/s RX bank (nwords >= 128). */
void bt_rx_detect(const uint32_t *words, size_t nwords, uint32_t lap,
		  struct bt_rx_detect *out);

/* Recompute the hard-sliced 4-phase bit streams for a capture (used to decode the payload
 * after a sync hit). Returns the number of symbols available per phase (<= 1024). */
size_t bt_rx_slice_capture(const uint32_t *words, size_t nwords,
			   uint64_t bits[BT_RX_PHASES][17]);

/* ---- scalar fast scan path (always-on scan, target <= 10 cycles per raw input sample) ---- */
/* Boxcar-4 + discriminator without block statistics; also returns the sum of f in *fsum. */
size_t bt_rx_dec_disc_fast(const uint32_t *words, size_t nwords, int16_t *f, int32_t *fsum);
/* Hard-slice 4 phases into packed bit streams (same layout as bt_rx_slice). */
void bt_rx_slice_fast(const int16_t *f, size_t flen, int32_t mean, uint64_t bits[BT_RX_PHASES][17]);
/* Bit-parallel 8-bit prefilter + 64-bit popcount sync search (same hits as sync_find_all). */
int bt_rx_sync_find_all_fast(const uint64_t bits[BT_RX_PHASES][17], size_t nsym, uint32_t lap,
			     int max_err, struct bt_rx_hit *hits, int max_hits, int *candidates_out,
			     int *min_err_out);
/* Fast whole-capture scan (raw hit positions and diagnostics; CFR/amp diagnostics for hits only). */
void bt_rx_scan_fast(const uint32_t *words, size_t nwords, uint32_t lap, struct bt_rx_detect *out);
/* PIE decimation front end (Xtensa): same discriminator output as bt_rx_dec_disc_fast. */
size_t bt_rx_dec_disc_pie(const uint32_t *words, size_t nwords, int16_t *f, int32_t *fsum);
/* Same with block statistics for active-mean/diagnostic compatibility. */
size_t bt_rx_dec_disc_pie_blk(const uint32_t *words, size_t nwords, int16_t *f, struct bt_rx_blocks *blk);

/* ---- timed packets: the symbol edges are known, so integrate and dump at 16 MS/s ---- */
/* One discriminator value per symbol of 16 words from the sums over its halves. Eight samples act as
 * the channel filter: transmitters a few MHz away would otherwise break one packet in ten.
 * p must be 16 byte aligned. */
void bt_timed_soft(const uint32_t *p, int32_t *out, size_t n);
void bt_timed_soft_c(const uint32_t *p, int32_t *out, size_t n);

/* Pack RX raw word helpers (same layout as esp_sdr_rx_i/q). */
static inline int16_t bt_rx_word_i(uint32_t w)
{
	return (int16_t)((int32_t)(w << 12) >> 22);
}
static inline int16_t bt_rx_word_q(uint32_t w)
{
	return (int16_t)((int32_t)(w << 22) >> 22);
}

#endif
