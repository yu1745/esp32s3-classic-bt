/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Bluetooth BR RX front end: see bt_rx.h.
 * Always-on scan: 16 MS/s -> 4 MS/s (boxcar 4) -> integer discriminator -> active-block
 * mean removal -> hard-sliced symbol bits at 4 phases -> sync word correlation. */
#include "bt_br/bt_rx.h"
#include "bt_br/bt_bb.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define RX_CLUSTER_SAMPLES 32

#ifdef __XTENSA__
extern void bt_rx_slice_pack(const int16_t *f, size_t kmain, int32_t thr, uint64_t bits[BT_RX_PHASES][17]);
#endif

static inline unsigned popcount64(uint64_t x)
{
	x = x - ((x >> 1) & 0x5555555555555555ull);
	x = (x & 0x3333333333333333ull) + ((x >> 2) & 0x3333333333333333ull);
	x = (x + (x >> 4)) & 0x0f0f0f0f0f0f0f0full;
	x += x >> 8;
	x += x >> 16;
	x += x >> 32;
	return (unsigned)(x & 0x7fu);
}

static inline int32_t div_round32(int32_t a, int32_t b) { return (a >= 0 ? a + b/2 : a - b/2)/b; }

static inline int32_t div_round(int64_t a, int64_t b)
{
	if (a >= 0) return (int32_t)((a + b / 2) / b);
	return (int32_t)((a - b / 2) / b);
}

size_t bt_rx_dec_disc(const uint32_t *words, size_t nwords, int16_t *f, struct bt_rx_blocks *blk)
{
	const size_t ng = nwords >> 2;
	if (blk) memset(blk, 0, sizeof(*blk));
	if (ng < 2) return 0;
	int32_t pi = 0, pq = 0;
	size_t m = 0;
	for (size_t g = 0; g < ng; g++) {
		const uint32_t *w = words + 4 * g;
		int32_t si = 0, sq = 0;
		for (int k = 0; k < 4; k++) {
			const int32_t i = bt_rx_word_i(w[k]);
			const int32_t q = bt_rx_word_q(w[k]);
			si += i;
			sq += q;
		}
		if (g) {
			int32_t v = (sq * pi - si * pq) >> 8;
			if (v > 32767) v = 32767;
			else if (v < -32768) v = -32768;
			f[m] = (int16_t)v;
			if (blk) {
				const size_t b = m >> 4;
				if (b < BT_RX_MAX_BLOCKS) {
					blk->amp_sum[b] += (uint32_t)(abs(si) + abs(sq));
					blk->f_sum[b] += v;
				}
			}
			m++;
		}
		pi = si;
		pq = sq;
	}
	return m;
}

int32_t bt_rx_active_mean(const int16_t *f, size_t flen, const struct bt_rx_blocks *blk,
			  int32_t *mean_amp_out, int *active_out)
{
	if (flen < 4 || !blk) {
		int64_t s = 0;
		for (size_t i = 0; i < flen; i++) s += f[i];
		if (mean_amp_out) *mean_amp_out = 0;
		if (active_out) *active_out = 0;
		return flen ? div_round(s, (int64_t)flen) : 0;
	}
	const size_t nb = (flen + BT_RX_BLOCK - 1) / BT_RX_BLOCK;
	uint32_t total_amp = 0;       /* 32 bits hold the sums of BT_RX_MAX_SYMS symbols */
	for (size_t b = 0; b < nb; b++) total_amp += blk->amp_sum[b];
	const uint32_t avg_amp = total_amp / flen;
	const uint32_t thr16 = 2 * avg_amp * BT_RX_BLOCK;
	int32_t sf = 0, sa = 0;
	size_t nac = 0;
	int nblocks = 0;
	const size_t full = flen / BT_RX_BLOCK;
	for (size_t b = 0; b < full; b++) {
		const uint32_t a = blk->amp_sum[b];
		if (a > thr16) {
			sf += blk->f_sum[b];
			sa += a;
			nac += BT_RX_BLOCK;
			nblocks++;
		}
	}
	if (full < nb) {
		const size_t off = full * BT_RX_BLOCK;
		const size_t len = flen - off;
		const uint32_t a = blk->amp_sum[full];
		if (a > 2 * avg_amp * len) {
			sf += blk->f_sum[full];
			sa += a;
			nac += len;
			nblocks++;
		}
	}
	if (nac == 0) {
		int32_t s = 0;
		for (size_t b = 0; b < nb; b++) s += blk->f_sum[b];
		if (mean_amp_out) *mean_amp_out = (int32_t)avg_amp;
		if (active_out) *active_out = 0;
		return div_round32(s, (int32_t)flen);
	}
	if (mean_amp_out) *mean_amp_out = div_round32(sa, (int32_t)nac);
	if (active_out) *active_out = nblocks;
	return div_round32(sf, (int32_t)nac);
}

void bt_rx_slice(const int16_t *f, size_t flen, int32_t mean, uint64_t bits[BT_RX_PHASES][17])
{
	memset(bits, 0, sizeof(uint64_t) * BT_RX_PHASES * 17);
	if (flen < 4) return;
	const int64_t thr = (int64_t)mean * 4;
	uint32_t *b32 = (uint32_t *)bits;
	int32_t win = f[0] + f[1] + f[2] + f[3];
	const size_t n = flen - 3;
	for (size_t j = 0; j < n; j++) {
		if (j) win += f[j + 3] - f[j - 1];
		const size_t k = j >> 2;
		if (k >= BT_RX_MAX_SYMS) break;
		const unsigned ph = (unsigned)(j & 3);
		const uint32_t bit = (uint32_t)((int64_t)win > thr);
		/* bits[ph] layout in 32-bit words: word k>>5, bit k&31 */
		b32[ph * 34 + (k >> 5)] |= bit << (k & 31);
	}
}

int bt_rx_sync_find_all(const uint64_t bits[BT_RX_PHASES][17], size_t nsym, uint32_t lap,
			int max_err, struct bt_rx_hit *hits, int max_hits, int *candidates_out,
			int *min_err_out)
{
	const uint64_t sync = bt_sync_word(lap);
	const uint16_t pat16 = (uint16_t)(sync & 0xffffu);
	int nh = 0, cands = 0, min_err = 64;
	if (nsym > BT_RX_MAX_SYMS) nsym = BT_RX_MAX_SYMS;
	for (int ph = 0; ph < BT_RX_PHASES; ph++) {
		uint64_t w = bits[ph][0];
		int wi = 0, bpos = 0;
		uint32_t r = 0;
		for (size_t s = 0; s < nsym; s++) {
			const uint32_t b = (uint32_t)(w & 1);
			w >>= 1;
			if (++bpos == 64) {
				bpos = 0;
				if (++wi < 17) w = bits[ph][wi];
			}
			r = (r >> 1) | (b << 15);
			if (s < 15) continue;
			uint32_t x = r ^ pat16;
			x = x - ((x >> 1) & 0x5555u);
			x = (x & 0x3333u) + ((x >> 2) & 0x3333u);
			x = (x + (x >> 4)) & 0x0f0fu;
			x = (x + (x >> 8)) & 0x1fu;
			if (x > 4) continue;
			cands++;
			const size_t st = s - 15;
			const size_t qw = st >> 6;
			const int sh = (int)(st & 63);
			uint64_t win = bits[ph][qw] >> sh;
			if (sh) win |= bits[ph][qw + 1] << (64 - sh);
			const int err = (int)popcount64(win ^ sync);
			if (err < min_err) min_err = err;
			if (err > max_err) continue;
			const int phase = ph * 4;
			const int sample = 16 * (int)st + phase;
			/* Merge hits of the same packet (different timing phase / near position). */
			int merged = 0;
			for (int i = 0; i < nh; i++) {
				int d = hits[i].sample - sample;
				if (d < 0) d = -d;
				if (d <= RX_CLUSTER_SAMPLES) {
					if (err < hits[i].errors) {
						hits[i].errors = err;
						hits[i].phase = phase;
						hits[i].sym = (int)st;
						hits[i].sample = sample;
					}
					merged = 1;
					break;
				}
			}
			if (merged || nh >= max_hits) continue;
			hits[nh].phase = phase;
			hits[nh].sym = (int)st;
			hits[nh].sample = sample;
			hits[nh].errors = err;
			hits[nh].cfo_hz = 0.0f;
			hits[nh].amp_ratio = 0.0f;
			hits[nh].local_amp = 0.0f;
			hits[nh].noise_amp = 0.0f;
			nh++;
		}
	}
	/* Sort by sample coordinate. */
	for (int i = 1; i < nh; i++) {
		const struct bt_rx_hit key = hits[i];
		int j = i - 1;
		while (j >= 0 && hits[j].sample > key.sample) {
			hits[j + 1] = hits[j];
			j--;
		}
		hits[j + 1] = key;
	}
	if (candidates_out) *candidates_out = cands;
	if (min_err_out) *min_err_out = min_err;
	return nh;
}

int bt_rx_sync_find(const uint64_t bits[BT_RX_PHASES][17], size_t nsym, uint32_t lap,
		    int *phase_out, int *sym_out, int *candidates_out)
{
	struct bt_rx_hit h[1];
	/* Find best over all hits by using a temporary larger list. */
	struct bt_rx_hit all[8];
	int n = bt_rx_sync_find_all(bits, nsym, lap, BT_RX_SYNC_MAX_ERR, all, 8, candidates_out, NULL);
	int best = 65;
	if (n <= 0) {
		if (phase_out) *phase_out = -1;
		if (sym_out) *sym_out = -1;
		return 65;
	}
	int bi = 0;
	for (int i = 0; i < n; i++) {
		if (all[i].errors < best) {
			best = all[i].errors;
			bi = i;
		}
	}
	(void)h;
	if (phase_out) *phase_out = all[bi].phase;
	if (sym_out) *sym_out = all[bi].sym;
	return best;
}

/* Fill local CFO/amplitude diagnostics for one hit from f and block sums. */
#define PI_F 3.14159265f

static void hit_diag(struct bt_rx_hit *h, const int16_t *f, size_t flen,
		     const struct bt_rx_blocks *blk)
{
	const int ph = h->phase / 4;
	long j0 = 4L * ((long)h->sym - 4) + ph;
	long j1 = j0 + 4L * 68 - 1;
	if (j0 < 0) j0 = 0;
	if (j1 >= (long)flen) j1 = (long)flen - 1;
	if (j1 < j0) return;
	int64_t sf = 0;
	for (long j = j0; j <= j1; j++) sf += f[j];
	const long ns = j1 - j0 + 2; /* +1 inclusive, +1 rounds */
	const int32_t mean_f = div_round(sf, ns);

	/* Blocks fully inside the packet give local amplitude and noise floor. */
	const size_t nb = (flen + BT_RX_BLOCK - 1) / BT_RX_BLOCK;
	size_t b0 = (size_t)((j0 + BT_RX_BLOCK - 1) / BT_RX_BLOCK);
	if (b0 > nb) b0 = nb;
	size_t b1 = 0;
	if (j1 >= BT_RX_BLOCK - 1) b1 = (size_t)((j1 - (BT_RX_BLOCK - 1)) / BT_RX_BLOCK) + 1;
	if (b1 > nb) b1 = nb;
	if (b1 <= b0) {
		b0 = (size_t)(j0 / BT_RX_BLOCK);
		b1 = (size_t)(j1 / BT_RX_BLOCK) + 1;
		if (b1 > nb) b1 = nb;
	}
	uint32_t loc = 0, nsum = 0;
	size_t nloc = 0, nnoise = 0;
	for (size_t b = 0; b < nb; b++) {
		const size_t off = b * BT_RX_BLOCK;
		const size_t len = (flen - off) < BT_RX_BLOCK ? (flen - off) : BT_RX_BLOCK;
		if (b >= b0 && b < b1) {
			loc += blk->amp_sum[b];
			nloc += len;
		} else {
			nsum += blk->amp_sum[b];
			nnoise += len;
		}
	}
	if (nloc == 0 || nnoise == 0) return;
	const float local_amp = (float)loc / (float)nloc;
	const float noise_amp = (float)nsum / (float)nnoise;
	h->local_amp = local_amp;
	h->noise_amp = noise_amp;
	h->amp_ratio = noise_amp > 0.0f ? local_amp / noise_amp : 0.0f;
	/* mean f (scaled >>8) ~= A^2*sin(theta)/16 with A = local_amp*pi/16. */
	const float a = local_amp * PI_F / 16.0f;
	const float a2 = a * a;
	float s = a2 > 0.0f ? (float)mean_f * 16.0f / a2 : 0.0f;
	if (s > 0.999f) s = 0.999f;
	if (s < -0.999f) s = -0.999f;
	const float theta = asinf(s);
	h->cfo_hz = theta * (float)BT_RX_SAMPLE_RATE / ((float)BT_RX_DECIM * 2.0f * PI_F);
}

/* Static scratch shared by detect and slice_capture (not reentrant). */
static int16_t g_rx_f[BT_RX_MAX_SYMS * 4];
static struct bt_rx_blocks g_rx_blk;

size_t bt_rx_slice_capture(const uint32_t *words, size_t nwords,
			   uint64_t bits[BT_RX_PHASES][17])
{
	memset(bits, 0, sizeof(uint64_t) * BT_RX_PHASES * 17);
	if (nwords < 128) return 0;
	const size_t flen = bt_rx_dec_disc(words, nwords, g_rx_f, &g_rx_blk);
	if (flen < 4) return 0;
	int32_t mean_amp = 0;
	int active = 0;
	const int32_t mean = bt_rx_active_mean(g_rx_f, flen, &g_rx_blk, &mean_amp, &active);
	bt_rx_slice(g_rx_f, flen, mean, bits);
	return ((flen - 4) / 4) + 1;
}

void bt_rx_detect(const uint32_t *words, size_t nwords, uint32_t lap, struct bt_rx_detect *out)
{
	static uint64_t bits[BT_RX_PHASES][17];
	int16_t *const f = g_rx_f;
	struct bt_rx_blocks *const blk = &g_rx_blk;
	memset(out, 0, sizeof(*out));
	out->errors = 64;
	out->phase = -1;
	out->sym = -1;
	out->sample = -1;
	if (nwords < 128) return;

	int64_t sume = 0;
	int rails = 0;
	for (size_t n = 0; n < nwords; n++) {
		const int32_t i = bt_rx_word_i(words[n]);
		const int32_t q = bt_rx_word_q(words[n]);
		sume += (int64_t)i * i + (int64_t)q * q;
		if (i >= 500 || i <= -500 || q >= 500 || q <= -500) rails++;
	}
	out->rss = (float)sqrt((double)sume / (double)nwords);
	out->rail_frac = (float)rails / (float)nwords;

	const size_t flen = bt_rx_dec_disc(words, nwords, f, blk);
	if (flen < 4) return;
	int32_t mean_amp = 0;
	int active = 0;
	const int32_t mean = bt_rx_active_mean(f, flen, blk, &mean_amp, &active);
	out->mean_cross = mean;
	out->active_blocks = active;
	bt_rx_slice(f, flen, mean, bits);
	const size_t nsym = ((flen - 4) / 4) + 1;
	int nh = bt_rx_sync_find_all(bits, nsym, lap, BT_RX_SYNC_MAX_ERR,
				    out->hits, BT_RX_MAX_HITS, &out->candidates, &out->min_errors);
	out->nhits = nh;
	for (int i = 0; i < nh; i++) hit_diag(&out->hits[i], f, flen, blk);
	if (nh > 0) {
		out->found = true;
		out->phase = out->hits[0].phase;
		out->sym = out->hits[0].sym;
		out->sample = out->hits[0].sample;
		out->errors = out->hits[0].errors;
		out->cfo_hz = out->hits[0].cfo_hz;
	}
}

/* ---- scalar fast scan path ---- */

static inline int32_t rx_word_i_fast(uint32_t w)
{
	return (int32_t)(w << 12) >> 22;
}

static inline int32_t rx_word_q_fast(uint32_t w)
{
	return (int32_t)(w << 22) >> 22;
}

size_t bt_rx_dec_disc_fast(const uint32_t *words, size_t nwords, int16_t *f, int32_t *fsum)
{
	const size_t ng = nwords >> 2;
	if (ng < 2) {
		if (fsum) *fsum = 0;
		return 0;
	}
	const uint32_t *w = words;
	uint32_t w0 = w[0], w1 = w[1], w2 = w[2], w3 = w[3];
	int32_t pi = rx_word_i_fast(w0) + rx_word_i_fast(w1) + rx_word_i_fast(w2) + rx_word_i_fast(w3);
	int32_t pq = rx_word_q_fast(w0) + rx_word_q_fast(w1) + rx_word_q_fast(w2) + rx_word_q_fast(w3);
	int32_t sum = 0;
	size_t m = 0;
	w += 4;
	for (size_t g = 1; g < ng; g++, w += 4) {
		w0 = w[0]; w1 = w[1]; w2 = w[2]; w3 = w[3];
		int32_t si = rx_word_i_fast(w0) + rx_word_i_fast(w1) + rx_word_i_fast(w2) + rx_word_i_fast(w3);
		int32_t sq = rx_word_q_fast(w0) + rx_word_q_fast(w1) + rx_word_q_fast(w2) + rx_word_q_fast(w3);
		int32_t v = (sq * pi - si * pq) >> 8;
		if (v > 32767) v = 32767;
		else if (v < -32768) v = -32768;
		f[m++] = (int16_t)v;
		sum += v;
		pi = si;
		pq = sq;
	}
	if (fsum) *fsum = sum;
	return m;
}

void bt_rx_slice_fast(const int16_t *f, size_t flen, int32_t mean, uint64_t bits[BT_RX_PHASES][17])
{
	memset(bits, 0, sizeof(uint64_t) * BT_RX_PHASES * 17);
	if (flen < 4) return;
	const int32_t thr = mean * 4;
	uint32_t *w32 = (uint32_t *)bits;
	const size_t nsym = ((flen - 4) / 4) + 1;
	const size_t kfull = (flen >= 8) ? ((flen - 8) / 4 + 1) : 0;
	size_t k = 0;
#ifdef __XTENSA__
	{
		const size_t kmain = kfull < BT_RX_MAX_SYMS ? kfull : BT_RX_MAX_SYMS;
		if (kmain) bt_rx_slice_pack(f, kmain, thr, bits);
		k = kmain;
	}
#else
	int32_t a = f[0], b = f[1], c = f[2], d = f[3];
	int32_t w = a + b + c + d;
	const int16_t *p = f + 4;
	while (k < kfull && k < BT_RX_MAX_SYMS) {
		size_t n = kfull - k;
		if (n > 32) n = 32;
		if (n > BT_RX_MAX_SYMS - k) n = BT_RX_MAX_SYMS - k;
		uint32_t b0 = 0, b1 = 0, b2 = 0, b3 = 0;
		#pragma GCC unroll 1
		for (size_t i = 0; i < n; i++) {
			const int32_t w0 = w;
			int32_t e = p[0];
			const int32_t w1 = w0 - a + e;
			a = e;
			e = p[1];
			const int32_t w2 = w1 - b + e;
			b = e;
			e = p[2];
			const int32_t w3 = w2 - c + e;
			c = e;
			e = p[3];
			w = w3 - d + e;
			d = e;
			p += 4;
			b0 |= (uint32_t)(w0 > thr) << i;
			b1 |= (uint32_t)(w1 > thr) << i;
			b2 |= (uint32_t)(w2 > thr) << i;
			b3 |= (uint32_t)(w3 > thr) << i;
		}
		const size_t wi = k >> 5;
		w32[wi] = b0;
		w32[34 + wi] = b1;
		w32[68 + wi] = b2;
		w32[102 + wi] = b3;
		k += n;
	}
#endif
	/* Tail symbols (< 1 symbol usually): compute each phase window with bounds. */
	for (; k < nsym && k < BT_RX_MAX_SYMS; k++) {
		const size_t j = 4 * k;
		const unsigned bit = (unsigned)(k & 31);
		const size_t wi = k >> 5;
		if (j + 3 < flen) {
			const int32_t s0 = (int32_t)f[j] + f[j + 1] + f[j + 2] + f[j + 3];
			if (s0 > thr) w32[wi] |= 1u << bit;
		}
		if (j + 4 < flen) {
			const int32_t s1 = (int32_t)f[j + 1] + f[j + 2] + f[j + 3] + f[j + 4];
			if (s1 > thr) w32[34 + wi] |= 1u << bit;
		}
		if (j + 5 < flen) {
			const int32_t s2 = (int32_t)f[j + 2] + f[j + 3] + f[j + 4] + f[j + 5];
			if (s2 > thr) w32[68 + wi] |= 1u << bit;
		}
		if (j + 6 < flen) {
			const int32_t s3 = (int32_t)f[j + 3] + f[j + 4] + f[j + 5] + f[j + 6];
			if (s3 > thr) w32[102 + wi] |= 1u << bit;
		}
	}
}

static inline unsigned popcount32_fast(uint32_t x)
{
	x = x - ((x >> 1) & 0x55555555u);
	x = (x & 0x33333333u) + ((x >> 2) & 0x33333333u);
	x = (x + (x >> 4)) & 0x0f0f0f0fu;
	return (x * 0x01010101u) >> 24;
}

int bt_rx_sync_find_all_fast(const uint64_t bits[BT_RX_PHASES][17], size_t nsym, uint32_t lap,
			     int max_err, struct bt_rx_hit *hits, int max_hits, int *candidates_out,
			     int *min_err_out)
{
	const uint64_t sync = bt_sync_word(lap);
	const uint32_t slo = (uint32_t)sync, shi = (uint32_t)(sync >> 32);
	const uint32_t *base = (const uint32_t *)bits;
	int nh = 0, cands = 0, min_err = 64;
	if (nsym > BT_RX_MAX_SYMS) nsym = BT_RX_MAX_SYMS;
	if (nsym < 64) {
		if (candidates_out) *candidates_out = 0;
		if (min_err_out) *min_err_out = 64;
		return 0;
	}
	const size_t last_start = nsym - 64;
	for (int ph = 0; ph < BT_RX_PHASES; ph++) {
		const uint32_t *bp = base + ph * 34;
		for (size_t wi = 0; wi < 34; wi++) {
			const size_t bstart = wi * 32;
			if (bstart > last_start) break;
			const uint32_t W0 = bp[wi];
			const uint32_t W1 = (wi + 1 < 34) ? bp[wi + 1] : 0;
			const uint32_t W2 = (wi + 2 < 34) ? bp[wi + 2] : 0;
			uint32_t once = 0, twice = 0;
			#pragma GCC unroll 8
			for (int j = 0; j < 8; j++) {
				const uint32_t M = j ? ((W0 >> j) | (W1 << (32 - j))) : W0;
				const uint32_t sm = (uint32_t)(-(int32_t)((sync >> j) & 1u));
				const uint32_t mis = M ^ sm;
				twice |= once & mis;
				once |= mis;
			}
			/* <= 1 mismatch in the first 8 sync bits. */
			uint32_t valid = ~twice;
			const size_t max_i = last_start - bstart;
			if (max_i < 31) valid &= (1u << (max_i + 1)) - 1u;
			while (valid) {
				const unsigned i = (unsigned)__builtin_ctz(valid);
				valid &= valid - 1u;
				const size_t st = bstart + i;
				uint32_t lo, hi;
				if (i == 0) {
					lo = W0;
					hi = W1;
				} else {
					lo = (W0 >> i) | (W1 << (32 - i));
					hi = (W1 >> i) | (W2 << (32 - i));
				}
				const int err = (int)popcount32_fast(lo ^ slo) +
						(int)popcount32_fast(hi ^ shi);
				if (err < min_err) min_err = err;
				cands++;
				if (err > max_err) continue;
				const int phase = ph * 4;
				const int sample = 16 * (int)st + phase;
				int merged = 0;
				for (int q = 0; q < nh; q++) {
					int d = hits[q].sample - sample;
					if (d < 0) d = -d;
					if (d <= RX_CLUSTER_SAMPLES) {
						if (err < hits[q].errors) {
							hits[q].errors = err;
							hits[q].phase = phase;
							hits[q].sym = (int)st;
							hits[q].sample = sample;
						}
						merged = 1;
						break;
					}
				}
				if (merged || nh >= max_hits) continue;
				hits[nh].phase = phase;
				hits[nh].sym = (int)st;
				hits[nh].sample = sample;
				hits[nh].errors = err;
				hits[nh].cfo_hz = 0.0f;
				hits[nh].amp_ratio = 0.0f;
				hits[nh].local_amp = 0.0f;
				hits[nh].noise_amp = 0.0f;
				nh++;
			}
		}
	}
	for (int i = 1; i < nh; i++) {
		const struct bt_rx_hit key = hits[i];
		int j = i - 1;
		while (j >= 0 && hits[j].sample > key.sample) {
			hits[j + 1] = hits[j];
			j--;
		}
		hits[j + 1] = key;
	}
	if (candidates_out) *candidates_out = cands;
	if (min_err_out) *min_err_out = min_err;
	return nh;
}

#ifdef __XTENSA__
extern void bt_rx_decimate_pie(const uint32_t *words, int nblocks, int32_t *out_i, int32_t *out_q);
extern void bt_rx_slice_pack(const int16_t *f, size_t kmain, int32_t thr, uint64_t bits[BT_RX_PHASES][17]);
struct pie_chunk_ctx {
	int32_t pi;
	int32_t pq;
	uint32_t *amp;
	int32_t *fs;
};
extern void bt_rx_cross_chunk(const int32_t *sip, const int32_t *sqp, int16_t *fp,
			      size_t cg, struct pie_chunk_ctx *ctx);
#endif

size_t bt_rx_dec_disc_pie_blk(const uint32_t *words, size_t nwords, int16_t *f,
			      struct bt_rx_blocks *blk)
{
#if defined(__riscv) || defined(BT_SOFT_FAST)
	const size_t n = nwords >> 2;
	memset(blk, 0, sizeof(*blk));
	if (n < 2) return 0;
	int32_t li = 0, lq = 0;
	for (size_t g = 0; g < n; g++, words += 4) {
		const uint32_t a = words[0], b = words[1], c = words[2], d = words[3];
		const int32_t i = rx_word_i_fast(a) + rx_word_i_fast(b) + rx_word_i_fast(c) + rx_word_i_fast(d);
		const int32_t q = rx_word_q_fast(a) + rx_word_q_fast(b) + rx_word_q_fast(c) + rx_word_q_fast(d);
		if (g) {
			const size_t m = g - 1;
			const int32_t v = (q*li - i*lq) >> 8;
			*f++ = v;
			blk->f_sum[m >> 4] += v;
			if (!(m & 3)) blk->amp_sum[m >> 4] += 4*(abs(i) + abs(q)); /* enough for a mean */
		}
		li = i;
		lq = q;
	}
	return n - 1;
#elif !defined(__XTENSA__)
	return bt_rx_dec_disc(words, nwords, f, blk);
#else
	const size_t ng = nwords >> 2;
	memset(blk, 0, sizeof(*blk));
	if (ng < 2) return 0;
	static int32_t __attribute__((aligned(16))) sb_i[256];
	static int32_t __attribute__((aligned(16))) sb_q[256];
	int32_t pi = (int32_t)rx_word_i_fast(words[0]) + rx_word_i_fast(words[1]) +
		     rx_word_i_fast(words[2]) + rx_word_i_fast(words[3]);
	int32_t pq = (int32_t)rx_word_q_fast(words[0]) + rx_word_q_fast(words[1]) +
		     rx_word_q_fast(words[2]) + rx_word_q_fast(words[3]);
	size_t g = 1, m = 0;
	const bool pie_ok = (((uintptr_t)words & 15u) == 0);
	while (g < ng) {
		const size_t rem = ng - g;
		if (pie_ok && rem >= 4) {
			size_t cg = rem < 256 ? (rem & ~(size_t)3) : 256;
			if (((m + cg - 1) >> 4) < BT_RX_MAX_BLOCKS) {
				bt_rx_decimate_pie(words + 4 * g, (int)(cg >> 2), sb_i, sb_q);
				struct pie_chunk_ctx ctx = {
					.pi = pi, .pq = pq,
					.amp = &blk->amp_sum[m >> 4],
					.fs = &blk->f_sum[m >> 4],
				};
				bt_rx_cross_chunk(sb_i, sb_q, f + m, cg, &ctx);
				pi = ctx.pi;
				pq = ctx.pq;
				m += cg;
				g += cg;
				continue;
			}
		}
		{
			const uint32_t *w = words + 4 * g;
			const int32_t si = (int32_t)rx_word_i_fast(w[0]) + rx_word_i_fast(w[1]) +
					   rx_word_i_fast(w[2]) + rx_word_i_fast(w[3]);
			const int32_t sq = (int32_t)rx_word_q_fast(w[0]) + rx_word_q_fast(w[1]) +
					   rx_word_q_fast(w[2]) + rx_word_q_fast(w[3]);
			const int32_t v = (sq * pi - si * pq) >> 8;
			f[m] = (int16_t)v;
			const size_t b = m >> 4;
			if (b < BT_RX_MAX_BLOCKS) {
				blk->amp_sum[b] += (uint32_t)(abs(si) + abs(sq));
				blk->f_sum[b] += v;
			}
			m++;
			pi = si;
			pq = sq;
			g++;
		}
	}
	return m;
#endif
}

size_t bt_rx_dec_disc_pie(const uint32_t *words, size_t nwords, int16_t *f, int32_t *fsum)
{
	struct bt_rx_blocks blk;
	const size_t m = bt_rx_dec_disc_pie_blk(words, nwords, f, &blk);
	if (fsum) {
		const size_t nb = (m + BT_RX_BLOCK - 1) / BT_RX_BLOCK;
		int32_t s = 0;
		for (size_t b = 0; b < nb && b < BT_RX_MAX_BLOCKS; b++) s += blk.f_sum[b];
		*fsum = s;
	}
	return m;
}

void bt_rx_scan_fast(const uint32_t *words, size_t nwords, uint32_t lap, struct bt_rx_detect *out)
{
	static uint64_t fbits[BT_RX_PHASES][17];
	memset(out, 0, sizeof(*out));
	out->errors = 64;
	out->phase = -1;
	out->sym = -1;
	out->sample = -1;
	if (nwords < 128) return;
	const int32_t flen = (int32_t)bt_rx_dec_disc_pie_blk(words, nwords, g_rx_f, &g_rx_blk);
	if (flen < 4) return;
	int32_t mean_amp = 0;
	int active = 0;
	const int32_t mean = bt_rx_active_mean(g_rx_f, (size_t)flen, &g_rx_blk, &mean_amp, &active);
	out->mean_cross = mean;
	out->active_blocks = active;
	bt_rx_slice_fast(g_rx_f, (size_t)flen, mean, fbits);
	const size_t nsym = ((size_t)(flen - 4) / 4) + 1;
	int nh = bt_rx_sync_find_all_fast(fbits, nsym, lap, BT_RX_SYNC_MAX_ERR,
					  out->hits, BT_RX_MAX_HITS, &out->candidates, &out->min_errors);
	out->nhits = nh;
	for (int i = 0; i < nh; i++) hit_diag(&out->hits[i], g_rx_f, (size_t)flen, &g_rx_blk);
	if (nh > 0) {
		out->found = true;
		out->phase = out->hits[0].phase;
		out->sym = out->hits[0].sym;
		out->sample = out->hits[0].sample;
		out->errors = out->hits[0].errors;
		out->cfo_hz = out->hits[0].cfo_hz;
	}
}

void bt_timed_soft_c(const uint32_t *p, int32_t *out, size_t n)
{
	for (; n; n--, p += 16) {
		int32_t s[4] = {0};
		for (int k = 0; k < 16; k++) {
			s[k/8*2] += rx_word_i_fast(p[k]);
			s[k/8*2+1] += rx_word_q_fast(p[k]);
		}
		*out++ = s[0]*s[3] - s[1]*s[2];
	}
}

#if defined(__riscv) || defined(BT_SOFT_FAST)
/* Four samples instead of 16: the ESP32-C3 has about 100 us between a packet and its reply. Three samples apart,
 * the two of a half attenuate neighbours 2 to 4 MHz away. */
void bt_timed_soft(const uint32_t *p, int32_t *out, size_t n)
{
	for (; n; n--, p += 16) {
		const uint32_t a = p[2], b = p[5], c = p[10], d = p[13];
		const int32_t i0 = rx_word_i_fast(a) + rx_word_i_fast(b), q0 = rx_word_q_fast(a) + rx_word_q_fast(b);
		const int32_t i1 = rx_word_i_fast(c) + rx_word_i_fast(d), q1 = rx_word_q_fast(c) + rx_word_q_fast(d);
		*out++ = i0*q1 - q0*i1;
	}
}
#elif !defined(__XTENSA__)
void bt_timed_soft(const uint32_t *p, int32_t *out, size_t n) { bt_timed_soft_c(p, out, n); }
#endif
