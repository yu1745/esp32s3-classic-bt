/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "bt_br/bt_gfsk.h"

#include "bt_br/bt_gfsk_tx_lut.h"

#include <errno.h>
#include <math.h>
#include <stdbool.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

size_t bt_gfsk_gauss_kernel(float *out, uint32_t sps, float bt, uint32_t span)
{
	if (sps == 0 || bt <= 0.0f)
		return 0;
	size_t len = 2u * span * sps + 1u;
	float sigma = sqrtf(logf(2.0f)) / (2.0f * (float)M_PI * bt); /* in symbol periods */
	double sum = 0.0;
	for (size_t j = 0; j < len; j++) {
		float t = ((float)j - (float)(span * sps)) / (float)sps;
		float v = expf(-(t * t) / (2.0f * sigma * sigma));
		out[j] = v;
		sum += v;
	}
	if (sum <= 0.0)
		return 0;
	float inv = (float)(1.0 / sum);
	for (size_t j = 0; j < len; j++)
		out[j] *= inv;
	return len;
}

void bt_gfsk_modulate(const uint8_t *bits, size_t nbits, uint32_t sps, float h, float bt,
		      float freq_offset_hz, float phase0, float *out_i, float *out_q)
{
	if (nbits == 0 || sps == 0)
		return;
	const uint32_t span = 3;
	size_t total = nbits * sps;
	if (sps > 64)
		return;
	float g[6 * 64 + 1];
	size_t glen = bt_gfsk_gauss_kernel(g, sps, bt, span);
	size_t delay = span * sps;
	/* Build the Gaussian-filtered NRZ frequency deviation waveform (±1 at symbol
	 * rate), stored temporarily in out_i. */
	for (size_t n = 0; n < total; n++) {
		float acc = 0.0f;
		for (size_t j = 0; j < glen; j++) {
			long m = (long)n + (long)delay - (long)j;
			if (m >= 0 && (size_t)m < total) {
				size_t k = (size_t)m / sps;
				acc += g[j] * ((bits[k] & 1) ? 1.0f : -1.0f);
			}
		}
		out_i[n] = acc;
	}
	float dev_hz = (h * 0.5f) * (float)BT_GFSK_SYMBOL_RATE;
	float fs = (float)sps * (float)BT_GFSK_SYMBOL_RATE;
	float step_scale = 2.0f * (float)M_PI / fs;
	float step_off = step_scale * freq_offset_hz;
	float phase = phase0;
	for (size_t n = 0; n < total; n++) {
		float fdev = out_i[n];
		out_i[n] = cosf(phase);
		out_q[n] = sinf(phase);
		phase += step_scale * dev_hz * fdev + step_off;
	}
}

void bt_gfsk_discriminator(const float *i, const float *q, size_t len, float *freq)
{
	if (len == 0)
		return;
	freq[0] = 0.0f;
	for (size_t n = 1; n < len; n++) {
		float cross = q[n] * i[n - 1] - i[n] * q[n - 1];
		float dot = i[n] * i[n - 1] + q[n] * q[n - 1];
		freq[n] = atan2f(cross, dot);
	}
}

float bt_gfsk_estimate_offset(const float *freq, size_t freq_len, size_t start, size_t count)
{
	if (start >= freq_len)
		return 0.0f;
	if (count > freq_len - start)
		count = freq_len - start;
	if (count == 0)
		return 0.0f;
	double s = 0.0;
	for (size_t n = 0; n < count; n++)
		s += freq[start + n];
	return (float)(s / (double)count);
}

void bt_gfsk_demod_bits(const float *freq, size_t freq_len, size_t start, uint32_t sps,
			size_t nbits, float offset_rad, uint8_t *bits)
{
	for (size_t k = 0; k < nbits; k++) {
		size_t s0 = start + k * sps;
		if (s0 + sps > freq_len) {
			bits[k] = 0;
			continue;
		}
		float sum = 0.0f;
		for (uint32_t m = 0; m < sps; m++)
			sum += freq[s0 + m] - offset_rad;
		bits[k] = sum > 0.0f ? 1 : 0;
	}
}

/* ---- fast fixed-point TX synthesizer ---- */

/* RAM copy of the 4 KB IQ LUT: the tight synthesis loop reads it once per sample;
 * keeping it in internal SRAM avoids volatile flash-cache load latency. */
static uint32_t g_gfsk_lut_ram[1024];
static bool g_gfsk_lut_ready;

int bt_gfsk_tx_init(struct bt_gfsk_tx *ctx, uint32_t sps, float h, float bt, int sign)
{
	if (!ctx || sps == 0 || sps > BT_GFSK_TX_MAX_SPS || bt <= 0.0f || h <= 0.0f)
		return -EINVAL;
	if (!g_gfsk_lut_ready) {
		memcpy(g_gfsk_lut_ram, bt_gfsk_iq_lut, sizeof(g_gfsk_lut_ram));
		g_gfsk_lut_ready = true;
	}
	memset(ctx, 0, sizeof(*ctx));
	ctx->sps = (uint16_t)sps;
	ctx->sign = (int16_t)(sign < 0 ? -1 : 1);
	/* Per-sample phase increment in turns: (h/(2*sps)) * fdev (fdev in +-1).
	 * Stored directly as phase units for a 32-bit turn accumulator. */
	const float phase_scale = (h / (2.0f * (float)sps)) * 4294967296.0f * (float)ctx->sign;

	const uint32_t span = 3;
	float g[6 * BT_GFSK_TX_MAX_SPS + 1];
	size_t glen = bt_gfsk_gauss_kernel(g, sps, bt, span);
	if (glen == 0)
		return -EINVAL;
	size_t delay = span * sps;

	/* Coefficient of symbol k+d (d=-2..2) at position m inside a symbol. */
	float C[5][BT_GFSK_TX_MAX_SPS];
	for (int d = -2; d <= 2; d++) {
		for (uint32_t m = 0; m < sps; m++) {
			float acc = 0.0f;
			for (uint32_t r = 0; r < sps; r++) {
				long gi = (long)delay + (long)m - (long)d * (long)sps - (long)r;
				if (gi >= 0 && (size_t)gi < glen)
					acc += g[gi];
			}
			C[d + 2][m] = acc;
		}
	}
	for (uint32_t pat = 0; pat < 32; pat++) {
		for (uint32_t m = 0; m < sps; m++) {
			float fdev = 0.0f;
			for (int d = -2; d <= 2; d++) {
				int bit = (int)((pat >> (d + 2)) & 1);
				fdev += (bit ? 1.0f : -1.0f) * C[d + 2][m];
			}
			int64_t iv = llrintf((double)fdev * (double)phase_scale);
			if (iv > INT32_MAX) iv = INT32_MAX;
			if (iv < INT32_MIN) iv = INT32_MIN;
			ctx->inc[pat * BT_GFSK_TX_MAX_SPS + m] = (int32_t)iv;
		}
	}
	return 0;
}

uint32_t bt_gfsk_tx_synth(const struct bt_gfsk_tx *ctx, const uint8_t *bits, size_t nbits,
			  uint32_t phase0, uint32_t *out_words)
{
	const uint32_t sps = ctx->sps;
	uint32_t phase = phase0;
	size_t pos = 0;
	for (size_t k = 0; k < nbits; k++) {
		if (k >= 2 && k + 2 < nbits) {
			uint32_t pat = ((bits[k - 2] & 1)) |
				       ((bits[k - 1] & 1) << 1) |
				       ((bits[k] & 1) << 2) |
				       ((bits[k + 1] & 1) << 3) |
				       ((bits[k + 2] & 1) << 4);
			const int32_t *incp = &ctx->inc[(size_t)pat * BT_GFSK_TX_MAX_SPS];
			uint32_t m = 0;
			for (; m + 8 <= sps; m += 8) {
				uint32_t p0 = phase + (uint32_t)incp[m + 0];
				uint32_t p1 = p0 + (uint32_t)incp[m + 1];
				uint32_t p2 = p1 + (uint32_t)incp[m + 2];
				uint32_t p3 = p2 + (uint32_t)incp[m + 3];
				uint32_t p4 = p3 + (uint32_t)incp[m + 4];
				uint32_t p5 = p4 + (uint32_t)incp[m + 5];
				uint32_t p6 = p5 + (uint32_t)incp[m + 6];
				uint32_t p7 = p6 + (uint32_t)incp[m + 7];
				out_words[pos + 0] = g_gfsk_lut_ram[p0 >> 22];
				out_words[pos + 1] = g_gfsk_lut_ram[p1 >> 22];
				out_words[pos + 2] = g_gfsk_lut_ram[p2 >> 22];
				out_words[pos + 3] = g_gfsk_lut_ram[p3 >> 22];
				out_words[pos + 4] = g_gfsk_lut_ram[p4 >> 22];
				out_words[pos + 5] = g_gfsk_lut_ram[p5 >> 22];
				out_words[pos + 6] = g_gfsk_lut_ram[p6 >> 22];
				out_words[pos + 7] = g_gfsk_lut_ram[p7 >> 22];
				phase = p7;
				pos += 8;
			}
			for (; m < sps; m++) {
				phase += (uint32_t)incp[m];
				out_words[pos++] = g_gfsk_lut_ram[phase >> 22];
			}
		} else {
			/* Edge symbols: bits outside the packet contribute zero frequency deviation,
			 * which is the average of their +1 and -1 contributions (linearity). */
			uint32_t pat = 0, miss = 0;
			for (int d = -2; d <= 2; d++) {
				long idx = (long)k + d;
				if (idx >= 0 && (size_t)idx < nbits) {
					if (bits[idx] & 1)
						pat |= 1u << (d + 2);
				} else {
					miss |= 1u << (d + 2);
				}
			}
			int32_t cnt = 1;
			for (uint32_t t = miss; t; t &= t - 1)
				cnt <<= 1;
			for (uint32_t m = 0; m < sps; m++) {
				int32_t sum = 0;
				uint32_t sub = miss;
				for (;;) {
					sum += ctx->inc[(size_t)(pat | sub) * BT_GFSK_TX_MAX_SPS + m];
					if (sub == 0)
						break;
					sub = (sub - 1) & miss;
				}
				int32_t inc = (sum + cnt / 2) / cnt;
				phase += (uint32_t)inc;
				out_words[pos++] = g_gfsk_lut_ram[phase >> 22];
			}
		}
	}
	return phase;
}
