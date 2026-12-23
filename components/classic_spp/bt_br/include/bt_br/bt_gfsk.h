/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Bluetooth Basic Rate GFSK modem (BT=0.5, h~0.32, 1 Msym/s). Host-testable float reference. */
#ifndef BT_BR_BT_GFSK_H
#define BT_BR_BT_GFSK_H

#include <stddef.h>
#include <stdint.h>

#define BT_GFSK_SYMBOL_RATE 1000000u

/* Gaussian low-pass impulse response kernel (BT product bt), sampled at sps
 * samples/symbol and truncated at +-span symbols. Returns length 2*span*sps+1
 * (symmetric around index span*sps), normalized to unit sample sum (DC gain 1).
 * Bluetooth GFSK frequency waveform: freq[n] = sum_j g[j] * nrz[n + span*sps - j]
 * where nrz is the +-1 NRZ data at sps samples/symbol. out must hold that many floats. */
size_t bt_gfsk_gauss_kernel(float *out, uint32_t sps, float bt, uint32_t span);

/* Modulate bits (1 -> positive frequency deviation, 0 -> negative; magnitude h/2 *
 * symbol rate) into complex baseband floats at sps samples/symbol, output length
 * nbits*sps. Frequency offset freq_offset_hz is added to the carrier; initial phase
 * phase0 radians. out_i/out_q must hold nbits*sps floats each. */
void bt_gfsk_modulate(const uint8_t *bits, size_t nbits, uint32_t sps, float h, float bt,
		      float freq_offset_hz, float phase0, float *out_i, float *out_q);

/* Frequency discriminator: freq[n] = arg(x[n] * conj(x[n-1])) in radians/sample for
 * n=1..len-1, freq[0]=0. len must be >= 1. */
void bt_gfsk_discriminator(const float *i, const float *q, size_t len, float *freq);

/* Mean discriminator value over [start, start+count) — carrier offset estimate using
 * a balanced training sequence (e.g. alternating preamble bits). */
float bt_gfsk_estimate_offset(const float *freq, size_t freq_len, size_t start, size_t count);

/* Integrate-and-dump symbols: symbol k averages freq[start + k*sps .. + sps), subtracts
 * offset_rad, and slices (sum > 0 -> 1). start + nbits*sps must be <= freq_len. */
void bt_gfsk_demod_bits(const float *freq, size_t freq_len, size_t start, uint32_t sps,
			size_t nbits, float offset_rad, uint8_t *bits);

/* ---- fast fixed-point TX synthesizer (esp_sdr DAC at 40 samples/symbol) ---- */

#define BT_GFSK_TX_MAX_SPS 40

/* Precomputed tables for fast fixed-point GFSK synthesis (5-symbol phase-increment
 * table indexed by the surrounding bit pattern, plus edge coefficients). sign = +1
 * gives the spec polarity (bit 1 -> positive frequency deviation); -1 flips it. TX
 * sign is a single flag because the S3 DAC I/Q orientation has not been verified
 * on air yet (confirm at M2). */
struct bt_gfsk_tx {
	uint16_t sps;
	int16_t sign;
	/* Pre-shifted 32-bit phase increments (units of 1/2^32 turn per sample) indexed
	 * by the 5-bit pattern of surrounding symbols (bit 0 = k-2 .. bit 4 = k+2). */
	int32_t inc[32 * BT_GFSK_TX_MAX_SPS];
};

/* Build the tables for sps samples/symbol (<= 40), modulation index h, Gaussian BT,
 * and frequency-deviation sign (+1 spec, -1 flipped). Returns 0 or -EINVAL. */
int bt_gfsk_tx_init(struct bt_gfsk_tx *ctx, uint32_t sps, float h, float bt, int sign);

/* Synthesize nbits into nbits*sps packed esp_sdr TX words (I bits 9:0, Q bits 19:10);
 * 10-bit signed amplitude. phase0 is the initial phase in 32-bit turns (0..2^32-1).
 * Bits outside the packet contribute zero frequency deviation. Returns the end phase. */
uint32_t bt_gfsk_tx_synth(const struct bt_gfsk_tx *ctx, const uint8_t *bits, size_t nbits,
			  uint32_t phase0, uint32_t *out_words);

#endif
