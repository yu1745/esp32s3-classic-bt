/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Host unit tests for the Bluetooth BR GFSK modem (bt_gfsk.c). */
#include "bt_br/bt_gfsk.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static int g_fail;
#define CHECK(cond, ...) do { \
	if (!(cond)) { \
		printf("FAIL %s:%d: ", __FILE__, __LINE__); \
		printf(__VA_ARGS__); \
		printf("\n"); \
		g_fail++; \
	} \
} while (0)

static uint32_t g_rng = 0xC0FFEE11u;
static uint32_t rng32(void)
{
	uint32_t x = g_rng;
	x ^= x << 13;
	x ^= x >> 17;
	x ^= x << 5;
	g_rng = x;
	return x;
}
static float rng_uniform(void)
{
	return (float)(rng32() >> 8) / (float)(1u << 24);
}
static float rng_gauss(void)
{
	/* Box-Muller */
	float u1 = rng_uniform();
	if (u1 < 1e-7f)
		u1 = 1e-7f;
	float u2 = rng_uniform();
	return sqrtf(-2.0f * logf(u1)) * cosf(2.0f * (float)M_PI * u2);
}

static void test_pulse_shape(void)
{
	uint32_t sps = 16;
	float p[7 * 64 + 64];
	size_t n = bt_gfsk_gauss_kernel(p, sps, 0.5f, 3);
	CHECK(n == 6 * sps + 1, "pulse length %zu", n);
	double sum = 0.0;
	for (size_t i = 0; i < n; i++)
		sum += p[i];
	CHECK(fabs(sum - 1.0) < 1e-5, "pulse sum %f", sum);
	/* symmetry around center */
	for (size_t i = 0; i < n; i++) {
		float d = fabsf(p[i] - p[n - 1 - i]);
		CHECK(d < 1e-6f, "pulse symmetry at %zu diff %g", i, d);
	}
	/* Gaussian BT=0.5: |H(f)| at f=BT/T = 0.5/T should be 1/sqrt(2). H in units of
	 * cycles per symbol. */
	size_t center = (n - 1) / 2;
	for (int which = 0; which < 2; which++) {
		double f = which == 0 ? 0.5 : 0.25; /* cycles per symbol */
		double re = 0, im = 0;
		for (size_t i = 0; i < n; i++) {
			double t = ((double)i - (double)center) / (double)sps;
			re += p[i] * cos(2.0 * M_PI * f * t);
			im += p[i] * sin(2.0 * M_PI * f * t);
		}
		double mag = sqrt(re * re + im * im);
		double exp_mag = which == 0 ? 1.0 / sqrt(2.0) : exp(-0.5 * log(2.0) * 0.25);
		CHECK(fabs(mag - exp_mag) < 0.01, "pulse |H(%g/T)|=%f exp %f", f, mag, exp_mag);
	}
}

static int run_loopback(const uint8_t *data_bits, size_t ndata, uint32_t sps, float h, float bt,
			float offset_hz, float snr_db, int ntrials, float *ber_out)
{
	uint8_t train[16];
	for (int i = 0; i < 16; i++)
		train[i] = i & 1;
	size_t nbits = 16 + ndata;
	uint8_t *bits = malloc(nbits);
	uint8_t *dec = malloc(nbits);
	float *i_buf = malloc(nbits * sps * sizeof(float));
	float *q_buf = malloc(nbits * sps * sizeof(float));
	float *freq = malloc(nbits * sps * sizeof(float));
	float *i_noi = malloc(nbits * sps * sizeof(float));
	float *q_noi = malloc(nbits * sps * sizeof(float));
	memcpy(bits, train, 16);
	memcpy(bits + 16, data_bits, ndata);
	float noise_std = snr_db > 50.0f ? 0.0f : sqrtf(powf(10.0f, -snr_db / 10.0f) * 0.5f);
	size_t errors_total = 0;
	for (int trial = 0; trial < ntrials; trial++) {
		float phase0 = rng_uniform() * 2.0f * (float)M_PI;
		bt_gfsk_modulate(bits, nbits, sps, h, bt, offset_hz, phase0, i_buf, q_buf);
		size_t total = nbits * sps;
		if (noise_std > 0.0f) {
			for (size_t s = 0; s < total; s++) {
				i_noi[s] = i_buf[s] + noise_std * rng_gauss();
				q_noi[s] = q_buf[s] + noise_std * rng_gauss();
			}
		} else {
			memcpy(i_noi, i_buf, total * sizeof(float));
			memcpy(q_noi, q_buf, total * sizeof(float));
		}
		bt_gfsk_discriminator(i_noi, q_noi, total, freq);
		/* estimate carrier offset over the balanced alternating training bits */
		float off = bt_gfsk_estimate_offset(freq, total, 0, 16 * sps);
		bt_gfsk_demod_bits(freq, total, 0, sps, nbits, off, dec);
		for (size_t k = 0; k < ndata; k++)
			if (dec[16 + k] != data_bits[k])
				errors_total++;
	}
	if (ber_out)
		*ber_out = (float)errors_total / (float)(ndata * ntrials);
	free(bits);
	free(dec);
	free(i_buf);
	free(q_buf);
	free(freq);
	free(i_noi);
	free(q_noi);
	return (int)errors_total;
}

static void test_gfsk_loopback(void)
{
	const size_t ndata = 512;
	uint8_t data[512];
	for (size_t i = 0; i < ndata; i++)
		data[i] = rng32() & 1;

	struct { const char *name; uint32_t sps; float h; float bt; float off_hz; float snr_db; } cases[] = {
		{ "16sps h0.32 no offset 22dB", 16, 0.32f, 0.5f, 0.0f, 22.0f },
		{ "16sps h0.32 +100kHz 22dB", 16, 0.32f, 0.5f, 100e3f, 22.0f },
		{ "16sps h0.32 -100kHz 22dB", 16, 0.32f, 0.5f, -100e3f, 22.0f },
		{ "16sps h0.28 +80kHz 22dB", 16, 0.28f, 0.5f, 80e3f, 22.0f },
		{ "16sps h0.35 -120kHz 22dB", 16, 0.35f, 0.5f, -120e3f, 22.0f },
		{ "40sps h0.32 +150kHz 22dB", 40, 0.32f, 0.5f, 150e3f, 22.0f },
		{ "16sps h0.32 +60kHz 16dB", 16, 0.32f, 0.5f, 60e3f, 16.0f },
	};
	for (size_t c = 0; c < sizeof(cases) / sizeof(cases[0]); c++) {
		float ber = 1.0f;
		int err = run_loopback(data, ndata, cases[c].sps, cases[c].h, cases[c].bt,
				       cases[c].off_hz, cases[c].snr_db, 3, &ber);
		printf("  %-32s errors=%d ber=%.5f\n", cases[c].name, err, ber);
		CHECK(err == 0, "loopback %s: %d errors ber %.4f", cases[c].name, err, ber);
	}

	/* Long run of identical bits: offset must be estimated from the training bits,
	 * not the payload mean. */
	uint8_t runbits[256];
	for (int i = 0; i < 64; i++)
		runbits[i] = 1;
	for (int i = 64; i < 256; i++)
		runbits[i] = rng32() & 1;
	float ber = 1.0f;
	int err = run_loopback(runbits, 256, 16, 0.32f, 0.5f, 75e3f, 22.0f, 2, &ber);
	printf("  %-32s errors=%d ber=%.5f\n", "run of 64 ones +75kHz", err, ber);
	CHECK(err == 0, "run-of-ones loopback %d errors", err);

	/* Low-SNR sanity: BER must be finite and clearly below 0.5. */
	ber = 0.0f;
	err = run_loopback(data, ndata, 16, 0.32f, 0.5f, 0.0f, 10.0f, 2, &ber);
	printf("  %-32s errors=%d ber=%.4f\n", "16sps h0.32 10dB (noisy)", err, ber);
	CHECK(ber < 0.05f, "low-SNR BER too high: %.4f", ber);
}

static void test_polarity_and_offset(void)
{
	/* bit 1 must produce positive frequency deviation, bit 0 negative */
	uint8_t bits[16];
	for (int i = 0; i < 16; i++)
		bits[i] = (i < 8) ? 1 : 0;
	uint32_t sps = 16;
	size_t total = 16 * sps;
	float i_buf[16 * 16], q_buf[16 * 16], freq[16 * 16];
	bt_gfsk_modulate(bits, 16, sps, 0.32f, 0.5f, 50e3f, 0.3f, i_buf, q_buf);
	bt_gfsk_discriminator(i_buf, q_buf, total, freq);
	/* average away DC offset by comparing first and second halves */
	double m1 = 0, m0 = 0;
	for (int k = 0; k < 8; k++)
		for (uint32_t m = 0; m < sps; m++)
			m1 += freq[k * sps + m];
	for (int k = 8; k < 16; k++)
		for (uint32_t m = 0; m < sps; m++)
			m0 += freq[k * sps + m];
	m1 /= 8 * sps;
	m0 /= 8 * sps;
	float expected_dev = 2.0 * M_PI * (0.32 * 0.5 * 1e6) / (sps * 1e6);
	float expected_off = 2.0 * M_PI * 50e3 / (sps * 1e6);
	printf("  m1=%.5f m0=%.5f expected dev=%.5f off=%.5f\n", m1, m0, expected_dev, expected_off);
	CHECK(m1 - m0 > 1.5 * expected_dev, "pole polarity m1=%f m0=%f", m1, m0);
	CHECK(fabs((m1 + m0) * 0.5 - expected_off) < 0.2f * expected_dev, "offset mean");
}

static int16_t sign10(uint32_t v)
{
	return (int16_t)((int32_t)(v << 22) >> 22);
}

static void test_fast_tx(void)
{
	enum { NB = 128, SPS = 16 };
	uint8_t bits[NB];
	for (int i = 0; i < 16; i++)
		bits[i] = i & 1;
	for (int i = 16; i < NB; i++)
		bits[i] = rng32() & 1;
	static struct bt_gfsk_tx ctx;
	static uint32_t words[NB * SPS];
	static float fi[NB * SPS], fq[NB * SPS], freq[NB * SPS];
	int rc = bt_gfsk_tx_init(&ctx, SPS, 0.32f, 0.5f, +1);
	CHECK(rc == 0, "tx_init rc=%d", rc);
	bt_gfsk_tx_synth(&ctx, bits, NB, 0x12345678u, words);
	for (int n = 0; n < NB * SPS; n++) {
		int16_t i10 = sign10(words[n] & 0x3FF);
		int16_t q10 = sign10((words[n] >> 10) & 0x3FF);
		fi[n] = (float)i10 / 480.0f;
		fq[n] = (float)q10 / 480.0f;
		CHECK(i10 >= -512 && i10 <= 511 && q10 >= -512 && q10 <= 511, "iq range");
	}
	bt_gfsk_discriminator(fi, fq, NB * SPS, freq);
	float off = bt_gfsk_estimate_offset(freq, NB * SPS, 0, 16 * SPS);
	uint8_t dec[NB];
	bt_gfsk_demod_bits(freq, NB * SPS, 0, SPS, NB, off, dec);
	int err = 0;
	for (int k = 16; k < NB; k++)
		if (dec[k] != bits[k]) {
			err++;
			if (err < 5)
				printf("  fast_tx mismatch bit %d got %d exp %d\n", k, dec[k], bits[k]);
		}
	printf("  fast_tx sign=+1 data errors=%d\n", err);
	CHECK(err == 0, "fast tx synth errors=%d", err);

	/* Sign flag: -1 must invert frequency deviation -> complement bits at slicer. */
	rc = bt_gfsk_tx_init(&ctx, SPS, 0.32f, 0.5f, -1);
	CHECK(rc == 0, "tx_init sign=-1 rc=%d", rc);
	bt_gfsk_tx_synth(&ctx, bits, NB, 0, words);
	for (int n = 0; n < NB * SPS; n++) {
		fi[n] = (float)sign10(words[n] & 0x3FF) / 480.0f;
		fq[n] = (float)sign10((words[n] >> 10) & 0x3FF) / 480.0f;
	}
	bt_gfsk_discriminator(fi, fq, NB * SPS, freq);
	off = bt_gfsk_estimate_offset(freq, NB * SPS, 0, 16 * SPS);
	bt_gfsk_demod_bits(freq, NB * SPS, 0, SPS, NB, off, dec);
	int inv_err = 0;
	for (int k = 16; k < NB; k++)
		if (dec[k] == bits[k])
			inv_err++;
	printf("  fast_tx sign=-1 complement mismatches=%d\n", inv_err);
	CHECK(inv_err == 0, "fast tx sign=-1 errors=%d", inv_err);
}

int main(void)
{
	test_pulse_shape();
	test_polarity_and_offset();
	test_gfsk_loopback();
	test_fast_tx();
	if (g_fail) {
		printf("%d FAILURES\n", g_fail);
		return 1;
	}
	printf("all bt_gfsk host tests passed\n");
	return 0;
}
