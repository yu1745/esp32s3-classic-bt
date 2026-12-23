/* SPDX-License-Identifier: AGPL-3.0-or-later */
#pragma once
#include "bt_br/bt_gfsk.h"
#include "bt_br/bt_gfsk_tx_lut.h"
/* At h=1/3, a complete symbol advances the unfiltered phase by +/- one
 * sixth of a turn. Filter the phase trajectory instead of the frequency:
 * a symmetric Gaussian commutes with integration up to a constant phase.
 * Truncate at one symbol (3.77 sigma), so each shape needs only 3 bits. */
static uint32_t shapes[6][8][40] __attribute__((aligned(16)));
extern void bt_tx_copy_symbols(uint32_t *dst, const uint32_t **symbols, unsigned count);

static void init_shapes(int sign)
{
	float g[81];
	bt_gfsk_gauss_kernel(g, 40, 0.5f, 1);
	for (int pat = 0; pat < 8; pat++) {
		int prev = (pat & 4) ? 1 : -1;
		int cur = (pat & 2) ? 1 : -1;
		int next = (pat & 1) ? 1 : -1;
		for (int m = 0; m < 40; m++) {
			float v = 0;
			for (int j = -40; j <= 40; j++) {
				int x = m + j + 1;
				int ramp = x < 0 ? x*prev : x <= 40 ? x*cur : 40*cur + (x-40)*next;
				v += g[j+40] * ramp;
			}
			for (int ph = 0; ph < 6; ph++) {
				int idx = (int)(0.5f + 1024.f + sign*(ph+v/40.f)*(1024.f/6.f));
				shapes[ph][pat][m] = bt_gfsk_iq_lut[idx & 1023];
			}
		}
	}
}

static void render(const uint8_t *bits, unsigned n, uint32_t *out)
{
	const uint32_t *symbols[400];
	unsigned phase = 0, pat = (bits[0]&1)*3;
	for (unsigned i = 0; i < n; i++) {
		pat = ((pat << 1) & 6) | (bits[i+1<n ? i+1 : i]&1);
		symbols[i] = shapes[phase][pat];
		phase += (pat & 2) ? 1 : 5;
		if (phase >= 6) phase -= 6;
	}
	bt_tx_copy_symbols(out, symbols, n);
}
