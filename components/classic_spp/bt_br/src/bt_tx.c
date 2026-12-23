/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Bluetooth BR transmit path on esp_sdr: see bt_tx.h. */
#include "bt_br/bt_tx.h"
#include "bt_br/bt_bb.h"
#include "bt_br/bt_gfsk.h"

#include <errno.h>
#include <string.h>

#include <esp_sdr/esp_sdr.h>
#include <esp_timer.h>
#include "sdr_os.h"

#include "bt_br/bt_render.h"

static bool g_tx_ready;
static bool g_session_open;
static bool g_staged;
static uint32_t g_staged_mhz;
static size_t g_counts[3];
static size_t g_total_samples;
static uint32_t g_air_cycles;
static int g_power = 0;
static int g_sign = +1;
static volatile bool g_wd_armed;
static volatile bool g_wd_fired;
static uint64_t g_budget_start;
static esp_timer_handle_t g_wd_timer;

#if CONFIG_CLASSIC_SPP_MULTI_SLOT
/* A packet over several slots: its bits, and the carrier phase where the next unit starts. */
#define UNIT_SYMBOLS (ESP_SDR_TX_UNIT / BT_TX_SPS)
static struct {
	const uint8_t *head, *raw;
	size_t nbits;
	unsigned phase;
	bool active;
} g_long;
#endif

static void tx_watchdog_cb(void *arg)
{
	(void)arg;
	if (g_wd_armed) {
		g_wd_fired = true;
		esp_sdr_tx_force_off();
	}
}

int bt_tx_init(void)
{
	if (!g_tx_ready) init_shapes(g_sign);
	g_tx_ready = true;
	if (!g_wd_timer) {
		esp_timer_create_args_t args = {
			.callback = tx_watchdog_cb,
			.arg = NULL,
			.dispatch_method = ESP_TIMER_TASK,
			.name = "bt_tx_wd",
		};
		if (esp_timer_create(&args, &g_wd_timer) != ESP_OK) return -ENOMEM;
	}
	return 0;
}

int bt_tx_set_power(int step)
{
	if (step < 0 || step > BT_TX_MAX_POWER_STEP) return -EINVAL;
	g_power = step;
	return 0;
}

int bt_tx_get_power(void) { return g_power; }

int bt_tx_set_sign(int sign)
{
	if (sign != 1 && sign != -1) return -EINVAL;
	init_shapes(sign);
	g_sign = sign;
	return 0;
}

int bt_tx_get_sign(void) { return g_sign; }

static bool freq_allowed(uint32_t mhz)
{
	return mhz >= BT_CHANNEL_MIN_MHZ && mhz <= BT_CHANNEL_MAX_MHZ;
}

/* Preconditions for opening a TX session: fast-lock on with a short settle so the whole session
 * stays well inside the 3 ms budget. */
static bool tx_preconditions_ok(void)
{
	return esp_sdr_fastlock_is_on() && esp_sdr_retune_settle_us() <= BT_TX_MAX_SETTLE_US;
}

static int stage(const uint8_t *bits, size_t nbits, uint32_t mhz, struct bt_tx_report *rep, bool receiving)
{
	if (!g_tx_ready || !bits || !rep) return -EINVAL;
	if (g_session_open) return -EBUSY;
	if (!freq_allowed(mhz)) return -EINVAL;
	if (!tx_preconditions_ok()) return -EINVAL;
	if (nbits == 0 || nbits > 400) return -EINVAL;

	const size_t nwords0 = nbits * BT_TX_SPS;
	const size_t tail = ESP_SDR_SAMPLES_MIN;
	if (nwords0 < ESP_SDR_SAMPLES_MIN || nwords0 > ESP_SDR_SAMPLES_MAX) return -EINVAL;
	const uint32_t rate_hz = esp_sdr_tx_rate_hz(ESP_SDR_RATE_40MSPS);
	const uint32_t cyc_per_s = sdr_cycles_per_sec();
	if (rate_hz == 0U || cyc_per_s == 0U) return -EINVAL;
	const uint32_t cps = cyc_per_s / rate_hz;
	uint64_t samples = (uint64_t)nwords0 + 2u * tail;
	uint64_t air = samples * cps + 2u * ESP_SDR_SEAM_CYCLES;
	uint64_t air_us = (air + (cyc_per_s / 1000000ULL) - 1U) / (cyc_per_s / 1000000ULL);
	if (air_us > BT_TX_MAX_DURATION_US) return -E2BIG;

	size_t cap0 = 0, cap1 = 0, cap2 = 0;
	uint32_t *b0 = esp_sdr_tx_loop_buf(0, &cap0);
	uint32_t *b1 = esp_sdr_tx_loop_buf(1, &cap1);
	uint32_t *b2 = esp_sdr_tx_loop_buf(2, &cap2);
	if (!b0 || !b1 || !b2 || nwords0 > cap0 || tail > cap1 || tail > cap2) return -EINVAL;

	rep->t_stage_start = sdr_cycles64();
	/* CPU owns the DAC banks outside a session: make sure the dump engine has released them. */
	if (!receiving) {
		esp_sdr_tx_cpu_own();
		memset(b1, 0, tail * sizeof(uint32_t));
		memset(b2, 0, tail * sizeof(uint32_t));
	}
	render(bits, nbits, b0);
	rep->t_stage_done = sdr_cycles64();

#if CONFIG_CLASSIC_SPP_MULTI_SLOT
	g_long.active = false;
#endif
	g_counts[0] = nwords0;
	g_counts[1] = tail;
	g_counts[2] = tail;
	g_total_samples = (size_t)samples;
	g_air_cycles = (uint32_t)air;
	g_staged_mhz = mhz;
	g_staged = true;

	rep->rc_stage = 0;
	rep->rc_begin = rep->rc_fire = rep->rc_end = 0;
	rep->freq_mhz = (int)mhz;
	rep->rx_mhz = 0;
	rep->power_step = g_power;
	rep->counts[0] = (uint32_t)nwords0;
	rep->counts[1] = (uint32_t)tail;
	rep->counts[2] = (uint32_t)tail;
	rep->total_samples = g_total_samples;
	rep->air_cycles = g_air_cycles;
	rep->session_us = 0;
	rep->session_over_limit = false;
	rep->watchdog_fired = false;
	return 0;
}

int bt_tx_stage(const uint8_t *bits, size_t nbits, uint32_t mhz, struct bt_tx_report *rep)
{
	return stage(bits, nbits, mhz, rep, false);
}

int bt_tx_stage_receiving(const uint8_t *bits, size_t nbits, uint32_t mhz, struct bt_tx_report *rep)
{
	return stage(bits, nbits, mhz, rep, true);
}

#if CONFIG_CLASSIC_SPP_MULTI_SLOT

static inline unsigned long_bit(size_t i)
{
	if (i >= g_long.nbits) i = g_long.nbits - 1;
	if (i < BT_TX_HEAD_BITS) return g_long.head[i] & 1;
	i -= BT_TX_HEAD_BITS;
	return g_long.raw[i >> 3] >> (i & 7) & 1;
}

/* Symbols of unit n and one on either side. */
static void long_fill(void *arg, uint32_t *ring, size_t n)
{
	static const uint32_t silent[BT_TX_SPS] __attribute__((aligned(16)));
	static const uint32_t *symbols[UNIT_SYMBOLS + 2];
	uint32_t seam[BT_TX_SPS] __attribute__((aligned(16)));
	const size_t from = n ? n*UNIT_SYMBOLS - 1 : 0, end = (n + 1)*UNIT_SYMBOLS + 1;
	unsigned phase = g_long.phase, pat = long_bit(from ? from - 1 : 0) << 1 | long_bit(from);
	(void)arg;
	for (size_t i = from; i < end; i++) {
		if (i == end - 2) g_long.phase = phase;
		pat = ((pat << 1) & 6) | long_bit(i + 1);
		symbols[i - from] = i < g_long.nbits ? shapes[phase][pat] : silent;
		phase += (pat & 2) ? 1 : 5;
		if (phase >= 6) phase -= 6;
	}
	const uint32_t at = (from*BT_TX_SPS) & 16383;
	size_t count = end - from, room = (16384 - at)/BT_TX_SPS;
	if (room >= count) { bt_tx_copy_symbols(ring + at, symbols, count); return; }
	/* One symbol lies across the end of the ring. */
	const size_t part = 16384 - at - room*BT_TX_SPS;
	bt_tx_copy_symbols(ring + at, symbols, room);
	bt_tx_copy_symbols(seam, symbols + room, 1);
	memcpy(ring + 16384 - part, seam, part*sizeof(uint32_t));
	memcpy(ring, seam + part, (BT_TX_SPS - part)*sizeof(uint32_t));
	bt_tx_copy_symbols(ring + BT_TX_SPS - part, symbols + room + 1, count - room - 1);
}

int bt_tx_stage_long(const uint8_t *head, const uint8_t *raw, size_t bytes, uint32_t mhz, struct bt_tx_report *rep)
{
	const size_t nbits = BT_TX_HEAD_BITS + 8*bytes;
	size_t cap;
	if (!g_tx_ready || g_session_open || !freq_allowed(mhz) || !tx_preconditions_ok() ||
	    nbits <= UNIT_SYMBOLS || nbits > 2870) return -EINVAL;
	g_long.head = head;
	g_long.raw = raw;
	g_long.nbits = nbits;
	g_long.phase = 0;
	g_long.active = true;
	rep->t_stage_start = sdr_cycles64();
	long_fill(NULL, esp_sdr_tx_loop_buf(0, &cap), 0);
	rep->t_stage_done = sdr_cycles64();
	g_total_samples = (nbits + 1)*BT_TX_SPS;
	g_air_cycles = g_total_samples*6;
	g_staged_mhz = mhz;
	g_staged = true;
	rep->freq_mhz = (int)mhz;
	return 0;
}
#endif

int bt_tx_send(uint32_t target_cycle, uint32_t rx_mhz, struct bt_tx_report *rep)
{
	if (!g_tx_ready || !rep) return -EINVAL;
	if (!g_staged || g_session_open) return -EINVAL;
	if (!freq_allowed(g_staged_mhz) || !freq_allowed(rx_mhz)) return -EINVAL;
	if (!tx_preconditions_ok()) return -EINVAL;

	if (target_cycle) {
		int32_t lead = (int32_t)(target_cycle - sdr_cycles32());
		if (lead <= 0 || (uint64_t)lead + g_air_cycles + 200*sdr_us_to_cycles(1) >
		    sdr_us_to_cycles(BT_TX_MAX_DURATION_US)) return -ETIME;
	}
	int rc = esp_sdr_tx_set_gain(g_power);
	if (rc != 0) return rc;

	rep->rx_mhz = (int)rx_mhz;
	rep->power_step = g_power;
	rep->session_us = 0;
	rep->session_over_limit = false;
	rep->watchdog_fired = false;
	g_wd_fired = false;

	/* Arm the watchdog and start the 3 ms budget immediately before the TX front end can turn
	 * on (inside esp_sdr_tx_loop_begin_on -> esp_sdr_dac_begin -> esp_sdr_tx_prepare). */
	g_budget_start = sdr_cycles64();
	g_wd_armed = true;
	if (esp_timer_start_once(g_wd_timer, (uint64_t)BT_TX_MAX_DURATION_US) != ESP_OK) {
		g_wd_armed = false;
		return -EIO;
	}
	rep->t_begin_start = sdr_cycles64();
	int rc_b = esp_sdr_tx_loop_begin_on(ESP_SDR_RATE_40MSPS, g_staged_mhz);
	rep->t_begin_done = sdr_cycles64();
	rep->rc_begin = rc_b;
	g_staged = false;
	if (rc_b != 0) {
		g_wd_armed = false;
		(void)esp_timer_stop(g_wd_timer);
		uint64_t on = esp_sdr_tx_last_on_cycle(), off = esp_sdr_tx_last_off_cycle();
		if (on >= g_budget_start && off >= on) {
			const uint64_t cyc_us = sdr_cycles_per_sec() / 1000000ULL;
			rep->t_front_on = on;
			rep->t_front_off = off;
			rep->session_us = (uint32_t)((off - on + cyc_us - 1U) / cyc_us);
			rep->session_over_limit = rep->session_us > BT_TX_MAX_DURATION_US;
		}
		return rc_b;
	}

	g_session_open = true;
	uint32_t tgt = target_cycle;
	if (tgt == 0) tgt = (uint32_t)(sdr_cycles64() + 20ULL * 240ULL);
	rep->target_cycle = tgt;

	const uint64_t cyc_us = sdr_cycles_per_sec() / 1000000ULL;
	const uint64_t budget_end = g_budget_start + (uint64_t)BT_TX_MAX_DURATION_US * cyc_us;
	int rc_fire;
	if (sdr_cycles64() >= budget_end) {
		/* Budget already spent while the carrier is up: do not fire, end the session below. */
		rc_fire = -ETIME;
	} else {
		size_t counts[3] = { g_counts[0], g_counts[1], g_counts[2] };
#if CONFIG_CLASSIC_SPP_MULTI_SLOT
		if (g_long.active) rc_fire = esp_sdr_tx_fire_stream(g_total_samples, tgt, long_fill, NULL);
		else
#endif
		rc_fire = esp_sdr_tx_fire_frame(counts, tgt);
	}
	rep->t_fire_return = sdr_cycles64();
	rep->rc_fire = rc_fire;

	/* End back-to-back, always. */
	g_session_open = false;
	int rc_end = esp_sdr_tx_loop_end_on(rx_mhz);
	rep->t_end_done = sdr_cycles64();
	rep->rc_end = rc_end;
	g_wd_armed = false;
	(void)esp_timer_stop(g_wd_timer);
	rep->watchdog_fired = g_wd_fired;

	uint64_t on = esp_sdr_tx_last_on_cycle(), off = esp_sdr_tx_last_off_cycle();
	rep->t_front_on = on;
	rep->t_front_off = off;
	if (off >= on) {
		rep->session_us = (uint32_t)((off - on + cyc_us - 1U) / cyc_us);
		rep->session_over_limit = rep->session_us > BT_TX_MAX_DURATION_US;
	}
	if (rc_fire != 0) return rc_fire;
	if (rep->watchdog_fired) return -ETIME;
	if (rc_end != 0) return rc_end;
	if (rep->session_over_limit) return -ETIME;
	return 0;
}
