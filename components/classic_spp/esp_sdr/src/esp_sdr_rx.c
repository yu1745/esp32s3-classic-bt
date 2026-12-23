/* Modified 2026-12-19 for ESP32-S3 Bluetooth BR radio timing. */
/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Based on ESPARGOS esp-sdr (github.com/ESPARGOS/esp-sdr), via the esp-sdr-zephyr port; rewritten and extended here.
 *
 * Receive: gain, analog low-pass, burst and decimated capture.
 */

#include <errno.h>

/* Upstream helpers, used unmodified. */
#include "rx_bandwidth.h"
#include "rx_lo.h"

#include "esp_sdr_priv.h"

/* A burst's words, past the engine's settling ones. */
#define BURST_WORDS (__esp_sdr_bank_start + DUMP_FIRST_WORD)

static int lpf_code = ESP_SDR_RX_LPF_AUTO;
static int gain_index = ESP_SDR_RX_GAIN_AUTO;
static uint32_t lpf_saved[2];

static unsigned int gain_max(void)
{
	unsigned int max = FIELD_GET(AGC_GAIN_MAX, REG_READ(AGC_FORCE_REG));

	return max <= AGC_GAIN_MAX_VALID ? max : 0U;
}

static int64_t gain_applied_ms;

static void lpf_apply(void);

static void gain_apply(void)
{
	bool manual = gain_index >= 0;
	unsigned int index = manual ? MIN((unsigned int)gain_index, gain_max())
				    : MIN(AGC_DEFAULT_INDEX, gain_max());

	/* Releasing the force (manual false) hands control back to the AGC. */
	force_rx_gain(manual, index, 0);
	gain_applied_ms = sdr_uptime_ms();
}

/* A forced gain is occasionally lost (after some thousand transmissions; the AGC then raises the noise floor
 * by up to 30 dB): re-force it at a capture when last applied more than 20 ms ago. */
#define GAIN_REFRESH_MS 20

bool esp_sdr_rx_gain_refresh_after(uint32_t ms)
{
	if (gain_index >= 0 && sdr_uptime_ms() - gain_applied_ms > (int64_t)ms) {
		gain_apply();
		return true;
	}
	return false;
}

bool esp_sdr_rx_gain_refresh(void)
{
	return esp_sdr_rx_gain_refresh_after(GAIN_REFRESH_MS);
}

static void rx_front_end(bool retune, uint32_t settle_us)
{
	if (retune) esp_sdr_tune();
	phy_stop_tx_tone(1);
	force_txon_mode(0, 0, 0);
	phy_pbus_workmode();
	phy_pbus_xpd_tx_off();
	esp_sdr_tx_off_at = sdr_cycles64();
	phy_pbus_xpd_rx_on(1);
	phy_set_rxclk_en(1);
	gain_apply();
	/* The 5/6 LO divider is selected after RX setup, as upstream. */
	regi2c_enter_critical();
	rx_lo_select(esp_sdr_lo_divided());
	regi2c_exit_critical();
	lpf_apply();
	sdr_busy_wait_us(settle_us);
}

void esp_sdr_rx_prepare(void)
{
	rx_front_end(true, esp_sdr_retune_settle_us());   /* short when fast-lock is on */
}

void esp_sdr_rx_resume(void)
{
	/* With fast-lock on, the short settle: a ~3 ms turnaround settle would make the RAR capture miss its subframe. */
	uint32_t settle = esp_sdr_fastlock_is_on() ? esp_sdr_retune_settle_us() : esp_sdr_turn_settle_us;
	rx_front_end(esp_sdr_turn_retune, settle);
}

/* The filter code is written at front-end setup and on change only (each I2C access costs tens of us). */
static bool lpf_forced;

static void lpf_apply_locked(void);

static void lpf_apply(void)
{
	regi2c_enter_critical();
	lpf_apply_locked();
	regi2c_exit_critical();
}

static void lpf_apply_locked(void)
{
	if (lpf_code < 0) {
		if (lpf_forced) {
			for (unsigned int j = 0; j < ARRAY_SIZE(lpf_saved); j++) {
				rom_chip_i2c_writeReg(BBTOP_BLOCK, BBTOP_HOST, BBTOP_LPF_REG + j,
						      lpf_saved[j]);
			}
			lpf_forced = false;
		}
		return;
	}
	for (unsigned int j = 0; j < ARRAY_SIZE(lpf_saved); j++) {
		unsigned int reg = BBTOP_LPF_REG + j;

		if (!lpf_forced) lpf_saved[j] = rom_chip_i2c_readReg(BBTOP_BLOCK, BBTOP_HOST, reg);
		rom_chip_i2c_writeReg(BBTOP_BLOCK, BBTOP_HOST, reg,
				      (lpf_saved[j] & ~BBTOP_LPF_DCAP) | (unsigned int)lpf_code);
	}
	lpf_forced = true;
}

int esp_sdr_rx_set_gain(int index)
{
	int ret;

	if (index < ESP_SDR_RX_GAIN_AUTO) return -EINVAL;
	sdr_mutex_lock(&esp_sdr_lock);
	if (index > (int)gain_max()) {
		ret = -EINVAL;
	} else {
		/* As upstream: a forced index alone can leave stale RX state. */
		gain_index = index;
		ret = esp_sdr_retune();
	}
	sdr_mutex_unlock(&esp_sdr_lock);
	return ret;
}

void esp_sdr_rx_preset_gain(int index)
{
	sdr_mutex_lock(&esp_sdr_lock);
	gain_index = index;
	sdr_mutex_unlock(&esp_sdr_lock);
}

int esp_sdr_rx_set_lpf(int code)
{
	if (code < ESP_SDR_RX_LPF_AUTO || code > ESP_SDR_RX_LPF_MAX) return -EINVAL;
	sdr_mutex_lock(&esp_sdr_lock);
	lpf_code = code;
	if (esp_sdr_ready) lpf_apply();
	sdr_mutex_unlock(&esp_sdr_lock);
	return 0;
}

uint32_t esp_sdr_rx_rate_hz(enum esp_sdr_rate rate)
{
	switch (rate) {
	case ESP_SDR_RATE_80MSPS:
		return 80000000U;
	case ESP_SDR_RATE_40MSPS:
		return 40000000U;
	case ESP_SDR_RATE_16MSPS:
		return 16000000U;
	default:
		return 0U;
	}
}

static uint32_t rate_bits(enum esp_sdr_rate rate)
{
	switch (rate) {
	case ESP_SDR_RATE_40MSPS:
		return DUMP_CTRL_40MSPS;
	case ESP_SDR_RATE_16MSPS:
		return DUMP_CTRL_16MSPS;
	default:
		return 0U;
	}
}

IRAM_ATTR uint32_t esp_sdr_dump_arm(uint32_t usage)
{
	uint32_t saved = DUMP_USAGE_READ();

	REG_WRITE(DUMP_CTRL_REG, 0);
	REG_WRITE(DUMP_CONFIG_REG, DUMP_CONFIG_IQ);
	DUMP_USAGE_WRITE((saved & ~DUMP_USAGE_M) | usage);
	return saved;
}

void esp_sdr_dump_disarm(uint32_t saved)
{
	REG_WRITE(DUMP_CTRL_REG, 0);
	DUMP_USAGE_WRITE(saved);
}

/* One capture into the bank; caller holds esp_sdr_lock. t0: cycle count at arming. */

static uint64_t wait_for_capture(uint64_t at_cycle)
{
	uint64_t now;
	do {
		now = sdr_cycles64();
	} while (now < at_cycle);
	return now;
}

IRAM_ATTR __attribute__((noinline))
static int capture_locked(enum esp_sdr_rate rate, size_t count, volatile uint32_t *words,
			  uint32_t usage, uint64_t at_cycle, uint64_t *t0, sdr_irq_state_t *key,
			  void (*work)(void *), void *arg)
{
	uint32_t saved, ctrl, start, elapsed;
	bool done;

	/* The engine fills the bank in order: a sentinel left in the first or last word means a short capture. */
	words[0] = SENTINEL;
	words[count - 1] = SENTINEL;

	/* Reapplying forced gain can use the entire lead of a short LTE capture. */
	(void)esp_sdr_rx_gain_refresh();
	(void)wait_for_capture(at_cycle);
	saved = esp_sdr_dump_arm(usage);

	ctrl = DUMP_CTRL_RUN | rate_bits(rate) | FIELD_PREP(DUMP_CTRL_COUNT, count);
	REG_WRITE(DUMP_CTRL_REG, ctrl);
	/* t0 just before the trigger, as the callers read it. */
	*t0 = sdr_cycles64();
	start = (uint32_t)*t0;
	REG_WRITE(DUMP_CTRL_REG, ctrl | DUMP_CTRL_TRIGGER);
	REG_WRITE(DUMP_CTRL_REG, ctrl);
	/* The engine fills the bank by itself: only the trigger needs masked interrupts. */
	sdr_irq_restore(*key);
	if (work != NULL) work(arg);
	sdr_sleep_until(start + count * (sdr_cycles_per_sec() / esp_sdr_rx_rate_hz(rate)));
	*key = sdr_irq_mask();
	do {
		done = (REG_READ(DUMP_CTRL_REG) & DUMP_CTRL_DONE) != 0U;
		elapsed = sdr_cycles_to_us(sdr_cycles32() - start);
	} while (!done && elapsed < DUMP_TIMEOUT_US);

	esp_sdr_dump_disarm(saved);

	if (!done) return -ETIMEDOUT;
	if (words[0] == SENTINEL || words[count - 1] == SENTINEL) return -ETIMEDOUT;
	return 0;
}

/* Timed capture: spin with interrupts locked until at_cycle, then trigger; *t0_out just before the trigger.
 * A past at_cycle captures at once; -EINVAL if further than max_wait_us. */
static int capture_bank_at(bool alternate, enum esp_sdr_rate rate, size_t count, struct esp_sdr_rx_burst *burst,
			  uint64_t at_cycle, uint32_t max_wait_us, uint64_t *t0_out,
			  void (*work)(void *), void *arg)
{
	uint32_t usage;
	uint64_t t0, now;
	unsigned int key;
	int ret;

	if (esp_sdr_rx_rate_hz(rate) == 0U || count < ESP_SDR_SAMPLES_MIN ||
	    count > ESP_SDR_SAMPLES_MAX || esp_sdr_bank_usage(&usage) != 0) {
		return -EINVAL;
	}
	uint32_t *bank = alternate ? __esp_sdr_bank1_start : __esp_sdr_bank_start;
	if (alternate) usage = BIT(1) << DUMP_USAGE_S;
	now = sdr_cycles64();
	if (at_cycle > now &&
	    at_cycle - now > (uint64_t)max_wait_us * (sdr_cycles_per_sec() / 1000000U)) {
		return -EINVAL;
	}
	sdr_mutex_lock(&esp_sdr_lock);
	if (!esp_sdr_ready) {
		sdr_mutex_unlock(&esp_sdr_lock);
		return -EAGAIN;
	}
	if (at_cycle > now) sdr_sleep_until((uint32_t)at_cycle - sdr_us_to_cycles(5));
	key = sdr_irq_mask();
	ret = capture_locked(rate, count, bank, usage, at_cycle, &t0, &key, work, arg);
	sdr_irq_restore(key);
	if (ret == 0) {
		burst->words = bank + DUMP_FIRST_WORD;
		burst->count = count;
		if (t0_out != NULL) *t0_out = t0;
	}
	sdr_mutex_unlock(&esp_sdr_lock);
	return ret;
}

int esp_sdr_rx_capture_at(enum esp_sdr_rate rate, size_t count, struct esp_sdr_rx_burst *burst,
			  uint64_t at_cycle, uint32_t max_wait_us, uint64_t *t0_out)
{
	return capture_bank_at(false, rate, count, burst, at_cycle, max_wait_us, t0_out, NULL, NULL);
}

int esp_sdr_rx_capture_dac1_at(enum esp_sdr_rate rate, size_t count, struct esp_sdr_rx_burst *burst,
			  uint64_t at_cycle, uint32_t max_wait_us, uint64_t *t0_out)
{
	return capture_bank_at(true, rate, count, burst, at_cycle, max_wait_us, t0_out, NULL, NULL);
}

int esp_sdr_rx_capture_dac1_work(enum esp_sdr_rate rate, size_t count, struct esp_sdr_rx_burst *burst,
				 uint64_t at_cycle, uint32_t max_wait_us, uint64_t *t0_out,
				 void (*work)(void *), void *arg)
{
	return capture_bank_at(true, rate, count, burst, at_cycle, max_wait_us, t0_out, work, arg);
}

#define DUMP_WRITE_INDEX_REG 0x60033d60U
#define RING_MASK  16383U

/* Two banks take turns: the engine fills one as a ring while the callback reads the other. The write index runs a
 * few samples ahead of the memory, so the first sample in a new bank is known only from the sentinels it
 * replaced. The samples around a switch are picked from both banks once the new one is readable. */
#define SEAM_BEFORE 16U
#define SEAM_AFTER  48U
#define SEAM_WORDS  (SEAM_BEFORE + SEAM_AFTER)
#define INDEX_AHEAD 16U

IRAM_ATTR int esp_sdr_rx_stream(bool share_tx, size_t first, size_t chunk, uint64_t at_cycle, uint64_t *t0,
				void (*work)(void *), esp_sdr_rx_stream_fn_t fn, void *arg)
{
#if CONFIG_CLASSIC_SPP_MULTI_SLOT
	uint32_t *const bank[2] = { __esp_sdr_bank1_start, share_tx ? __esp_sdr_bank_start : __esp_sdr_bank0_start };
#else
	uint32_t *const bank[2] = { __esp_sdr_bank1_start, __esp_sdr_bank_start };
	if (!share_tx) return -EINVAL;
#endif
	const uint32_t select[2] = { BIT(1) << DUMP_USAGE_S, (share_tx ? BIT(2) : BIT(0)) << DUMP_USAGE_S };
	const uint32_t ctrl = DUMP_CTRL_CIRCULAR | DUMP_CTRL_16MSPS;
	uint32_t saved, begin, seen = 0, done = 0, total = 2U * RING_MASK, next = first, index = 0;
	static uint32_t seam[SEAM_WORDS] __attribute__((aligned(16)));
	unsigned int cur = 0;
	bool seamed = false;
	int ret = 0;

	sdr_mutex_lock(&esp_sdr_lock);
	(void)esp_sdr_rx_gain_refresh();
	saved = DUMP_USAGE_READ();
	if (at_cycle > sdr_cycles64()) sdr_sleep_until((uint32_t)at_cycle);
	sdr_irq_state_t key = sdr_irq_mask();
	(void)wait_for_capture(at_cycle);
	REG_WRITE(DUMP_CTRL_REG, 0);
	REG_WRITE(DUMP_CONFIG_REG, DUMP_CONFIG_IQ);
	REG_WRITE(DUMP_CTRL_REG, ctrl);
	DUMP_USAGE_WRITE((saved & ~DUMP_USAGE_M) | select[0]);
	*t0 = sdr_cycles64();
	REG_WRITE(DUMP_CTRL_REG, ctrl | DUMP_CTRL_RUN);
	begin = sdr_cycles32();
	sdr_irq_restore(key);
	if (work != NULL) work(arg);
	for (;;) {
		const bool end = next + SEAM_AFTER >= total;
		uint32_t want = end ? total + INDEX_AHEAD : (next + 15U) & ~15U;
		uint32_t *const ahead = bank[cur ^ 1U];

		if (!end) for (uint32_t j = 0; j < SEAM_WORDS; j++) ahead[(want - SEAM_BEFORE + j) & RING_MASK] = SENTINEL;
		sdr_sleep_until(begin + want * 15U);
		for (;;) {
			key = sdr_irq_mask();
			const uint32_t now = REG_READ(DUMP_WRITE_INDEX_REG) & RING_MASK;
			seen += (now - index) & RING_MASK;
			index = now;
			if (seen >= want && (end || seen < want + SEAM_AFTER/2U)) break;
			sdr_irq_restore(key);
			if (seen >= want) {
				/* An interrupt or the callback took longer: aim ahead again. */
				want = (seen + 64U) & ~15U;
				for (uint32_t j = 0; j < SEAM_WORDS; j++) ahead[(want - SEAM_BEFORE + j) & RING_MASK] = SENTINEL;
			}
			if (sdr_cycles32() - begin > sdr_us_to_cycles(6000)) { ret = -ETIMEDOUT; goto out; }
		}
		if (end) {
			REG_WRITE(DUMP_CTRL_REG, 0);
			DUMP_USAGE_WRITE(saved & ~DUMP_USAGE_M);
		} else {
			DUMP_USAGE_WRITE((saved & ~DUMP_USAGE_M) | select[cur ^ 1U]);
		}
		sdr_irq_restore(key);
		if (seamed) {
			for (uint32_t j = 0; j < SEAM_WORDS; j++) {
				const uint32_t w = bank[cur][(done + j) & RING_MASK];
				if (w != SENTINEL) seam[j] = w;
			}
			total = fn(arg, seam, done, SEAM_WORDS);
			done += SEAM_WORDS;
		}
		/* Contiguous runs only: split at the end of the ring. */
		const uint32_t stop = end ? total : want - SEAM_BEFORE;
		while (done < stop) {
			const uint32_t at = done & RING_MASK;
			const uint32_t n = MIN(stop - done, RING_MASK + 1U - at);
			total = fn(arg, bank[cur] + at, done, n);
			done += n;
		}
		if (end || total <= done) break;
		for (uint32_t j = 0; j < SEAM_WORDS; j++) seam[j] = bank[cur][(done + j) & RING_MASK];
		seamed = true;
		cur ^= 1U;
		/* Fewer, longer runs until the end is near: what follows the last sample is urgent. */
		next = done + (total - done > 4U * chunk ? 3U * chunk : chunk);
	}
out:
	REG_WRITE(DUMP_CTRL_REG, 0);
	DUMP_USAGE_WRITE(saved & ~DUMP_USAGE_M);
	sdr_mutex_unlock(&esp_sdr_lock);
	return ret;
}
uint32_t *esp_sdr_rx_burst_words(void)
{
	return (uint32_t *)BURST_WORDS;
}

/* TX baseband low-pass codes, inferred from the vendor PHY: 0x67 regs 0x0c/0x0d and 0x0e/0x0f. */
#define BBTOP_TX_LPF_A 0x0cU
#define BBTOP_TX_LPF_B 0x0eU

static int tx_lpf[2] = {ESP_SDR_RX_LPF_AUTO, ESP_SDR_RX_LPF_AUTO};
static uint32_t tx_lpf_saved[2][2];
static bool tx_lpf_forced[2];

/* Written once and kept: no retune rewrites these registers. */
static void tx_lpf_apply_locked(void);

static void tx_lpf_apply(void)
{
	regi2c_enter_critical();
	tx_lpf_apply_locked();
	regi2c_exit_critical();
}

static void tx_lpf_apply_locked(void)
{
	static const unsigned int base[2] = {BBTOP_TX_LPF_A, BBTOP_TX_LPF_B};

	for (unsigned int p = 0; p < 2; p++) {
		for (unsigned int j = 0; j < 2; j++) {
			unsigned int reg = base[p] + j;

			if (tx_lpf[p] < 0) {
				if (tx_lpf_forced[p]) {
					rom_chip_i2c_writeReg(BBTOP_BLOCK, BBTOP_HOST, reg,
							      tx_lpf_saved[p][j]);
				}
				continue;
			}
			if (!tx_lpf_forced[p]) tx_lpf_saved[p][j] = rom_chip_i2c_readReg(BBTOP_BLOCK, BBTOP_HOST, reg);
			rom_chip_i2c_writeReg(BBTOP_BLOCK, BBTOP_HOST, reg,
					      (tx_lpf_saved[p][j] & ~BBTOP_LPF_DCAP) |
						      (unsigned int)tx_lpf[p]);
		}
		tx_lpf_forced[p] = tx_lpf[p] >= 0;
	}
}

int esp_sdr_tx_set_lpf(int code_a, int code_b)
{
	if (code_a < ESP_SDR_RX_LPF_AUTO || code_a > ESP_SDR_RX_LPF_MAX ||
	    code_b < ESP_SDR_RX_LPF_AUTO || code_b > ESP_SDR_RX_LPF_MAX) {
		return -EINVAL;
	}
	sdr_mutex_lock(&esp_sdr_lock);
	tx_lpf[0] = code_a;
	tx_lpf[1] = code_b;
	if (esp_sdr_ready) tx_lpf_apply();
	sdr_mutex_unlock(&esp_sdr_lock);
	return 0;
}
