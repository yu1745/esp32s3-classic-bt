/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* radio.h on the ESP32-S3: esp_sdr and bt_tx. */
#include "radio.h"

#include <errno.h>
#include <string.h>

#include "bt_br/bt_tx.h"
#include "esp_sdr/esp_sdr.h"
#include "sdr_os.h"

#define RATE ESP_SDR_RATE_16MSPS

static struct bt_tx_report report;
static uint32_t *tail;


int radio_init(unsigned power)
{
	size_t cap;
	int rc;
	sdr_os_init();
	rc = esp_sdr_init();
	if (!rc) rc = esp_sdr_rx_set_lpf(0);
	if (!rc) rc = esp_sdr_rx_set_gain(26);
	if (!rc) rc = bt_tx_init();
	if (!rc) rc = bt_tx_set_power(power);
	if (rc) return rc;
	tail = esp_sdr_tx_loop_buf(1, &cap);
	esp_sdr_fastlock_enable(1);
	esp_sdr_fastlock_set_settle(18);
	for (unsigned mhz = 2402; mhz <= 2480 && !rc; mhz++) rc = esp_sdr_set_freq(mhz);
	return rc;
}

int radio_tune(unsigned mhz) { return esp_sdr_get_freq() == mhz ? 0 : esp_sdr_set_freq(mhz); }

void radio_gain(int gain) { esp_sdr_rx_preset_gain(gain); }

int radio_capture(size_t samples, uint64_t at, const uint32_t **words, uint64_t *t0, void (*work)(void *), void *arg)
{
	struct esp_sdr_rx_burst b;
	const int rc = esp_sdr_rx_capture_dac1_work(RATE, samples, &b, at, 20000, t0, work, arg);
	if (!rc) *words = b.words;
	return rc;
}

int radio_stream(bool keep_tx, size_t first, uint64_t at, uint64_t *t0, void (*work)(void *), radio_stream_fn_t fn,
		 void *arg)
{
	return esp_sdr_rx_stream(keep_tx, first, 1024, at, t0, work, fn, arg);
}

int radio_stage(const uint8_t *bits, size_t n, unsigned mhz)
{
	return bt_tx_stage_receiving(bits, n, mhz, &report);
}

int radio_stage_long(const uint8_t *head, const uint8_t *raw, size_t bytes, unsigned mhz)
{
#if CONFIG_CLASSIC_SPP_MULTI_SLOT
	return bt_tx_stage_long(head, raw, bytes, mhz, &report);
#else
	return -EINVAL;
#endif
}

int radio_send(uint64_t target, unsigned next)
{
	/* Captures use the bank of the silent tail. */
	memset(tail, 0, ESP_SDR_SAMPLES_MIN*sizeof(*tail));
	/* The transmitter stays open for 3 ms at most: do not open it early. */
	sdr_sleep_until((uint32_t)target - RADIO_EARLY_US*US);
	while (sdr_cycles64() + RADIO_EARLY_US*US < target) {
	}
	report.watchdog_fired = report.session_over_limit = false;
	const int rc = bt_tx_send((uint32_t)target, next, &report);
	if (report.watchdog_fired || report.session_over_limit) return -EIO;
	return rc ? -ETIME : 0;
}

uint64_t radio_now(void) { return sdr_cycles64(); }

void radio_sleep_until(uint32_t cycle) { sdr_sleep_until(cycle); }
int radio_sleep_enable(void) { return sdr_sleep_enable(); }
void radio_sleep_disable(void) { sdr_sleep_disable(); }
