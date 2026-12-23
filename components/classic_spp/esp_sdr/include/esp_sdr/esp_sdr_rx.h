/* Modified 2026-12-19 for ESP32-S3 Bluetooth BR radio timing. */
/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Based on ESPARGOS esp-sdr (github.com/ESPARGOS/esp-sdr), via the esp-sdr-zephyr port; rewritten and extended here. */

/* ESP-SDR receive: gain, low-pass, burst and decimated capture of raw baseband I/Q (undocumented debug path). */

#ifndef ESP_SDR_ESP_SDR_RX_H_
#define ESP_SDR_ESP_SDR_RX_H_

#include <stddef.h>
#include <stdint.h>

#include <esp_sdr/esp_sdr.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Gain index that selects the hardware AGC. */
#define ESP_SDR_RX_GAIN_AUTO (-1)

/** Low-pass filter code that restores the PHY-calibrated setting. */
#define ESP_SDR_RX_LPF_AUTO (-1)
/** Largest raw low-pass filter capacitor code (six bits). */
#define ESP_SDR_RX_LPF_MAX 63

/** Result of one burst capture. */
struct esp_sdr_rx_burst {
	/** Raw words, Q in bits 9:0 and I in bits 19:10 (signed). Valid until the next capture. */
	uint32_t *words;
	/** Number of complex samples. */
	size_t count;
};

/** Hardware AGC (ESP_SDR_RX_GAIN_AUTO) or a fixed gain table index (not dB). 0, -EINVAL, -EAGAIN. */
int esp_sdr_rx_set_gain(int index);

/** Fixed gain index that takes effect at the next tune, without retuning now. */
void esp_sdr_rx_preset_gain(int index);

/** Raw low-pass capacitor code 0 (widest) to ESP_SDR_RX_LPF_MAX, or ESP_SDR_RX_LPF_AUTO. 0 or -EINVAL. */
int esp_sdr_rx_set_lpf(int code);

/** @return Start of the burst words (the last capture's, until the next capture). */
uint32_t *esp_sdr_rx_burst_words(void);

/** Capture when the cycle counter reaches @p at_cycle, interrupts locked while waiting (<= @p max_wait_us) and
 * capturing; @p t0_out: cycle count just before the trigger (may be NULL). */
int esp_sdr_rx_capture_at(enum esp_sdr_rate rate, size_t count, struct esp_sdr_rx_burst *burst,
			  uint64_t at_cycle, uint32_t max_wait_us, uint64_t *t0_out);

/** As above, but destroys DAC bank 1 instead of the primary bank. Restore
 * any required DAC tail in that bank before starting a TX session. */
int esp_sdr_rx_capture_dac1_at(enum esp_sdr_rate rate, size_t count, struct esp_sdr_rx_burst *burst,
			  uint64_t at_cycle, uint32_t max_wait_us, uint64_t *t0_out);

/** As above, and calls @p work(@p arg) while the engine captures, with interrupts enabled. It may use any
 * memory but DAC bank 1. If it runs longer than the capture, the call returns that much later. */
int esp_sdr_rx_capture_dac1_work(enum esp_sdr_rate rate, size_t count, struct esp_sdr_rx_burst *burst,
				 uint64_t at_cycle, uint32_t max_wait_us, uint64_t *t0_out,
				 void (*work)(void *), void *arg);

/** Samples @p from .. @p from + @p count of a stream, in order and without gaps. Returns the number of samples
 * wanted in all: the stream ends there, or at once if they are all delivered. */
typedef size_t (*esp_sdr_rx_stream_fn_t)(void *arg, const uint32_t *words, size_t from, size_t count);

/** Capture at 16 MS/s from @p at_cycle for as long as @p fn wants and hand over the samples meanwhile, after
 * @p first and then about every @p chunk. A callback must return within 900 us. The two
 * banks used are DAC bank 1 and, from sample @p first on, the third bank of CONFIG_CLASSIC_SPP_MULTI_SLOT or
 * with @p share_tx DAC bank 0: a staged packet of up to @p first words survives a stream of up to 16384 samples.
 * @p work runs once at the start. 0, -EINVAL or -ETIMEDOUT. */
int esp_sdr_rx_stream(bool share_tx, size_t first, size_t chunk, uint64_t at_cycle, uint64_t *t0,
		      void (*work)(void *), esp_sdr_rx_stream_fn_t fn, void *arg);

/** @return Capture sample rate in Hz, or 0 for an unknown rate. */
uint32_t esp_sdr_rx_rate_hz(enum esp_sdr_rate rate);

/* Receive words carry Q in the low field (checked against a known carrier); transmit words the other way round. */

/** @return In-phase component of a raw receive word, -512 to 511. */
static inline int16_t esp_sdr_rx_i(uint32_t word)
{
	return (int16_t)((int32_t)(word << 12) >> 22);
}

/** @return Quadrature component of a raw receive word, -512 to 511. */
static inline int16_t esp_sdr_rx_q(uint32_t word)
{
	return (int16_t)((int32_t)(word << 22) >> 22);
}

#ifdef __cplusplus
}
#endif

#endif /* ESP_SDR_ESP_SDR_RX_H_ */
