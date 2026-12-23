/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Bluetooth BR transmit path on esp_sdr: staged packet TX with fixed safety rules.
 * All TX safety rules live here and only here:
 *  - TX frequency only 2402-2480 MHz (anything else is refused);
 *  - power step default 0 (weakest), higher only by explicit setting, capped at 8;
 *  - fast-lock must be on with a short settle (<= BT_TX_MAX_SETTLE_US);
 *  - every packet is rendered into the DAC banks before the TX session opens (CPU owns them);
 *  - a 3 ms watchdog is armed immediately before esp_sdr_tx_loop_begin_on(), and the measured
 *    front-end-on -> TX-off session length must be <= BT_TX_MAX_DURATION_US. */
#ifndef BT_BR_BT_TX_H
#define BT_BR_BT_TX_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#ifdef ESP_PLATFORM
#include "sdkconfig.h"
#endif

#define BT_TX_MAX_POWER_STEP 8
#if defined(CONFIG_CLASSIC_SPP_MULTI_SLOT)
#define BT_TX_MAX_DURATION_US 3400U /* a five slot packet lasts 2870 us */
#else
#define BT_TX_MAX_DURATION_US 3000U
#endif
#define BT_TX_HEAD_BITS 126 /* access code and packet header */
#define BT_TX_MAX_SETTLE_US 500U
#define BT_TX_RATE_HZ 40000000U
#define BT_TX_SPS 40U

struct bt_tx_report {
	int rc_stage, rc_begin, rc_fire, rc_end;
	int freq_mhz, rx_mhz;
	int power_step;
	uint32_t target_cycle;
	uint32_t air_cycles;
	uint32_t counts[3];
	size_t total_samples;
	uint64_t t_stage_start, t_stage_done;
	uint64_t t_begin_start, t_begin_done;
	uint64_t t_fire_return, t_end_done;
	uint64_t t_front_on, t_front_off;
	uint32_t session_us;
	bool session_over_limit;
	bool watchdog_fired;
};

/* Initialize the fast GFSK TX synthesizer and the watchdog timer. Needs the radio initialized. */
int bt_tx_init(void);
/* Set TX power step 0..8 (default 0 = weakest esp_sdr step). Returns 0 or -EINVAL. */
int bt_tx_set_power(int step);
int bt_tx_get_power(void);
/* Set the single TX polarity flag: +1 = spec (bit 1 -> positive deviation), -1 = inverted. */
int bt_tx_set_sign(int sign);
int bt_tx_get_sign(void);

/* Stage (pre-render) nbits of GFSK baseband into the DAC banks before a TX session opens, while the
 * CPU owns the banks. Validates 2402..2480 MHz, the air/session limit, the fast-lock/short-settle
 * precondition and fills counts/air_cycles and the stage timestamps in rep. No RF is keyed here. */
int bt_tx_stage(const uint8_t *bits, size_t nbits, uint32_t mhz, struct bt_tx_report *rep);

/* The same while a capture into DAC bank 1 runs. The capture overwrites the silent tail in that bank:
 * the caller clears its first ESP_SDR_SAMPLES_MIN words before bt_tx_send(). */
int bt_tx_stage_receiving(const uint8_t *bits, size_t nbits, uint32_t mhz, struct bt_tx_report *rep);

/* Stage a packet over three or five slots, while receiving or not: head has BT_TX_HEAD_BITS values 0 or 1, raw the
 * payload as from bt_dh_encode(). Both must stay valid until bt_tx_send() returns: it renders the rest while the
 * start plays. Needs CONFIG_CLASSIC_SPP_MULTI_SLOT. */
int bt_tx_stage_long(const uint8_t *head, const uint8_t *raw, size_t bytes, uint32_t mhz, struct bt_tx_report *rep);

/* Send the staged packet: arm the 3 ms watchdog and start the 3 ms budget immediately before
 * esp_sdr_tx_loop_begin_on(), then begin -> fire -> end on rx_mhz back to back. target_cycle is the
 * first-sample cycle (32-bit CCOUNT), or 0 to fire 20 us after begin returns. Fills rep including
 * t_front_on/t_front_off and session_us (measured front-end on -> TX off). Returns 0, -EINVAL
 * (argument/precondition), -ETIME (target missed, watchdog fired or measured session > 3 ms), or an
 * esp_sdr error. The session is always ended (back to RX on rx_mhz) before returning. */
int bt_tx_send(uint32_t target_cycle, uint32_t rx_mhz, struct bt_tx_report *rep);

#endif
