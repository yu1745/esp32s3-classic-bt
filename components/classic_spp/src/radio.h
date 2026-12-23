/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* What the link layer needs from the radio: timed captures at 16 MS/s and timed packets.
 * radio_s3.c and radio_c3.c implement it. One task uses it. Times are CPU cycles of that task's core. */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "sdkconfig.h"

#if CONFIG_IDF_TARGET_ESP32S3
#define US 240                       /* CPU cycles per microsecond */
#define RADIO_GAIN_MAX 60
#define RADIO_SCAN_SAMPLES 3072
#define RADIO_LEAD_US 112            /* least time from the decision to send to the first sample */
#define RADIO_EARLY_US 175           /* when there is time */
#define RADIO_STREAM 1               /* radio_stream() */
#else
#define US 160
#define RADIO_GAIN_MAX 48
#define RADIO_SCAN_SAMPLES 2560
#define RADIO_LEAD_US 75
#define RADIO_EARLY_US 100
#define RADIO_STREAM 0
#endif
#define RADIO_SAMPLE (US/16)         /* cycles */

/* Bring the radio up and calibrate the 79 channels. 0 or a negative errno, as below. */
int radio_init(unsigned power);
int radio_tune(unsigned mhz);
/* For the captures from now on, one step is about 1 dB. */
void radio_gain(int gain);

/* Capture samples from cycle at, or at once if at is 0. work runs meanwhile. -ETIMEDOUT if it was spoilt. */
int radio_capture(size_t samples, uint64_t at, const uint32_t **words, uint64_t *t0, void (*work)(void *), void *arg);
#if RADIO_STREAM
/* Capture and hand over the samples in runs while more arrive, first ones at least at first. fn returns how many
 * it needs in all. keep_tx: leave the staged packet alone if it is an ID. */
typedef size_t (*radio_stream_fn_t)(void *arg, const uint32_t *words, size_t from, size_t count);
int radio_stream(bool keep_tx, size_t first, uint64_t at, uint64_t *t0, void (*work)(void *), radio_stream_fn_t fn,
		 void *arg);
/* Stage a packet over several slots: 126 bits of access code and header, then the payload as from bt_dh_encode().
 * Both stay in use until radio_send() returns. */
int radio_stage_long(const uint8_t *head, const uint8_t *raw, size_t bytes, unsigned mhz);
#endif
/* Render a packet, also during a capture. */
int radio_stage(const uint8_t *bits, size_t n, unsigned mhz);
/* Send the staged packet with its first sample at target, then listen on next. -ETIME: too late, nothing or only a
 * part was sent. Other errors: the radio failed. */
int radio_send(uint64_t target, unsigned next);

uint64_t radio_now(void);
/* Block until shortly before a cycle, if the task enabled it and it is worth it. */
void radio_sleep_until(uint32_t cycle);
int radio_sleep_enable(void);
void radio_sleep_disable(void);
extern uint64_t radio_slept;         /* cycles */
