/* SPDX-License-Identifier: AGPL-3.0-or-later */
#pragma once
#include <stdint.h>
#include <stdbool.h>
extern uint32_t iq_a[];
bool capture_init(void);
bool capture_bank(void);

// CPU-owned during RX. The DAC borrows the entire bank only during playback.
extern uint32_t tx_stage[];
struct capture_stats {
    unsigned work_cycles, work_pos, stop_cycles, stop_pos, start;
};
bool capture_slot(void (*prepare)(void *), void *ctx, struct capture_stats *stats);
void bench(void);
void prepare_channels(void);
void tune(unsigned mhz);
int transmit(unsigned nbits, unsigned at, unsigned mhz, unsigned next);
bool capture_at(unsigned target, unsigned at, void (*prepare)(void *), void *ctx,
                struct capture_stats *stats);
void rx_gain(unsigned level);
