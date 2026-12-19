/* SPDX-License-Identifier: AGPL-3.0-or-later */
#pragma once
#include <stdint.h>
#include <stdbool.h>
extern uint32_t iq_a[];
bool capture_init(void);
bool capture_bank(void);

// CPU-only staging area outside the radio-owned RX bank.
extern uint32_t tx_stage[];
struct capture_stats {
    unsigned work_cycles, work_pos, stop_cycles, stop_pos;
};
bool capture_slot(void (*prepare)(void *), void *ctx, struct capture_stats *stats);
