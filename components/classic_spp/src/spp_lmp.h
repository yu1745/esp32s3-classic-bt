/* SPDX-License-Identifier: AGPL-3.0-or-later */
#pragma once
#include <stddef.h>
#include <stdint.h>
#ifdef ESP_PLATFORM
#include "sdkconfig.h"
#endif

enum { LMP_ACCEPTED = 3, LMP_DETACH = 7, LMP_HOST_CONNECTION = 51, LMP_SETUP_COMPLETE = 49, LMP_PREFERRED_RATE = 36, LMP_MAX_SLOT = 45 };

/* Slots per packet we announce. */
#if defined(CONFIG_CLASSIC_SPP_MULTI_SLOT)
#define SPP_MAX_SLOTS 5
#else
#define SPP_MAX_SLOTS 1
#endif

/* Answer to one LMP PDU of the central in out[17]: its length, 0 for none. */
size_t spp_lmp_answer(const char *name, const uint8_t *p, size_t n, uint8_t out[17]);
