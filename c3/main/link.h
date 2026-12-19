/* SPDX-License-Identifier: AGPL-3.0-or-later */
#pragma once
#include <stdint.h>
void scan(const uint8_t mac[6], int seconds, int mode);
void stage(const uint8_t *bits, unsigned n);
