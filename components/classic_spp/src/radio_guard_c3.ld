/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The radio borrows 0x3fca0000 and up, see src/radio_c3.c. */
ASSERT(_iram_end <= 0x403a0000, "classic_spp: the static image reaches the radio's memory")
ASSERT(_heap_start <= 0x3fca0000, "classic_spp: the static image reaches the radio's memory")
