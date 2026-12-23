/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The subset of LMP a single-slot BR peripheral without security needs. */
#include "spp_lmp.h"

#include <string.h>

size_t spp_lmp_answer(const char *name, const uint8_t *p, size_t n, uint8_t out[17])
{
	if (!n) return 0;
	const uint8_t op = p[0] >> 1, tid = p[0] & 1;
	memset(out, 0, 17);
	out[0] = p[0] + 2;
	switch (op) {
	case 1: { /* name_req: up to 14 bytes from an offset */
		const size_t len = strlen(name);
		if (n < 2) return 0;
		out[1] = p[1];
		out[2] = len;
		if (p[1] < len) {
			const size_t part = len - p[1];
			memcpy(out + 3, name + p[1], part > 14 ? 14 : part);
		}
		return 17;
	}
	case 5: return 3;                                              /* clkoffset_req */
	case 37: out[1] = 3; out[2] = 0xff; out[3] = 0xff; return 6;   /* version_req */
	case 39: out[1] = SPP_MAX_SLOTS > 1 ? 3 : 0; out[2] = 4; return 9; /* features_req: 3 and 5 slots, channel quality driven rate */
	case 46: case 51: out[0] = 6 | tid; out[1] = op; return 2;     /* max_slot_req, host_connection_req */
	case LMP_SETUP_COMPLETE: out[0] = LMP_SETUP_COMPLETE << 1 | 1; return 1;
	case 3: case 4: case LMP_DETACH: case 35: case 36: case 45: case 52: case 55: return 0;
	default: out[0] = 8 | tid; out[1] = op; out[2] = 0x1a; return 3; /* not_accepted: unsupported */
	}
}
