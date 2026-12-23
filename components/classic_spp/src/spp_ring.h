/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Lock-free byte ring for one producer and one consumer, power of two size.
 * spp_ring_drop() may run on either side: it moves the start past everything written so far. */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

struct spp_ring {
	uint8_t *buf;
	uint32_t size;
	uint32_t head;    /* producer */
	uint32_t tail;    /* consumer */
	uint32_t floor;   /* bytes before this position are discarded */
};

static inline uint32_t spp_ring_start(const struct spp_ring *r)
{
	const uint32_t tail = __atomic_load_n(&r->tail, __ATOMIC_ACQUIRE);
	const uint32_t floor = __atomic_load_n(&r->floor, __ATOMIC_ACQUIRE);
	return (int32_t)(floor - tail) > 0 ? floor : tail;
}

static inline size_t spp_ring_used(const struct spp_ring *r)
{
	const uint32_t start = spp_ring_start(r);
	return __atomic_load_n(&r->head, __ATOMIC_ACQUIRE) - start;
}

static inline size_t spp_ring_space(const struct spp_ring *r)
{
	return r->size - spp_ring_used(r);
}

static inline size_t spp_ring_push(struct spp_ring *r, const uint8_t *p, size_t n)
{
	const size_t space = spp_ring_space(r);
	if (n > space) n = space;
	const uint32_t at = r->head & (r->size - 1);
	const size_t first = n < r->size - at ? n : r->size - at;
	memcpy(r->buf + at, p, first);
	memcpy(r->buf, p + first, n - first);
	__atomic_store_n(&r->head, r->head + n, __ATOMIC_RELEASE);
	return n;
}

static inline size_t spp_ring_pop(struct spp_ring *r, uint8_t *p, size_t max)
{
	for (;;) {
		const uint32_t start = spp_ring_start(r);
		size_t n = __atomic_load_n(&r->head, __ATOMIC_ACQUIRE) - start;
		if (n > max) n = max;
		const uint32_t at = start & (r->size - 1);
		const size_t first = n < r->size - at ? n : r->size - at;
		memcpy(p, r->buf + at, first);
		memcpy(p + first, r->buf, n - first);
		/* Discarded while copying: the producer may have reused the space. */
		if ((int32_t)(__atomic_load_n(&r->floor, __ATOMIC_ACQUIRE) - start) > 0) continue;
		__atomic_store_n(&r->tail, start + n, __ATOMIC_RELEASE);
		return n;
	}
}

static inline void spp_ring_drop(struct spp_ring *r)
{
	__atomic_store_n(&r->floor, __atomic_load_n(&r->head, __ATOMIC_ACQUIRE), __ATOMIC_RELEASE);
}
