// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// Experimental RT-4D polite long-range mode: codeplug channel-pool walk (rt4d_fh_pool.h).
#include "rt4d_fh_pool.h"

#include <string.h>

static uint32_t mix32(uint32_t x)
{
	x += 0x9E3779B9u;
	x = (x ^ (x >> 16)) * 0x85EBCA6Bu;
	x = (x ^ (x >> 13)) * 0xC2B2AE35u;
	return x ^ (x >> 16);
}

static uint32_t xorshift32(uint32_t *state)
{
	uint32_t x = *state;
	x ^= x << 13;
	x ^= x >> 17;
	x ^= x << 5;
	*state = x;
	return x;
}

static void shuffle(uint8_t *list, uint8_t n, uint32_t *st)
{
	for (uint8_t i = (uint8_t)(n - 1u); i > 0u; i--) {
		uint8_t j = (uint8_t)(xorshift32(st) % (uint32_t)(i + 1u));
		uint8_t t = list[i];
		list[i] = list[j];
		list[j] = t;
	}
}

void rt4d_fh_pool_init(rt4d_fh_pool_t *pool, uint32_t seed, uint8_t count, uint8_t home)
{
	memset(pool, 0, sizeof(*pool));
	pool->seed = seed;
	pool->count = count > RT4D_FH_POOL_MAX ? RT4D_FH_POOL_MAX : count;
	pool->home = pool->count != 0u && home < pool->count ? home : 0u;
}

bool rt4d_fh_pool_is_busy(const rt4d_fh_pool_t *pool, uint8_t idx, uint32_t now_ms)
{
	if (pool == NULL || idx >= pool->count || pool->busy_until[idx] == 0u) {
		return false;
	}
	return (int32_t)(now_ms - pool->busy_until[idx]) < 0;
}

bool rt4d_fh_pool_mark_busy(rt4d_fh_pool_t *pool, uint8_t idx, uint32_t now_ms, uint32_t ttl_ms)
{
	if (pool == NULL || idx >= pool->count || ttl_ms == 0u) {
		return false;
	}
	uint32_t until = now_ms + ttl_ms;
	pool->busy_until[idx] = until != 0u ? until : 1u;	// 0 is reserved for "clear"
	return true;
}

bool rt4d_fh_pool_mark_clear(rt4d_fh_pool_t *pool, uint8_t idx)
{
	if (pool == NULL || idx >= pool->count) {
		return false;
	}
	pool->busy_until[idx] = 0u;
	return true;
}

uint8_t rt4d_fh_pool_clear_count(const rt4d_fh_pool_t *pool, uint32_t now_ms)
{
	if (pool == NULL) {
		return 0u;
	}
	uint8_t n = 0u;
	for (uint8_t i = 0; i < pool->count; i++) {
		if (!rt4d_fh_pool_is_busy(pool, i, now_ms)) {
			n++;
		}
	}
	return n;
}

static uint8_t build_order(rt4d_fh_pool_t *pool, uint32_t now_ms)
{
	uint8_t allowed[RT4D_FH_POOL_MAX];
	uint8_t n = 0u;
	for (uint8_t i = 0; i < pool->count; i++) {
		if (!rt4d_fh_pool_is_busy(pool, i, now_ms)) {
			allowed[n++] = i;
		}
	}
	pool->order_len = n;
	pool->pos = 0u;
	if (n == 0u) {
		return 0u;
	}
	uint32_t st = mix32(pool->seed ^ mix32((pool->home << 24) ^ pool->cycle ^ 0xC3C3C3C3u));
	if (st == 0u) {
		st = 0x6D2B79F5u;
	}
	bool home_ok = !rt4d_fh_pool_is_busy(pool, pool->home, now_ms);
	if (home_ok) {
		// Pin home first, shuffle the rest.
		uint8_t tail[RT4D_FH_POOL_MAX];
		uint8_t m = 0u;
		for (uint8_t i = 0; i < n; i++) {
			if (allowed[i] != pool->home) {
				tail[m++] = allowed[i];
			}
		}
		shuffle(tail, m, &st);
		pool->order[0] = pool->home;
		memcpy(pool->order + 1, tail, m);
	} else {
		shuffle(allowed, n, &st);
		memcpy(pool->order, allowed, n);
	}
	return n;
}

uint8_t rt4d_fh_pool_next(rt4d_fh_pool_t *pool, uint32_t now_ms)
{
	if (pool == NULL || pool->count == 0u) {
		return RT4D_FH_POOL_NONE;
	}
	for (;;) {
		if (pool->order_len == 0u) {
			if (build_order(pool, now_ms) == 0u) {
				return RT4D_FH_POOL_NONE;
			}
		} else if (pool->pos >= pool->order_len) {
			pool->cycle++;
			if (build_order(pool, now_ms) == 0u) {
				return RT4D_FH_POOL_NONE;
			}
		}
		while (pool->pos < pool->order_len) {
			uint8_t idx = pool->order[pool->pos++];
			if (!rt4d_fh_pool_is_busy(pool, idx, now_ms)) {
				return idx;
			}
		}
		// Everything in this order became busy; advance to a fresh cycle order if any channel is clear.
		if (rt4d_fh_pool_clear_count(pool, now_ms) == 0u) {
			pool->order_len = 0u;
			pool->pos = 0u;
			return RT4D_FH_POOL_NONE;
		}
		pool->cycle++;
		pool->order_len = 0u;
		pool->pos = 0u;
	}
}
