// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// Experimental RT-4D polite long-range mode: codeplug channel-pool walk (host-testable).
//
// The pool is the ordered list of codeplug channels the operator selected for this mode, with one home
// (preselected) channel. Each cycle visits the currently clear channels in a procedural order: home first when
// it is clear, then a PRG shuffle of the other clear channels. Channels marked busy by listen-before-talk are
// skipped until their busy TTL expires. If no channel is clear the walker returns RT4D_FH_POOL_NONE and the
// caller stays silent / waits. Both ends share the pool list, seed, cycle counter and busy mask synchronisation
// from the protocol's control frames.
#ifndef RFOUNDRY_RT4D_FH_POOL_H
#define RFOUNDRY_RT4D_FH_POOL_H

#include <stdbool.h>
#include <stdint.h>

#define RT4D_FH_POOL_MAX 32u
#define RT4D_FH_POOL_NONE 0xFFu

typedef struct {
	uint32_t seed;			// shared procedural walk seed
	uint8_t count;			// pool size, 1..RT4D_FH_POOL_MAX
	uint8_t home;			// preselected/home channel index in pool
	uint32_t cycle;			// current walk cycle
	uint8_t order[RT4D_FH_POOL_MAX];	// current cycle order (clear channels only)
	uint8_t order_len;
	uint8_t pos;			// next index in order
	uint32_t busy_until[RT4D_FH_POOL_MAX];	// absolute ms time; 0 = clear
} rt4d_fh_pool_t;

// Initialise a pool of count channels (1..RT4D_FH_POOL_MAX; other values are clamped to 0) with the given home
// index (clamped to 0 if out of range) and shared seed.
void rt4d_fh_pool_init(rt4d_fh_pool_t *pool, uint32_t seed, uint8_t count, uint8_t home);

// Mark pool channel idx busy until now_ms + ttl_ms. TTL 0 or invalid index returns false.
bool rt4d_fh_pool_mark_busy(rt4d_fh_pool_t *pool, uint8_t idx, uint32_t now_ms, uint32_t ttl_ms);

// Clear a busy mark immediately. Invalid index returns false.
bool rt4d_fh_pool_mark_clear(rt4d_fh_pool_t *pool, uint8_t idx);

// True when idx is currently marked busy at now_ms (expired marks are not busy).
bool rt4d_fh_pool_is_busy(const rt4d_fh_pool_t *pool, uint8_t idx, uint32_t now_ms);

// Return the next clear channel to visit at now_ms, or RT4D_FH_POOL_NONE when every channel is busy.
// Home is returned first in each cycle when clear; the remaining channels are visited in procedural order.
// Busy channels are skipped; a new cycle order is generated when the current order is exhausted.
uint8_t rt4d_fh_pool_next(rt4d_fh_pool_t *pool, uint32_t now_ms);

// Number of channels currently clear at now_ms (expired busy marks do not count).
uint8_t rt4d_fh_pool_clear_count(const rt4d_fh_pool_t *pool, uint32_t now_ms);

#endif
