// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
#pragma once
#include <stdint.h>
#include <stdbool.h>

// Count only a known, uninterrupted low interval. Unknown history and the
// recovery bridge always use the complete low pulse. Unsigned tick rollover
// can add a wait but cannot shorten the minimum interval.
typedef struct { uint32_t since; bool parked; } power_hold_t;
static inline void power_park(power_hold_t *p, uint32_t now)
{
	if (!p->parked) {
		p->since = now;
		p->parked = true;
	}
}
static inline uint32_t power_remaining(power_hold_t *p, uint32_t now, bool low)
{
	uint32_t elapsed = p->parked && low ? now - p->since : 0;
	p->parked = false;
	return elapsed >= 200u ? 0 : 200u - elapsed;
}
