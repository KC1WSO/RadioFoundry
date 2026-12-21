// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
#pragma once
#include <stdbool.h>
#include <stdint.h>

// D107-only late entry. Search all 480 sample phases over three periods,
// then verify separate complete 40 ms intervals on the winning phase.
typedef struct {
	union {
		int8_t fold[480];
		int16_t lut[6][16];
	};
	uint16_t n, skip;
	int8_t polarity;
	uint8_t frames, syncs, origin, seen, exact;
	bool rejected;
} rt4d_m17_late_t;
bool rt4d_m17_late_feed(rt4d_m17_late_t *s, const uint8_t packed[180]);
