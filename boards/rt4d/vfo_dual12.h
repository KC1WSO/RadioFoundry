// SPDX-License-Identifier: MIT
#pragma once
#include "vfo_detect.h"
#if CONFIG_P25
#include "air/air_syms.h"
#include "p25/p25.h"
#endif
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

static inline int dual12_sample(const uint8_t *p, int i)
{
	int v = (p[i/2] >> (i%2 ? 0 : 4)) & 15;
	return v >= 8 ? v-16 : v;
}

// Time is measured in half-sample units. Interpolate at the midpoint
// or smooth an integer center. Return eight times the level.
static int dual12_interpolate(const uint8_t *p, int half, bool smooth)
{
	int i = half/2;
	int mid = dual12_sample(p, i);
	int right = i == 359 ? mid : dual12_sample(p, i+1);
	if (half & 1) return 4*(mid+right);
	int left = i ? dual12_sample(p, i-1) : mid;
	return smooth ? 2*(left + 2*mid + right) : left + 6*mid + right;
}

// Confirm recurring analog deviation after the inexpensive slope test.
// Decimate by four with an integrate-and-dump filter. The 12–36 sample
// lags cover voiced pitch periods at 3 kSa/s and multiples of tone periods.
static bool dual12_analog_periodic(const uint8_t *p, bool high_slope)
{
	int8_t decimated[90];
	for (unsigned i = 0; i < 90; ++i) {
		int sample = 0;
		for (unsigned j = 0; j < 4; ++j) sample += dual12_sample(p, 4 * i + j);
		decimated[i] = (int8_t)sample;
	}
	unsigned reference = 0;
	for (unsigned i = 36; i < 90; ++i) reference += decimated[i] * decimated[i];
	for (unsigned lag = 12; lag <= 36; ++lag) {
		int dot = 0;
		unsigned other = 0;
		for (unsigned i = 36; i < 90; ++i) {
			int value = decimated[i - lag];
			dot += decimated[i] * value;
			other += value * value;
		}
		// Steeper blocks need a stronger periodic match (0.80 vs 0.65).
		if (dot > 0 && 10000ull * (unsigned)dot * (unsigned)dot >
			       (high_slope ? 6400ull : 4225ull) * reference * other)
			return true;
	}
	return false;
}

// Returns the fast mode, 7 for NXDN48, 9 for conflicting evidence or 0.
// Each detector is initialized for its own rate. NULL skips a grid.
static inline uint8_t rt4d_vfo_dual12_analyze(rt4d_vfo_detect_t *fast, rt4d_vfo_detect_t *slow,
                                            const uint8_t p[180], uint32_t now_ms,
                                            uint8_t *fast_out, rt4d_vfo_signal_t *kind)
{
#if CONFIG_P25
	uint8_t block[8 + 36], *symbuf = block + 8;
#else
	uint8_t symbuf[36];
#endif
	int lo = 0, hi = 0, energy[5] = {0};
	int edges[5] = {0}, total = 0, last = dual12_sample(p, 0);
	unsigned slope_power = 0;
	for (int i = 0; i < 360; ++i) {
		int v = dual12_sample(p, i);
		if (v < lo) lo = v;
		if (v > hi) hi = v;
		energy[i%5] += v*v;
		int change = abs(v-last);
		edges[i%5] += change;
		total += change;
		if (kind) slope_power += change * change;
		last = v;
	}
	// Five samples per slow symbol allow a wider [1,2,1] filter and a
	// matching energy window. Use range squared / 12 (the variance
	// of a continuous uniform distribution) as a scale-independent
	// reference. Above it, keep the narrower filter to limit ISI.
	int span = hi - lo;
	int power = energy[0] + energy[1] + energy[2] + energy[3] + energy[4];
	if (kind) {
		*kind = RT4D_VFO_SIGNAL_NONE;
		if (4u * slope_power >= (unsigned)power && total > 120 && lo < -2 && hi > 2) {
			// Look for a concentrated edge phase on either clock grid.
			// Undifferentiated high slope is also common in broadband noise.
			for (int phase = 0; phase < 5; ++phase) {
				if (5 * edges[phase] >= 2 * total ||
				    2 * (edges[phase] + edges[(phase+2)%5]) >= total) {
					*kind = RT4D_VFO_SIGNAL_DIGITAL;
					break;
				}
			}
		}
		if (*kind == RT4D_VFO_SIGNAL_NONE && lo <= -2 && hi >= 2 &&
		    3u * slope_power <= (unsigned)power &&
		    dual12_analog_periodic(p, 4u * slope_power > (unsigned)power))
			*kind = RT4D_VFO_SIGNAL_ANALOG;
	}
	int out = 0;
	for (int k = 0; k < 2; ++k) {
		rt4d_vfo_detect_t *d = k ? slow : fast;
		if (!d) continue;
		int phase = 0, peak = -1;
		for (int j = 0; j < 5; ++j) {
			// At 4800 symbols/s the other center is 2.5 samples away.
			int value = 2*energy[j];
			if (!k) value += energy[(j+2)%5] + energy[(j+3)%5];
			else value += energy[(j+1)%5] + energy[(j+4)%5];
			if (value > peak) {
				peak = value;
				phase = j;
			}
		}
		bool smooth = k && power <= (360/12)*span*span;
		int n = k ? 72 : 144;
		int center = 2*(hi + lo);
		// Threshold in eighths of a nibble, rounded down for strict >.
		int threshold = (k ? 13 : 12)*span/8;
		// A clipped fast block spans -8..7. After an initial YSF
		// sync, compensate for the asymmetric rails and keep noisy
		// inner levels inside the four-level decision boundary. If
		// cadence is established but sync still has errors, return
		// to the ordinary center for the next independent sync.
		if (!k && span == 15) {
			if (d->cand_valid[RT4D_VFO_MODE_YSF - 1]) {
				center = -5;
				threshold = 28;
			} else if (d->mode == RT4D_VFO_MODE_YSF) {
				threshold = 26;
			}
		}
		// For a confirmed DMR cadence on a clipped block, include
		// the quantized boundary (18/8) in a sustained outer run.
		// Keep the sign, exact sync and slot-type checks unchanged.
		int outer_min = 5*span/4 + 1;
		if (d->mode == RT4D_VFO_MODE_DMR && !d->sync_errors && span == 15) --outer_min;
		unsigned outer = 0;
		int start = k ? 2*phase : (2*phase)%5;
		// Strong transitions at two boundaries per five samples make
		// energy nearly phase-independent. Center between those edges.
		if (!k) {
			for (int j = 0; j < 5; ++j)
				if (4*(edges[j]+edges[(j+2)%5]) > 3*total)
					start = (2*j+1)%5;
		}
		for (int i = 0; i < n; ++i) {
			int s = dual12_interpolate(p, start + (k ? 10 : 5)*i, smooth);
			int v = s - center;
			unsigned sym = (v < 0 ? 2 : 0) | (abs(v) > threshold);
			// Twelve consecutive outer dibits are strong evidence even
			// when noise spikes inflate the peak-to-peak range. Use
			// 5/32 for that run, leaving signs and mixed data intact.
			unsigned shift = 6u - 2u*(i%4);
			if (!(i%4)) symbuf[i/4] = 0;
			symbuf[i/4] |= sym << shift;
			// Only a clipped block needs the outer-run correction.
			// On an unclipped 3:1 constellation it can promote even
			// perfectly centered inner levels and destroy the NID.
			if (!k && span == 15 && abs(v) >= outer_min) {
				if (++outer == 12u) {
					for (int j = i-11; j <= i; j++)
						symbuf[j/4] |= 1u << (6u - 2u*(j%4));
				} else if (outer > 12u) {
					symbuf[i/4] |= 1u << shift;
				}
			} else {
				outer = 0;
			}
		}
#if CONFIG_P25
		uint64_t prior = d->reg;
#endif
		if (!k && fast_out) memcpy(fast_out, symbuf, 36);
		rt4d_vfo_detect_feed(d, symbuf, n, now_ms, NULL);
		int m = k && d->mode == RT4D_VFO_MODE_NXDN ? 7 : d->mode;
#if CONFIG_P25
		// A sync followed by a validated header NID can switch streams
		// before LDU1. Wait for normal cadence if either is ambiguous.
		const unsigned ci = RT4D_VFO_MODE_P25 - 1;
		if (!k && !m && d->cand_valid[ci]) {
			unsigned age = d->sym_pos - d->cand_pos[ci];
			if (age >= 33u && age <= 176u) {
				for (unsigned j = 0; j < 8; ++j) {
					block[7-j] = (uint8_t)prior;
					prior >>= 8;
				}
				uint8_t head[15] = {0}, duid;
				uint16_t nac;
				air_syms_copy(head, 24, block, 176u-age, 33);
				int errs = p25_nid_get(head, &nac, &duid);
				if ((unsigned)errs <= 6u && nac && duid == P25_DUID_HDU)
					out = RT4D_VFO_MODE_P25;
			}
		}
#endif
		// Keep provisional detector state. Defer reporting until the
		// most recent accepted sync has no mismatches, on either grid.
		if (m && !d->sync_errors)
			out = out && out != m ? 9 : m;
	}
	return out;
}

static inline uint8_t rt4d_vfo_dual12_feed(rt4d_vfo_detect_t *fast, rt4d_vfo_detect_t *slow,
                                          const uint8_t p[180], uint32_t now_ms, uint8_t *fast_out)
{
	return rt4d_vfo_dual12_analyze(fast, slow, p, now_ms, fast_out, NULL);
}
