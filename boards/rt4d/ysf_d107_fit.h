// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
#pragma once
#include <stdint.h>
#include <stdbool.h>

enum {
	YSF_D107_TAPS = 41,
	YSF_D107_SYNC_SPAN = 90,
	YSF_D107_TRAIN_SPAN = 340,
	YSF_D107_PREFIX = 120
};

// Keep two independent fits. Freeze acquisition after the first triplet.
// Zero-initialize the voice fit at each header. Neither contains pointers.
typedef struct {
	float tap[YSF_D107_TAPS];
	uint32_t updates;
} ysf_d107_fit_t;

// Loan only while collecting and solving one training set. Input sample
// zero is 20 samples before the first symbol center. Use signed D107
// nibbles multiplied by 9 for low-power blocks and 5 otherwise. Supply
// targets in nominal symbol levels (+1, +3, -1, -3).
typedef struct {
	int8_t samples[YSF_D107_TRAIN_SPAN];
	int8_t target[YSF_D107_PREFIX];
	// Prefix observations retire before the next training solve.
	union {
		struct { float residual[YSF_D107_TAPS], direction[YSF_D107_TAPS], product[YSF_D107_TAPS]; };
		int16_t symbols[100];
	};
} ysf_d107_work_t;

// Zero the cursor to start a fit. Keep the fit and work buffers unchanged
// between steps. A completed step resets the cursor for the next fit.
bool ysf_d107_fit_step(ysf_d107_fit_t *fit, ysf_d107_work_t *work,
                       bool sync, uint8_t *cursor);

// Acquisition consumes three consecutive 90-sample spans and 3x20 sync
// targets. Voice updates consume a single 340-sample span and 120 targets
// from sync and the CRC-validated, re-encoded FICH of the current frame.
void ysf_d107_fit_sync(ysf_d107_fit_t *fit, ysf_d107_work_t *work);
void ysf_d107_fit_voice(ysf_d107_fit_t *fit, ysf_d107_work_t *work);

// Provide one 42-sample window, starting 20 samples before the integer
// center. Odd-numbered symbols lie halfway to the next input sample.
float ysf_d107_eval(const ysf_d107_fit_t *fit, const int8_t window[42], unsigned odd);
