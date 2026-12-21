// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
#include "ysf_d107_fit.h"
#include <math.h>

// Match the M4F fused operations even when a host optimizer chooses
// separate multiply/add rounding. The iterative fit amplifies that
// difference into different hard decisions on marginal signals.

static float dot(const float *a, const float *b)
{
	float sum = 0;
	for (unsigned i = 0; i < YSF_D107_TAPS; i++) sum = fmaf(a[i], b[i], sum);
	return sum;
}

static float filter(const float *tap, const int8_t *x, unsigned odd)
{
	float y = 0;
	for (unsigned i = 0; i < YSF_D107_TAPS; i++) y = fmaf(x[i]+x[i+odd], tap[i], y);
	return y;
}

float ysf_d107_eval(const ysf_d107_fit_t *fit, const int8_t window[42], unsigned odd)
{
	return filter(fit->tap, window, odd & 1u);
}

// Form X' (X vector - target) for the initial residual or X' X vector
// for each search direction. Each observation is regenerated on demand.
// Adding two scaled samples multiplies the original input by ten, so the
// original ridge of 9 becomes 900. No covariance matrix is retained.
static void multiply(ysf_d107_work_t *w, const float *vector, unsigned rows, int initial)
{
	for (unsigned i = 0; i < YSF_D107_TAPS; i++)
		w->product[i] = initial ? 0 : 900*vector[i];
	for (unsigned j = 0; j < rows; j++) {
		unsigned k = rows == 60 ? (j/20)*YSF_D107_SYNC_SPAN + (j%20)*5/2 : j*5/2;
		const int8_t *x = w->samples + k;
		float y = filter(vector, x, j & 1u);
		if (initial) y -= w->target[j];
		for (unsigned i = 0; i < YSF_D107_TAPS; i++)
			w->product[i] = fmaf(x[i]+x[i+(j&1u)], y, w->product[i]);
	}
}

bool ysf_d107_fit_step(ysf_d107_fit_t *fit, ysf_d107_work_t *w,
                       bool sync, uint8_t *cursor)
{
	unsigned rows = sync ? 60 : YSF_D107_PREFIX;
	unsigned iterations = sync ? 80 : 24;
	unsigned limit = *cursor + (sync ? 27u : 12u);
	if (!*cursor && sync) *fit = (ysf_d107_fit_t){0};
	// Regularized conjugate gradient on a correction to the current
	// coefficients. Blend one correction per accepted prefix. Weight
	// starts at one and halves after four previous observations.
	float weight = 4.0f/(4.0f + fit->updates);
	float *r = w->residual, *p = w->direction;
	if (!*cursor) {
		multiply(w, fit->tap, rows, 1);
		for (unsigned i = 0; i < YSF_D107_TAPS; i++) r[i] = p[i] = -w->product[i];
	}
	float norm = dot(r, r);
	for (; *cursor < iterations; ++*cursor) {
		if (*cursor == limit) return false;
		multiply(w, p, rows, 0);
		float divisor = dot(p, w->product);
		if (divisor < 1e-12f) break;
		float step = norm/divisor;
		for (unsigned i = 0; i < YSF_D107_TAPS; i++) {
			fit->tap[i] = fmaf(weight*step, p[i], fit->tap[i]);
			r[i] = fmaf(-step, w->product[i], r[i]);
		}
		float next = dot(r, r);
		float beta = next/norm;
		for (unsigned i = 0; i < YSF_D107_TAPS; i++) p[i] = fmaf(beta, p[i], r[i]);
		norm = next;
	}
	if (fit->updates < UINT32_MAX) fit->updates++;
	*cursor = 0;
	return true;
}

void ysf_d107_fit_sync(ysf_d107_fit_t *fit, ysf_d107_work_t *work)
{
	uint8_t cursor = 0;
	while (!ysf_d107_fit_step(fit, work, true, &cursor)) {}
}

void ysf_d107_fit_voice(ysf_d107_fit_t *fit, ysf_d107_work_t *work)
{
	uint8_t cursor = 0;
	while (!ysf_d107_fit_step(fit, work, false, &cursor)) {}
}
