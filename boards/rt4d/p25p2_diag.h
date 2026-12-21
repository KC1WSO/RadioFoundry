// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// RT-4D on-chip P25 Phase 2 diagnostic receiver: opens the real air session + p25p2_rx on the D1 07 sample path
// while the on-chip simulator (RT4D_SIM_P25P2) streams the synthetic call, and exposes its counters for the K1
// diagnostic status line. Diagnostic builds only; normal radio operation uses radio_p25.c's own slot receiver.
#ifndef RT4D_P25P2_DIAG_H
#define RT4D_P25P2_DIAG_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
	bool open;		// diagnostic air session/engine running
	bool active;		// a call is in progress at the engine
	uint16_t bursts, isch, pdus, rs_fail, crc_fail, duid_bad, ess, ess_fail, seeds, calls;
	uint16_t voice, voice_bad, voice_bits;
	uint16_t msgs, ends;	// MAC messages handed on, call-end hooks
	uint8_t why, end_why;	// p25p2_why_t
	bool have_call, group;
	uint32_t src, dst;
} rt4d_p25p2_diag_stats_t;

// Start/stop the diagnostic receiver (radio task). start opens an air session on board.air (rt4d_air) with
// p25p2_rx on slot 0 and the synthetic call's known system identity; the existing rt4d_air_service sample path
// drains D1 07 blocks into the soft modem, framer and engine. Call stop while the simulator is still active so the
// provider closes without touching the HF6853.
bool rt4d_p25p2_diag_start(void);
void rt4d_p25p2_diag_stop(void);
void rt4d_p25p2_diag_get(rt4d_p25p2_diag_stats_t *out);

#endif
