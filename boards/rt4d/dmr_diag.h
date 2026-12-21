// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// Pure state machine for the RT-4D diagnostic DMR direct-entry op=1 path (host-testable).
// Keeps cold first entry separate from a warm repeat/already-active module, and applies failure cleanup
// (inactive flags, analog/FM audio route, mute) only through explicit callbacks. Frame/status semantics
// remain in dmr_rt4d/baseband_rt4d; no voice/audio-tap claim is made here.
#ifndef RT4D_DMR_DIAG_H
#define RT4D_DMR_DIAG_H

#include <stdbool.h>
#include <stdint.h>
#include "dmr_rt4d.h"

typedef struct {
	uint8_t variant;	// 0 = V5.2 manual (0x0D/0x82/0x2A/0x62); nonzero = REA/legacy 0x82
	uint32_t hz;
	uint8_t cc;
	uint8_t slot;
	uint8_t call_type;
	uint32_t call_id;
	uint32_t own_id;
	bool already_active;	// diag_dmr_on || dmr_on before this request: skip redundant 0x25/57/45/48/4C
	bool keep_baseband;	// another owner (dmr_on/air) keeps the module powered on failure cleanup
} rt4d_dmr_diag_cfg_t;

typedef struct {
	bool warm;		// true when entry was already active and redundant enter was skipped
	bool enter;		// cold: status-0 25/57/45/48/4C succeeded; warm: pre-existing active entry state
	bool key;		// local 0x81 key-clear result
	bool freq;		// local 0x0D write result (V5.2; local write only, not chip acceptance)
	bool channel;		// local 0x82 write result (local write only, not chip acceptance/call state)
	bool own_id;		// local 0x2A result (V5.2)
	bool monitor;		// local 0x62 result
	bool success;		// true only when every required step succeeded
} rt4d_dmr_diag_result_t;

typedef struct {
	bool (*enter)(void *ctx);
	bool (*key_clear)(void *ctx);
	bool (*send_freq)(uint32_t hz, void *ctx);
	bool (*send_channel_v52)(const rt4d_dmr_channel_v52_t *ch, void *ctx);
	bool (*send_channel_rea)(const rt4d_dmr_channel_t *ch, void *ctx);
	bool (*send_own_id)(uint32_t id, void *ctx);
	bool (*monitor)(bool enabled, bool rx_call, void *ctx);
	void (*stop_tx)(void *ctx);
	void (*set_active)(bool active, bool audio_force, void *ctx);
	void (*audio_digital)(bool on, void *ctx);
	void (*audio_rx_analog)(void *ctx);
	void (*af_mute)(bool mute, void *ctx);
	void (*power_off)(void *ctx);
} rt4d_dmr_diag_ops_t;

// Run one diag op=1 configuration attempt. On success sets active+audio_force and digital audio
// unmuted; on any failed step clears active/audio flags, best-effort key clear, restores the analog/FM
// route with mute, and parks the baseband when no other owner keeps it. Returns result->success.
bool rt4d_dmr_diag_configure(const rt4d_dmr_diag_cfg_t *cfg, const rt4d_dmr_diag_ops_t *ops,
			     void *ctx, rt4d_dmr_diag_result_t *res);

#endif
