// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
#pragma once

#include "radio2_tx_air.h"

typedef struct {
	const hal_air_t *air;
	const air_profile_t *profile;
	const hal_voice_modem_t *modem;
	const uint8_t *silence72;
	bool (*claim)(void *ctx, uint8_t mode);
	void (*release)(void *ctx, bool abort);
	void *ctx;
	ysf_callsigns_t calls;
	uint8_t mode_profile;
	bool rx_only;
	// The microphone route has verified 20 ms, MSB-first, 72-bit protected
	// V/D type 1 words and matching silence. Width is fixed to wide C4FM.
	bool vd1_voice_verified;
	// A guarded native microphone can revoke qualification on a modem
	// restart or bad protected word. The SRAM adapter requires this hook.
	bool (*voice_current)(void);
} radio2_ysf_tx_config_t;

typedef struct {
	radio2_tx_air_t transport;
	bool (*voice_current)(void);
	bool ending;
} radio2_ysf_tx_t;

// Zero-initialize once. The owner serializes these calls on the radio task.
// claim opens the qualified air profile and stops RX, or leaves RX intact.
// Only the owner keys, starts the provider and calls started on success.
// started discards pre-key voice, aborting if the recorder never empties.
// release closes TX and restores RX. End preserves already encoded voice;
// abort discards queued symbols on retune, reset or lost permission.
bool radio2_ysf_tx_prepare(radio2_ysf_tx_t *, const radio2_ysf_tx_config_t *, uint32_t now);
bool radio2_ysf_tx_started(radio2_ysf_tx_t *, uint32_t now);
void radio2_ysf_tx_event(radio2_ysf_tx_t *, const air_event_t *);
radio2_tx_result_t radio2_ysf_tx_service(radio2_ysf_tx_t *, uint32_t now);
void radio2_ysf_tx_end(radio2_ysf_tx_t *);
void radio2_ysf_tx_abort(radio2_ysf_tx_t *);
