// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
#pragma once

#include "hal_audio.h"
#include "radio2_tx_air.h"

typedef struct {
	radio2_tx_air_t transport;
	const hal_audio_t *audio;
	bool (*claim)(void *ctx, uint8_t mode);
	void (*release)(void *ctx, bool abort);
	void *ctx;
	bool audio_owned, pending, overflow, ending;
	int16_t mic[AUDIO_BLOCK_SAMPLES];
} radio2_pcm_tx_t;

// Zero-initialize once. The owner serializes these calls and the audio
// callback on one task. claim opens the checked air profile and relinquishes
// RX, and must roll back on failure. release closes air and restores RX.
// prepare primes air and opens capture. The owner calls started after the
// air provider starts transmitting, or abort if it refuses to start.
// cfg selects D-STAR or M17 and supplies that mode's encoder.
bool radio2_pcm_tx_prepare(radio2_pcm_tx_t *, const hal_audio_t *, const hal_air_t *,
			  const air_profile_t *, const radio2_tx_config_t *, uint32_t now);
bool radio2_pcm_tx_started(radio2_pcm_tx_t *, uint32_t now);
void radio2_pcm_tx_event(radio2_pcm_tx_t *, const air_event_t *);
radio2_tx_result_t radio2_pcm_tx_service(radio2_pcm_tx_t *, uint32_t now);
// Freeze capture on key release, finish with silence if needed, then drain.
void radio2_pcm_tx_end(radio2_pcm_tx_t *);
void radio2_pcm_tx_abort(radio2_pcm_tx_t *);
