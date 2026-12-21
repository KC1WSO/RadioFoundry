// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
#pragma once

#include "m17/m17_tx_voice.h"
#include "radio2_pcm_tx.h"

typedef struct {
	const hal_audio_t *audio;
	const hal_air_t *air;
	const air_profile_t *profile;
	bool (*claim)(void *ctx, uint8_t mode);
	void (*release)(void *ctx, bool abort);
	void *ctx;
	m17_lsf_t link;
	uint8_t mode_profile;
	bool rx_only;
} radio2_m17_tx_config_t;

typedef struct {
	radio2_pcm_tx_t pcm;
	m17_tx_voice_t codec;
} radio2_m17_tx_t;

// Bind the full Codec 2 ABI to the shared PCM session.
bool radio2_m17_tx_prepare(radio2_m17_tx_t *, const radio2_m17_tx_config_t *, uint32_t now);
static inline bool radio2_m17_tx_started(radio2_m17_tx_t *s, uint32_t now)
{
	return radio2_pcm_tx_started(&s->pcm, now);
}
static inline void radio2_m17_tx_event(radio2_m17_tx_t *s, const air_event_t *ev)
{
	radio2_pcm_tx_event(&s->pcm, ev);
}
static inline radio2_tx_result_t radio2_m17_tx_service(radio2_m17_tx_t *s, uint32_t now)
{
	return radio2_pcm_tx_service(&s->pcm, now);
}
static inline void radio2_m17_tx_end(radio2_m17_tx_t *s)
{
	radio2_pcm_tx_end(&s->pcm);
}
static inline void radio2_m17_tx_abort(radio2_m17_tx_t *s)
{
	radio2_pcm_tx_abort(&s->pcm);
}
