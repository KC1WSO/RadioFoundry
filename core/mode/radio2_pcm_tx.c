// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
#include "radio2_pcm_tx.h"

#include <string.h>

_Static_assert(AUDIO_BLOCK_SAMPLES == 160, "Voice codec block size");

static void capture(const int16_t *mic, int16_t *spk, void *ctx)
{
	radio2_pcm_tx_t *tx = ctx;
	memset(spk, 0, sizeof(tx->mic));
	if (!mic || !tx->transport.started || tx->ending) return;
	if (tx->pending) {
		tx->overflow = true;
		return;
	}
	memcpy(tx->mic, mic, sizeof(tx->mic));
	tx->pending = true;
}

static void stop_audio(radio2_pcm_tx_t *tx)
{
	if (!tx->audio_owned) return;
	tx->audio_owned = false;
	tx->audio->stop();
}

static bool claim(void *ctx, uint8_t mode)
{
	radio2_pcm_tx_t *tx = ctx;
	return tx->claim(tx->ctx, mode);
}

static void release(void *ctx, bool abort)
{
	radio2_pcm_tx_t *tx = ctx;
	stop_audio(tx);
	tx->pending = tx->overflow = tx->ending = false;
	tx->release(tx->ctx, abort);
}

bool radio2_pcm_tx_prepare(radio2_pcm_tx_t *tx, const hal_audio_t *audio,
			  const hal_air_t *air, const air_profile_t *profile,
			  const radio2_tx_config_t *cfg, uint32_t now)
{
	if (!tx || tx->transport.tx.active || !cfg || !cfg->claim || !cfg->release ||
	    !audio || !audio->start || !audio->stop ||
	    (cfg->mode != RADIO_MODE_M17 && cfg->mode != RADIO_MODE_DSTAR)) return false;
	tx->audio = audio;
	tx->claim = cfg->claim;
	tx->release = cfg->release;
	tx->ctx = cfg->ctx;
	radio2_tx_config_t framer = *cfg;
	framer.ctx = tx;
	framer.claim = claim;
	framer.release = release;
	if (!radio2_tx_air_prepare(&tx->transport, air, profile, &framer, now)) return false;
	if (!tx->audio->start(capture, tx)) {
		radio2_pcm_tx_abort(tx);
		return false; // release may have reused tx
	}
	tx->audio_owned = true;
	return true;
}

bool radio2_pcm_tx_started(radio2_pcm_tx_t *tx, uint32_t now)
{
	return radio2_tx_air_started(&tx->transport, now);
}

void radio2_pcm_tx_event(radio2_pcm_tx_t *tx, const air_event_t *event)
{
	radio2_tx_air_event(&tx->transport, event);
}

radio2_tx_result_t radio2_pcm_tx_service(radio2_pcm_tx_t *tx, uint32_t now)
{
	if (tx->overflow) {
		radio2_pcm_tx_abort(tx);
		return R2_TX_FAILED;
	}
	// The owner can poll while the transport is still being primed.
	// Failure and cancellation must still release the claim immediately.
	if (tx->transport.tx.active && !tx->transport.started && !tx->transport.failed)
		return R2_TX_WAIT;
	const bool input = tx->pending || (tx->ending && !tx->transport.tx.draining);
	const radio2_tx_result_t result = radio2_tx_air_service(&tx->transport, now, input,
		tx->pending ? tx->mic : NULL, tx->ending);
	if (result == R2_TX_ACCEPTED || result == R2_TX_DRAIN) tx->pending = false;
	return result;
}

void radio2_pcm_tx_end(radio2_pcm_tx_t *tx)
{
	if (!tx->transport.tx.active) return;
	if (!tx->transport.started) {
		radio2_pcm_tx_abort(tx);
		return;
	}
	tx->ending = true;
	stop_audio(tx);
}

void radio2_pcm_tx_abort(radio2_pcm_tx_t *tx)
{
	radio2_tx_abort(&tx->transport.tx);
}
