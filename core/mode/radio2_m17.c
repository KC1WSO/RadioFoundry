// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// Bounded real M17 Radio-mode/audio receive service (radio2_m17.h).
#include "radio2_m17.h"

#include "config.h"
#include <string.h>

#if !CONFIG_MODE_PACK
#error "radio2_m17.c requires CONFIG_MODE_PACK=y"
#endif

_Static_assert(AUDIO_BLOCK_SAMPLES == M17_RX_VOICE_CODEC_SAMPLES,
	       "M17 20 ms Codec 2 frame must match hal_audio 20 ms block");

static void restore_fm(radio2_m17_service_t *svc)
{
	if (svc->cfg.restore_fm != NULL) {
		svc->cfg.restore_fm(svc->cfg.ctx);
	}
	svc->restores_fm++;
}

#if RT4D_R2_SHARED_RX
// The stream lives only from successful acquisition to close, before
// the inactive mode controller is reinitialized. Keep it outside Codec 2.
#define stream_of(s) ((m17_rx_stream_t *)((uint8_t *)(s)->mem.mem.segs[2] + RADIO2_M17_ARENA3))
#else
#define stream_of(s) (&(s)->rx)
#endif

static void close_now(radio2_m17_service_t *svc, bool restore)
{
	if (svc->audio_started) {
		if (svc->cfg.audio->stop != NULL) {
			svc->cfg.audio->stop();
		}
		svc->audio_started = false;
	}
	svc->rx_hint = (radio2_rx_hint_t){0};
	svc->playing = false;
	svc->d106_ticks = 0;
	if (svc->speaker_on) {
		if (svc->cfg.audio->speaker_pcm != NULL) {
			svc->cfg.audio->speaker_pcm(false);
		}
		svc->speaker_on = false;
	}
	m17_rx_voice_close(&svc->voice);
	if (svc->mem_owned) {
		m17_rx_stream_reset(stream_of(svc));
		if (svc->cfg.mem_release != NULL) {
			svc->cfg.mem_release(&svc->mem, svc->cfg.ctx);
		}
		svc->mem_owned = false;
	}
	memset(&svc->mem, 0, sizeof(svc->mem));
	memset(&svc->backend, 0, sizeof(svc->backend));
	svc->active = false;
	svc->pending_release = false;
	if (restore) {
		restore_fm(svc);
	}
}

static bool profile_admits_m17(const radio2_m17_service_t *svc)
{
	return mode_profile_allows_pack(svc->cfg.profile, MODE_PACK_ID_M17);
}

static bool busy_now(const radio2_m17_service_t *svc)
{
	return svc->cfg.busy != NULL && svc->cfg.busy(svc->cfg.ctx);
}

bool radio2_m17_call_active(const radio2_m17_service_t *svc)
{
	if (svc == NULL || !svc->ready || !svc->active) {
		return false;
	}
	return svc->voice.active || svc->voice.q_count != 0u ||
	       stream_of(svc)->stream.have_lsf || stream_of(svc)->stream.frames_received != 0u ||
	       stream_of(svc)->late.have_mask != 0u;
}

static void on_stream_event(const m17_rx_stream_event_t *ev, void *ctx)
{
	radio2_m17_service_t *svc = (radio2_m17_service_t *)ctx;
	m17_rx_voice_result_t info;

	svc->events++;
	if (ev->stage == M17_RX_STREAM_STAGE_LSF) {
		svc->lsf_events++;
	} else if (ev->stage == M17_RX_STREAM_STAGE_FRAME) {
		svc->frame_events++;
	} else if (ev->stage == M17_RX_STREAM_STAGE_MISS) {
		svc->miss_events++;
	}
	bool first = !svc->voice.have_seq;
	if (m17_rx_voice_event_queued(&svc->voice, ev, &info) != M17_RX_VOICE_OK ||
	    ev->stage == M17_RX_STREAM_STAGE_LSF || ev->status == M17_ERR_TIMEOUT) {
		svc->rx_hint = (radio2_rx_hint_t){0};
		svc->playing = svc->prime_playout = false;
	}
	if (first && svc->voice.have_seq)
		svc->prime_playout = svc->cfg.d106_clock && !ev->end_of_stream;
}

static void audio_block(const int16_t *mic, int16_t *spk, void *ctx)
{
	radio2_m17_service_t *svc = (radio2_m17_service_t *)ctx;
	uint32_t nonzero = 0u;
	int32_t peak = 0;

	(void)mic;
	memset(spk, 0, AUDIO_BLOCK_SAMPLES * sizeof(int16_t));
	// A 40 ms frame can finish 60 ms after its predecessor in 30 ms
	// D106 batches. Hold one tick at call start unless already buffered.
	svc->playing = (!svc->prime_playout || svc->voice.q_count != 1u) &&
		       m17_rx_voice_audio_block(&svc->voice, spk);
	svc->rx_hint.pending |= svc->playing;
	// The hardware clock runs even on an idle carrier. Open the PCM route
	// on the first decoded block, before the HAL queues that same block.
	if (svc->playing && !svc->speaker_on) {
		svc->cfg.audio->speaker_pcm(true);
		svc->speaker_on = true;
	}
	svc->prime_playout = false;
	for (unsigned i = 0u; i < AUDIO_BLOCK_SAMPLES; i++) {
		int32_t v = spk[i];

		if (v != 0) {
			nonzero++;
		}
		if (v < 0) {
			v = -v;
		}
		if (v > peak) {
			peak = v;
		}
	}
	svc->blocks_decoded++;
	svc->samples_decoded += AUDIO_BLOCK_SAMPLES;
	if (nonzero > 8u) {
		svc->pcm_nonzero_blocks++;
	} else {
		svc->pcm_zero_blocks++;
	}
	if (peak > svc->pcm_peak) {
		svc->pcm_peak = peak;
	}
	if (svc->cfg.pcm_cb != NULL) {
		svc->cfg.pcm_cb(spk, svc->cfg.pcm_ctx);
	}
}

bool radio2_m17_init(radio2_m17_service_t *svc, const radio2_m17_config_t *cfg)
{
	if (svc == NULL || cfg == NULL) {
		return false;
	}
	memset(svc, 0, sizeof(*svc));
	if (cfg->busy == NULL || cfg->audio == NULL || cfg->audio->start == NULL ||
	    cfg->audio->stop == NULL || cfg->audio->speaker_pcm == NULL ||
	    cfg->mem_acquire == NULL || cfg->mem_release == NULL ||
	    cfg->policy > MODE_PACK_POLICY_SELECTED) {
		return false;
	}
	svc->cfg = *cfg;
	svc->cfg.profile = mode_profile_normalize(cfg->profile);
	svc->ready = true;
	return true;
}

void radio2_m17_set_profile(radio2_m17_service_t *svc, uint8_t profile)
{
	if (svc == NULL || !svc->ready) {
		return;
	}
	profile = mode_profile_normalize(profile);
	if (profile == svc->cfg.profile) {
		return;
	}
	svc->cfg.profile = profile;
	if (!svc->active || profile_admits_m17(svc)) {
		return;
	}
	if (radio2_m17_call_active(svc) || busy_now(svc)) {
		svc->pending_release = true;
		svc->release_busy_defers++;
		return;
	}
	svc->profile_releases++;
	close_now(svc, true);
}

radio2_m17_result_t radio2_m17_open(radio2_m17_service_t *svc, uint32_t now_ms)
{
	if (svc == NULL || !svc->ready) {
		return RADIO2_M17_UNAVAILABLE;
	}
	if (svc->active) {
		return RADIO2_M17_OK;
	}
	if (!profile_admits_m17(svc)) {
		svc->profile_denials++;
		restore_fm(svc);
		return RADIO2_M17_UNAVAILABLE;
	}
	if (busy_now(svc)) {
		svc->busy_defers++;
		return RADIO2_M17_BUSY;
	}
	mode_pack_action_t action = mode_pack_channel_action((mode_pack_policy_t)svc->cfg.policy,
							     svc->cfg.installed, svc->cfg.enabled,
							     MODE_PACK_ID_M17, false);
	if (action == MODE_PACK_ACT_DEFER) {
		svc->busy_defers++;
		return RADIO2_M17_BUSY;
	}
	if (action != MODE_PACK_ACT_LOAD) {
		restore_fm(svc);
		return RADIO2_M17_UNAVAILABLE;
	}
	memset(&svc->mem, 0, sizeof(svc->mem));
	if (!svc->cfg.mem_acquire(&svc->mem, svc->cfg.ctx)) {
		svc->activate_failures++;
		restore_fm(svc);
		return RADIO2_M17_FAILED;
	}
#if RT4D_R2_SHARED_RX
	if (svc->mem.mem.nseg != 3 || !svc->mem.mem.segs[2] ||
	    (uintptr_t)svc->mem.mem.segs[2] % _Alignof(m17_rx_stream_t) ||
	    svc->mem.mem.lens[2] < RADIO2_M17_ARENA3 + sizeof(m17_rx_stream_t)) {
		svc->cfg.mem_release(&svc->mem, svc->cfg.ctx);
		svc->activate_failures++;
		restore_fm(svc);
		return RADIO2_M17_FAILED;
	}
	svc->mem.mem.lens[2] = RADIO2_M17_ARENA3;
#endif
	svc->mem_owned = true;
	m17_rx_voice_lean_backend_init(&svc->backend, &svc->mem.mem);
	if (!m17_rx_stream_init(stream_of(svc), on_stream_event, svc) ||
	    m17_rx_voice_init(&svc->voice, &svc->backend.ops) != M17_RX_VOICE_OK) {
		close_now(svc, false);
		svc->activate_failures++;
		restore_fm(svc);
		return RADIO2_M17_FAILED;
	}
	if (!svc->cfg.audio->start(audio_block, svc)) {
		close_now(svc, false);
		svc->activate_failures++;
		restore_fm(svc);
		return RADIO2_M17_FAILED;
	}
	svc->audio_started = true;
	if (!svc->cfg.d106_clock) {
		svc->cfg.audio->speaker_pcm(true);
		svc->speaker_on = true;
	}
	svc->active = true;
	svc->pending_release = false;
	svc->last_feed_ms = now_ms;
	svc->opens_ok++;
	return RADIO2_M17_OK;
}

__attribute__((noinline)) size_t radio2_m17_push_dibits(radio2_m17_service_t *svc, const uint8_t *packed_dibits,
			      size_t n_symbols, uint32_t now_ms)
{
	size_t n;

	if (svc == NULL || !svc->ready || !svc->active ||
	    (packed_dibits == NULL && n_symbols != 0u)) {
		return 0u;
	}
	// D106 can continue with noise after an interrupted transmission.
	// Count completed frames rather than raw symbols as stream activity.
	uint32_t events = svc->events;
	n = m17_rx_stream_push_dibits(stream_of(svc), packed_dibits, n_symbols);
	if (svc->events != events) {
		svc->last_feed_ms = now_ms;
	}
	return n;
}

void radio2_m17_gap(radio2_m17_service_t *svc)
{
	if (svc && svc->active) m17_rx_stream_gap(stream_of(svc));
}

void radio2_m17_abort_rx(radio2_m17_service_t *svc)
{
	if (svc && svc->active) close_now(svc, true);
}

radio2_m17_result_t radio2_m17_release(radio2_m17_service_t *svc, bool restore)
{
	if (svc == NULL || !svc->ready) {
		return RADIO2_M17_UNAVAILABLE;
	}
	if (!svc->active) {
		svc->pending_release = false;
		return RADIO2_M17_OK;
	}
	if (radio2_m17_call_active(svc) || busy_now(svc)) {
		svc->pending_release = true;
		svc->release_busy_defers++;
		return RADIO2_M17_BUSY;
	}
	close_now(svc, restore);
	return RADIO2_M17_OK;
}

bool radio2_m17_tick(radio2_m17_service_t *svc, uint32_t now_ms)
{
	if (svc == NULL || !svc->ready || !svc->active) {
		return false;
	}
	uint32_t age = now_ms - svc->last_feed_ms;
	m17_stream_rx_t *rx = &stream_of(svc)->stream;
	// EOS clears the stream before the last two PCM blocks play.
	// If the clock stops there, normal miss handling cannot expire
	// the queue. Leave the final frame timestamp anchored until drain.
	if (svc->cfg.d106_clock && !rx->have_lsf && !rx->frames_received &&
	    (svc->playing || svc->voice.q_count)) {
		if (age >= 6u * RADIO2_M17_FRAME_MS && !svc->d106_ticks) {
			if (svc->voice.q_count) {
				m17_rx_voice_discard(&svc->voice);
				svc->timeout_events++;
			}
			svc->playing = svc->prime_playout = false;
			svc->rx_hint = (radio2_rx_hint_t){0};
		}
	} else if (age >= RADIO2_M17_FRAME_MS) {
		svc->last_feed_ms = now_ms;
		if (m17_rx_stream_miss(stream_of(svc)) == M17_ERR_TIMEOUT) {
			svc->timeout_events++;
		}
	}
	if (!profile_admits_m17(svc)) {
		svc->pending_release = true;
	}
	if (!svc->pending_release) {
		return false;
	}
	if (radio2_m17_call_active(svc) || busy_now(svc)) {
		svc->release_busy_defers++;
		return false;
	}
	if (!profile_admits_m17(svc)) {
		svc->profile_releases++;
	}
	close_now(svc, true);
	return true;
}
