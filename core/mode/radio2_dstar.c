// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// Radio 2 D-STAR working-set pack binding (radio2_dstar.h).
#include "radio2_dstar.h"

#include <string.h>

_Static_assert(sizeof(radio2_dstar_pack_t) == RADIO2_DSTAR_WINDOW_BYTES,
	       "D-STAR pack window descriptor size");
_Static_assert(sizeof(dstar_rx_voice_t) >= RADIO2_DSTAR_VOICE_STATE_BYTES,
	       "D-STAR voice state is smaller than the canonical ABI size");
_Static_assert(sizeof(dstar_rx_voice_mem_t) == RADIO2_DSTAR_CODEC_MEM_BYTES,
	       "D-STAR codec working set size mismatch");

void radio2_dstar_pack_default(radio2_dstar_pack_t *p)
{
	if (p == NULL) {
		return;
	}
	memset(p, 0, sizeof(*p));
	p->magic = RADIO2_DSTAR_PACK_MAGIC;
	p->header_size = (uint16_t)sizeof(*p);
	p->api_version = RADIO2_DSTAR_PACK_API;
	p->mode_id = MODE_PACK_ID_DSTAR;
	p->flags = RADIO2_DSTAR_FLAG_VOICE;
	p->polarity = DSTAR_POLARITY_NORMAL;
	p->queue_depth = DSTAR_RX_VOICE_QUEUE;
	p->entry_id = RADIO2_DSTAR_ENTRY_VOICE_AUDIO;
	p->audio_block_samples = MBE_FRAME_LEN;
	p->voice_state_bytes = RADIO2_DSTAR_VOICE_STATE_BYTES;
	p->codec_mem_bytes = RADIO2_DSTAR_CODEC_MEM_BYTES;
	memcpy(p->mode_name, "D-STAR", 6u);
	memcpy(p->codec_name, "MBE2400", 7u);
}

static bool pack_valid(const radio2_dstar_pack_t *p)
{
	static const char mode_name[16] = "D-STAR";
	static const char codec_name[16] = "MBE2400";

	if (p == NULL) {
		return false;
	}
	if (p->magic != RADIO2_DSTAR_PACK_MAGIC || p->header_size != sizeof(*p) ||
	    p->api_version != RADIO2_DSTAR_PACK_API || p->mode_id != MODE_PACK_ID_DSTAR ||
	    p->flags != RADIO2_DSTAR_FLAG_VOICE || p->polarity > DSTAR_POLARITY_INVERTED ||
	    p->queue_depth != DSTAR_RX_VOICE_QUEUE ||
	    p->entry_id != RADIO2_DSTAR_ENTRY_VOICE_AUDIO ||
	    p->audio_block_samples != MBE_FRAME_LEN ||
	    p->voice_state_bytes != RADIO2_DSTAR_VOICE_STATE_BYTES ||
	    p->codec_mem_bytes != RADIO2_DSTAR_CODEC_MEM_BYTES) {
		return false;
	}
	if (memcmp(p->mode_name, mode_name, sizeof(mode_name)) != 0 ||
	    memcmp(p->codec_name, codec_name, sizeof(codec_name)) != 0) {
		return false;
	}
	for (size_t i = 0u; i < sizeof(p->reserved); i++) {
		if (p->reserved[i] != 0u) {
			return false;
		}
	}
	return true;
}

static bool profile_admits_dstar(const radio2_dstar_service_t *svc)
{
	return mode_profile_allows_pack(svc->cfg.profile, MODE_PACK_ID_DSTAR);
}

static void audio_stop(radio2_dstar_service_t *svc)
{
	if (svc->audio_started) {
		if (svc->cfg.audio->stop != NULL) {
			svc->cfg.audio->stop();
		}
		svc->audio_started = false;
	}
	svc->rx_hint = (radio2_rx_hint_t){0};
	svc->playing = false;
	if (svc->speaker_on) {
		if (svc->cfg.audio->speaker_pcm != NULL) {
			svc->cfg.audio->speaker_pcm(false);
		}
		svc->speaker_on = false;
	}
}

static void release_mem(radio2_dstar_service_t *svc)
{
	if (svc->mem_owned && svc->cfg.mem_release != NULL) {
		svc->cfg.mem_release(svc->cfg.ctx);
	}
	svc->mem_owned = false;
	svc->codec_mem = svc->cfg.codec_mem; // keep fixed caller storage available for retry
}

static void stop_rx_audio(radio2_dstar_service_t *svc)
{
	audio_stop(svc);
	if (svc->rx_active) {
		dstar_rx_voice_reset(&svc->rx);
		svc->rx_active = false;
	}
#if CONFIG_DSTAR_D107
	if (svc->meter) {
		if (svc->meter->outstanding) svc->meter->cancelled++;
		svc->meter->outstanding = false;
		svc->meter = NULL;
	}
	dstar_d107_reset(&svc->samples, NULL);
	svc->sample_input = false;
	svc->sample_offset = 0;
#endif
	svc->pack_bound = false;
}

static bool r2_stop_radio(void *ctx)
{
	radio2_dstar_service_t *svc = (radio2_dstar_service_t *)ctx;

	stop_rx_audio(svc);
	return true;
}

static bool ram_source_read(void *ctx, uint32_t offset, void *out, uint32_t len)
{
	const radio2_dstar_service_t *svc = (const radio2_dstar_service_t *)ctx;

	if (svc->cfg.ram_pack == NULL || offset > svc->cfg.ram_pack_len ||
	    len > svc->cfg.ram_pack_len - offset) {
		return false;
	}
	memcpy(out, svc->cfg.ram_pack + offset, len);
	return true;
}

static bool r2_activate_window(uint8_t mode, uint8_t *window, size_t len, void *ctx)
{
	radio2_dstar_service_t *svc = (radio2_dstar_service_t *)ctx;

	svc->pack_bound = false;
	if (mode != MODE_PACK_ID_DSTAR || window == NULL || window != svc->window ||
	    len != sizeof(radio2_dstar_pack_t)) {
		svc->activate_failures++;
		return false;
	}
	const radio2_dstar_pack_t *p = (const radio2_dstar_pack_t *)window;

	if (!pack_valid(p)) {
		svc->activate_failures++;
		return false;
	}
	// Publish the ABI only after every descriptor field, size and reserved byte checks out.
	svc->active_polarity = p->polarity;
	svc->pack_bound = true;
	return true;
}

static void r2_audio_block(const int16_t *mic, int16_t *spk, void *ctx)
{
	radio2_dstar_service_t *svc = (radio2_dstar_service_t *)ctx;
	int32_t peak = 0;
	int64_t energy = 0;
	uint32_t nonzero = 0u;

#if CONFIG_DSTAR_D107
	radio2_dstar_meter_t *m = svc->meter;
	uint32_t start = m ? m->cycles(m->ctx) : 0;
#endif
	uint32_t played = svc->rx.stats.frames_played, bad = svc->rx.stats.frames_bad;
	dstar_rx_voice_audio_block(mic, spk, &svc->rx);
	svc->playing = svc->rx.stats.frames_played != played && svc->rx.stats.frames_bad == bad;
	svc->rx_hint.pending |= svc->playing;
#if CONFIG_DSTAR_D107
	// D107 supplies clock ticks even on an empty channel. Keep them
	// local until the decoder admits voice. Preserve muted FEC slots
	// inside the call and drain the final word before closing the route.
	if (svc->sample_input) {
		bool send = svc->playing || (svc->speaker_on &&
			    (svc->rx.call_active || svc->rx.stats.frames_played != played));
		if (send != svc->speaker_on) {
			svc->cfg.audio->speaker_pcm(send);
			svc->speaker_on = send;
		}
	}
#endif
	for (unsigned i = 0u; i < MBE_FRAME_LEN; i++) {
		int32_t v = spk[i];

		energy += (int64_t)v * v;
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
	if (nonzero > 8u) {
		svc->pcm_nonzero_blocks++;
		if (!svc->first_audio_seen) {
			svc->first_audio_seen = true;
			svc->first_audio_record = svc->records_pushed;
			svc->first_audio_block = svc->blocks_decoded;
		}
	}
	if (peak > svc->pcm_peak) {
		svc->pcm_peak = peak;
	}
	svc->pcm_energy += (uint64_t)energy;
	if (svc->cfg.pcm_cb != NULL) {
		svc->cfg.pcm_cb(spk, svc->cfg.pcm_ctx);
	}
#if CONFIG_DSTAR_D107
	if (m) {
		uint32_t end = m->cycles(m->ctx);
		if (end-start > m->max_audio_cycles) m->max_audio_cycles = end-start;
		m->produced++;
		if (!m->outstanding) m->unscheduled++;
		else if ((int32_t)(end-m->deadline) > 0) m->late++;
		m->outstanding = false;
	}
#endif
}

static void r2_start_radio(uint8_t mode, void *ctx)
{
	radio2_dstar_service_t *svc = (radio2_dstar_service_t *)ctx;
	dstar_rx_config rcfg;

	if (mode != MODE_PACK_ID_DSTAR || !svc->pack_bound || !profile_admits_dstar(svc) ||
	    !svc->loader.active_loaded || svc->codec_mem == NULL) {
		return;
	}
	dstar_rx_config_default(&rcfg);
	rcfg.polarity = (dstar_polarity)svc->active_polarity;
	if (!dstar_rx_voice_init(&svc->rx, svc->codec_mem, &rcfg, NULL, NULL)) {
		return;
	}
	svc->rx_active = true;
#if CONFIG_DSTAR_D107
	svc->sample_input = false;
	svc->sample_offset = 0;
	svc->erased_records = 0;
#endif
	svc->records_pushed = 0u;
	svc->symbols_pushed = 0u;
	svc->blocks_decoded = 0u;
	svc->pcm_nonzero_blocks = 0u;
	svc->first_audio_record = 0u;
	svc->first_audio_block = 0u;
	svc->first_audio_seen = false;
	svc->pcm_peak = 0;
	svc->pcm_energy = 0u;
	if (svc->cfg.audio->start != NULL && svc->cfg.audio->start(r2_audio_block, svc)) {
		svc->audio_started = true;
		if (svc->cfg.audio->speaker_pcm != NULL) {
			svc->cfg.audio->speaker_pcm(true);
			svc->speaker_on = true;
		}
	} else {
		svc->audio_start_failures++;
		return;
	}
	svc->opens_ok++;
}

static void r2_fallback_radio(void *ctx)
{
	radio2_dstar_service_t *svc = (radio2_dstar_service_t *)ctx;

	stop_rx_audio(svc);
	release_mem(svc);
}

bool radio2_dstar_init(radio2_dstar_service_t *svc, const radio2_dstar_config_t *cfg)
{
	if (svc == NULL || cfg == NULL) {
		return false;
	}
	memset(svc, 0, sizeof(*svc));
	if (cfg->audio == NULL || cfg->audio->start == NULL ||
	    cfg->audio->stop == NULL || cfg->audio->speaker_pcm == NULL || cfg->busy == NULL ||
	    (cfg->codec_mem == NULL && cfg->mem_acquire == NULL) ||
	    cfg->policy > MODE_PACK_POLICY_SELECTED) {
		return false;
	}
	mode_storage_t probe;
	bool slot = cfg->flash != NULL && cfg->slot_length >= MODE_PACK_HEADER_SIZE &&
		    mode_storage_open(&probe, cfg->flash, cfg->slot_address, cfg->slot_length);
	bool ram = cfg->ram_pack != NULL && cfg->ram_pack_len >= MODE_PACK_HEADER_SIZE;
	if (!slot && !ram) {
		return false;	// fail closed: no reserved flash slot and no explicit RAM/read-only pack
	}
	svc->cfg = *cfg;
	svc->cfg.profile = mode_profile_normalize(cfg->profile);
	svc->codec_mem = cfg->codec_mem;
	if (slot && !mode_storage_open(&svc->slot, svc->cfg.flash, svc->cfg.slot_address, svc->cfg.slot_length)) {
		return false;
	}
	mode_loader_ops_t ops = {
		.stop_radio = r2_stop_radio,
		.start_radio = r2_start_radio,
		.fallback_radio = r2_fallback_radio,
		.activate_window = r2_activate_window,
		.ctx = svc,
	};
	mode_loader_init(&svc->loader, &ops, RADIO2_DSTAR_PACK_API, RADIO2_DSTAR_WINDOW_BYTES);
	svc->ready = true;
	return true;
}

void radio2_dstar_set_profile(radio2_dstar_service_t *svc, uint8_t profile)
{
	if (svc != NULL && svc->ready) {
		// Admission state for the next explicit open only; no reload or audio change.
		svc->cfg.profile = mode_profile_normalize(profile);
	}
}

radio2_dstar_result_t radio2_dstar_open(radio2_dstar_service_t *svc)
{
	if (svc == NULL || !svc->ready) {
		return RADIO2_DSTAR_UNAVAILABLE;
	}
	if (!profile_admits_dstar(svc)) {
		svc->profile_denials++;
		return RADIO2_DSTAR_UNAVAILABLE;
	}
	if ((svc->cfg.installed & MODE_PACK_BIT(MODE_PACK_ID_DSTAR)) == 0u) {
		return RADIO2_DSTAR_UNAVAILABLE;
	}
	bool busy = svc->cfg.busy(svc->cfg.ctx);
	mode_pack_action_t action = mode_pack_channel_action((mode_pack_policy_t)svc->cfg.policy,
							     svc->cfg.installed, svc->cfg.enabled,
							     MODE_PACK_ID_DSTAR, busy);
	if (action == MODE_PACK_ACT_DEFER) {
		svc->busy_defers++;
		(void)mode_loader_load_source(&svc->loader, MODE_PACK_ID_DSTAR, &svc->slot.source,
					      svc->window, (uint32_t)sizeof(svc->window), true);
		return RADIO2_DSTAR_BUSY;
	}
	if (action != MODE_PACK_ACT_LOAD) {
		return RADIO2_DSTAR_UNAVAILABLE;
	}
	if (svc->codec_mem == NULL) {
		if (svc->cfg.mem_acquire == NULL) {
			return RADIO2_DSTAR_UNAVAILABLE;
		}
		dstar_rx_voice_mem_t *mem = svc->cfg.mem_acquire(svc->cfg.ctx);
		if (mem == NULL) {
			svc->activate_failures++;
			return RADIO2_DSTAR_FAILED;
		}
		svc->codec_mem = mem;
		svc->mem_owned = true;
	}
	mode_pack_source_t source;
	if (svc->slot.source.read != NULL) {
		source = svc->slot.source;
	} else {
		source = (mode_pack_source_t){ .read = ram_source_read, .ctx = svc,
					       .size = svc->cfg.ram_pack_len };
	}
	mode_pack_error_t err = mode_loader_load_source(&svc->loader, MODE_PACK_ID_DSTAR,
							&source, svc->window,
							(uint32_t)sizeof(svc->window), false);
	if (err == MODE_PACK_OK) {
		// The loader's void start callback cannot report an audio refusal.
		// Unload our receiver without stopping another stream's callback.
		if (!svc->rx_active || !svc->audio_started) {
			(void)radio2_dstar_close(svc);
			return RADIO2_DSTAR_FAILED;
		}
		return RADIO2_DSTAR_OK;
	}
	if (!svc->loader.active_loaded) {
		release_mem(svc);
	}
	return err == MODE_PACK_ERR_BUSY ? RADIO2_DSTAR_BUSY : RADIO2_DSTAR_FAILED;
}

size_t radio2_dstar_push_dibits(radio2_dstar_service_t *svc, const uint8_t *packed_dibits,
				size_t n_symbols)
{
	if (svc == NULL || !svc->ready || !svc->rx_active || !svc->pack_bound ||
	    !svc->loader.active_loaded || svc->loader.active_mode != MODE_PACK_ID_DSTAR ||
	    (packed_dibits == NULL && n_symbols != 0u)) {
		return 0u;
	}
#if CONFIG_DSTAR_D107
	if (svc->sample_input) return 0;
#endif
	svc->records_pushed++;
	size_t n = dstar_rx_voice_push_dibits(&svc->rx, packed_dibits, n_symbols);

	svc->symbols_pushed += (uint32_t)n;
	return n;
}

mode_pack_error_t radio2_dstar_close(radio2_dstar_service_t *svc)
{
	if (svc == NULL || !svc->ready) {
		return MODE_PACK_ERR_MODE;
	}
	mode_pack_error_t err = mode_loader_load(&svc->loader, MODE_PACK_ID_NONE, NULL, 0u, false);
	if (err == MODE_PACK_OK) {
		release_mem(svc);
	}
	return err;
}

#if CONFIG_DSTAR_D107
static bool samples_ready(const radio2_dstar_service_t *svc)
{
	return svc && svc->ready && svc->rx_active && svc->audio_started &&
	       svc->pack_bound && svc->loader.active_loaded &&
	       svc->loader.active_mode == MODE_PACK_ID_DSTAR && svc->codec_mem &&
	       svc->active_polarity == DSTAR_POLARITY_NORMAL;
}

bool radio2_dstar_sample_begin(radio2_dstar_service_t *svc)
{
	if (!samples_ready(svc) || svc->sample_input || svc->records_pushed ||
	    svc->rx.call_active || svc->rx.q_count) return false;
	dstar_d107_reset(&svc->samples, &svc->rx);
	svc->sample_input = true;
	if (svc->speaker_on) {
		svc->cfg.audio->speaker_pcm(false);
		svc->speaker_on = false;
	}
	return true;
}

bool radio2_dstar_meter_attach(radio2_dstar_service_t *svc, radio2_dstar_meter_t *meter,
				uint32_t (*cycles)(void *), void *ctx)
{
	if (!samples_ready(svc) || !svc->sample_input || svc->meter || !cycles || !meter) return false;
	*meter = (radio2_dstar_meter_t){ .cycles = cycles, .ctx = ctx };
	svc->meter = meter;
	return true;
}

bool radio2_dstar_audio_due(radio2_dstar_service_t *svc, uint32_t deadline_cycles)
{
	if (!samples_ready(svc) || !svc->meter) return false;
	radio2_dstar_meter_t *m = svc->meter;
	if (m->outstanding) m->missed++;
	m->deadline = deadline_cycles;
	m->due++;
	m->outstanding = true;
	return true;
}

bool radio2_dstar_sample_step(radio2_dstar_service_t *svc, const uint8_t *payload,
			      size_t length, bool *complete)
{
	if (!complete) return false;
	*complete = false;
	if (!samples_ready(svc) || !svc->sample_input || !payload ||
	    length != RADIO2_DSTAR_SAMPLE_BYTES) return false;
	radio2_dstar_meter_t *m = svc->meter;
	uint32_t start = m ? m->cycles(m->ctx) : 0;
	size_t n;
	if (!dstar_d107_step(&svc->samples, &svc->rx, payload + svc->sample_offset,
			      length - svc->sample_offset, &n)) return false;
	if (!svc->rx.header_valid || svc->rx.priming) svc->rx_hint = (radio2_rx_hint_t){0};
	svc->sample_offset += (uint16_t)n;
	if (svc->sample_offset == length && !dstar_d107_pending(&svc->samples)) {
		svc->sample_offset = 0;
		svc->records_pushed++;
		*complete = true;
	}
	if (m) {
		uint32_t elapsed = m->cycles(m->ctx)-start;
		if (elapsed > m->max_service_cycles) m->max_service_cycles = elapsed;
		m->service_calls++;
	}
	return true;
}

bool radio2_dstar_sample_gap(radio2_dstar_service_t *svc, uint32_t missing)
{
	if (!samples_ready(svc) || !svc->sample_input) return false;
	svc->rx_hint = (radio2_rx_hint_t){0};
	svc->playing = false;
	svc->erased_records += missing;
	svc->sample_offset = 0;
	dstar_d107_reset(&svc->samples, &svc->rx);
	return true;
}
#endif
