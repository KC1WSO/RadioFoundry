// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// Radio 2 YSF working-set pack binding (radio2_ysf.h).
#include "radio2_ysf.h"
#if defined(YSF_D107_PLAYOUT) && YSF_D107_PLAYOUT
#include "radio2_ysf_slots.h"
#endif

#include <string.h>
#if defined(YSF_MODEM_SINK) && YSF_MODEM_SINK
#include "dmr/ambe/ambeFec.h"
#endif
// A modem-only build can omit the optional software codec callbacks.
#ifndef R2_YSF_TARGET_SINK_ONLY
#define R2_YSF_TARGET_SINK_ONLY 0
#endif

_Static_assert(sizeof(radio2_ysf_pack_t) == RADIO2_YSF_WINDOW_BYTES,
	       "YSF pack window descriptor size");

#if defined(YSF_MODEM_SINK) && YSF_MODEM_SINK
static bool frame_sink_valid(const radio2_ysf_frame_sink_t *sink)
{
	return sink != NULL && sink->open != NULL && sink->close != NULL &&
	       sink->begin != NULL && sink->frame != NULL && sink->end != NULL;
}

static bool frame_sink_mode(const radio2_ysf_service_t *svc)
{
	return svc->cfg.frame_sink != NULL;
}

#if defined(YSF_D107_PLAYOUT) && YSF_D107_PLAYOUT
// One radio-task owner. Open/close and the memory loan belong to the pack
// service. Only the slot adapter owns begin/frame/end in timed sessions.
static void timed_end(radio2_ysf_service_t *svc)
{
	radio2_ysf_slots_end(&svc->slots);
	svc->sink_call = false;
	svc->call_active = false;
	svc->call_ended_pending = false;
}

bool radio2_ysf_timed_attach(radio2_ysf_service_t *svc)
{
	if (!svc || !svc->ready || !svc->rx_active || !svc->pack_bound ||
	    !svc->loader.active_loaded || svc->loader.active_mode != MODE_PACK_ID_YSF ||
	    !svc->mem_owned || !svc->mem || !svc->sink_open || !svc->audio_started ||
	    !mode_profile_allows_extended(svc->cfg.profile) || svc->records_pushed ||
	    svc->call_active || svc->sink_call || svc->call_ended_pending) return false;
	if (!svc->timed) {
		svc->slots = (radio2_ysf_slots_t){0};
		svc->timed = true;
	}
	return true;
}

bool radio2_ysf_timed_begin(radio2_ysf_service_t *svc)
{
	if (!radio2_ysf_timed_attach(svc)) return false;
	svc->sink_call = radio2_ysf_slots_begin(&svc->slots, &svc->cfg);
	svc->call_active = svc->sink_call;
	svc->sink_failed = !svc->sink_call;
	return svc->sink_call;
}

bool radio2_ysf_timed_push(radio2_ysf_service_t *svc, uint32_t first_ms, unsigned mask,
                          const uint8_t frames[5][9])
{
	if (!svc || !svc->timed || !svc->call_active || svc->call_ended_pending)
		return false;
	if (!radio2_ysf_slots_push(&svc->slots, first_ms, mask, frames)) return false;
	svc->frames_rx++;
	return true;
}

void radio2_ysf_timed_finish(radio2_ysf_service_t *svc, bool drain)
{
	if (!svc || !svc->timed || !svc->sink_call) return;
	if (drain && svc->slots.cursor < 5) svc->call_ended_pending = true;
	else timed_end(svc);
}

bool radio2_ysf_timed_poll(radio2_ysf_service_t *svc, uint32_t now_ms)
{
	if (!svc || !svc->timed || !svc->sink_call) return false;
	bool sent = radio2_ysf_slots_service(&svc->slots, now_ms, NULL);
	if (sent) svc->blocks_decoded++;
	if (!svc->slots.cfg) {
		svc->sink_failed = true;
		timed_end(svc);
	} else if (svc->call_ended_pending && svc->slots.cursor == 5) {
		timed_end(svc);
	}
	return sent;
}
#endif

static void sink_end_call(radio2_ysf_service_t *svc, bool abort)
{
	if (!svc->sink_call) {
		return;
	}
	svc->cfg.frame_sink->end(svc->cfg.frame_sink_ctx);
	svc->sink_call = false;
	svc->call_ended_pending = false;
	(void)abort;
}

static void sink_close_session(radio2_ysf_service_t *svc)
{
#if defined(YSF_D107_PLAYOUT) && YSF_D107_PLAYOUT
	if (svc->timed) {
		timed_end(svc);
		svc->timed = false;
	}
#endif
	if (svc->sink_call) {
		sink_end_call(svc, true);
	}
	if (svc->sink_open && svc->cfg.frame_sink != NULL) {
		svc->cfg.frame_sink->close(svc->cfg.frame_sink_ctx);
	}
	svc->sink_open = false;
	svc->call_ended_pending = false;
	svc->sink_failed = false;
}
#endif

void radio2_ysf_pack_default(radio2_ysf_pack_t *p)
{
	if (p == NULL) {
		return;
	}
	memset(p, 0, sizeof(*p));
	p->magic = RADIO2_YSF_PACK_MAGIC;
	p->header_size = (uint16_t)sizeof(*p);
	p->api_version = RADIO2_YSF_PACK_API;
	p->mode_id = MODE_PACK_ID_YSF;
	p->flags = RADIO2_YSF_FLAG_VOICE;
	p->queue_depth = RADIO2_YSF_QUEUE;
	p->entry_id = RADIO2_YSF_ENTRY_VOICE_AUDIO;
	p->audio_block_samples = RADIO2_YSF_PCM_SAMPLES;
	p->voice_bits = RADIO2_YSF_VOICE_BITS;
	p->voice_bytes = RADIO2_YSF_VOICE_BYTES;
	p->sample_rate_hz = RADIO2_YSF_RATE_HZ;
	p->rx_state_bytes = (uint32_t)sizeof(radio2_ysf_mem_t);
	p->codec_state_bytes = 0u;	// external backend supplies its own state
	memcpy(p->mode_name, "YSF", 4u);
	memcpy(p->codec_name, "AMBE+2", 7u);
}

static bool pack_valid(const radio2_ysf_pack_t *p)
{
	static const char mode_name[16] = "YSF";
	static const char codec_name[16] = "AMBE+2";

	if (p == NULL) {
		return false;
	}
	if (p->magic != RADIO2_YSF_PACK_MAGIC || p->header_size != sizeof(*p) ||
	    p->api_version != RADIO2_YSF_PACK_API || p->mode_id != MODE_PACK_ID_YSF ||
	    p->flags != RADIO2_YSF_FLAG_VOICE || p->queue_depth != RADIO2_YSF_QUEUE ||
	    p->reserved0 != 0u || p->entry_id != RADIO2_YSF_ENTRY_VOICE_AUDIO ||
	    p->audio_block_samples != RADIO2_YSF_PCM_SAMPLES ||
	    p->voice_bits != RADIO2_YSF_VOICE_BITS || p->voice_bytes != RADIO2_YSF_VOICE_BYTES ||
	    p->sample_rate_hz != RADIO2_YSF_RATE_HZ ||
	    p->rx_state_bytes != (uint32_t)sizeof(radio2_ysf_mem_t) ||
	    p->codec_state_bytes != 0u) {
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

static bool profile_admits_ysf(const radio2_ysf_service_t *svc)
{
	return mode_profile_allows_pack(svc->cfg.profile, MODE_PACK_ID_YSF);
}

static void audio_stop(radio2_ysf_service_t *svc)
{
	if (svc->audio_started) {
		if (svc->cfg.audio->stop != NULL) {
			svc->cfg.audio->stop();
		}
		svc->audio_started = false;
	}
	if (svc->speaker_on) {
		if (svc->cfg.audio->speaker_pcm != NULL) {
			svc->cfg.audio->speaker_pcm(false);
		}
		svc->speaker_on = false;
	}
}

static void release_mem(radio2_ysf_service_t *svc)
{
	if (svc->mem_owned && svc->cfg.mem_release != NULL) {
		svc->cfg.mem_release(svc->cfg.ctx);
	}
	svc->mem_owned = false;
	svc->mem = NULL;
}

static void stop_engine(radio2_ysf_service_t *svc)
{
	audio_stop(svc);
#if defined(YSF_MODEM_SINK) && YSF_MODEM_SINK
	sink_close_session(svc);
#endif
	if (svc->rx_active && svc->mem != NULL) {
#if defined(YSF_D107_RX) && YSF_D107_RX
		// The timed owner may have overwritten the native parser pointers.
		// A new session always initializes them before admitting dibits.
		memset(&svc->mem->stream, 0, sizeof(svc->mem->stream));
#else
		ysf_rx_stream_reset(&svc->mem->stream);
#endif
	}
	svc->rx_active = false;
	svc->call_active = false;
	svc->pack_bound = false;
}

static bool r2_stop_radio(void *ctx)
{
	radio2_ysf_service_t *svc = (radio2_ysf_service_t *)ctx;

	stop_engine(svc);
	return true;
}

static void r2_fallback_radio(void *ctx)
{
	radio2_ysf_service_t *svc = (radio2_ysf_service_t *)ctx;

	stop_engine(svc);
	release_mem(svc);
}

static bool ram_source_read(void *ctx, uint32_t offset, void *out, uint32_t len)
{
	const radio2_ysf_service_t *svc = (const radio2_ysf_service_t *)ctx;

	if (svc->cfg.ram_pack == NULL || offset > svc->cfg.ram_pack_len ||
	    len > svc->cfg.ram_pack_len - offset) {
		return false;
	}
	memcpy(out, svc->cfg.ram_pack + offset, len);
	return true;
}

static bool r2_activate_window(uint8_t mode, uint8_t *window, size_t len, void *ctx)
{
	radio2_ysf_service_t *svc = (radio2_ysf_service_t *)ctx;

	svc->pack_bound = false;
	if (mode != MODE_PACK_ID_YSF || window == NULL || window != svc->window ||
	    len != sizeof(radio2_ysf_pack_t)) {
		svc->activate_failures++;
		return false;
	}
	if (!pack_valid((const radio2_ysf_pack_t *)window)) {
		svc->activate_failures++;
		return false;
	}
	svc->pack_bound = true;
	return true;
}

static void queue_clear(radio2_ysf_service_t *svc)
{
	if (svc->mem != NULL) {
		svc->mem->q_head = svc->mem->q_tail = svc->mem->q_count = 0u;
	}
}

static void queue_voice(radio2_ysf_service_t *svc, const uint8_t bits[49])
{
	radio2_ysf_mem_t *m = svc->mem;

	if (m == NULL || m->q_count >= RADIO2_YSF_QUEUE) {
		svc->voice_dropped++;
		return;
	}
	uint8_t packed[7] = { 0, 0, 0, 0, 0, 0, 0 };
	for (unsigned i = 0u; i < 49u; i++) {
		if (bits[i] & 1u) {
			packed[i >> 3] |= (uint8_t)(1u << (i & 7u));
		}
	}
	memcpy(m->queue[m->q_tail], packed, sizeof packed);
	m->q_tail = (uint8_t)((m->q_tail + 1u) % RADIO2_YSF_QUEUE);
	m->q_count++;
	svc->voice_queued++;
}

static void end_native_call(radio2_ysf_service_t *svc)
{
	svc->call_active = false;
#if defined(YSF_MODEM_SINK) && YSF_MODEM_SINK
	if (svc->sink_call) {
		if (svc->mem && svc->mem->q_count)
			svc->call_ended_pending = true;
		else
			sink_end_call(svc, false);
	}
#endif
}

void radio2_ysf_hard_gap(radio2_ysf_service_t *svc)
{
	if (!svc || !svc->rx_active || !svc->mem) return;
#if defined(YSF_D107_PLAYOUT) && YSF_D107_PLAYOUT
	if (svc->timed) return; // D107 owns the same workspace
#endif
	ysf_rx_stream_reset(&svc->mem->stream);
	end_native_call(svc);
}

static void on_ysf_event(ysf_status_t status, const ysf_stream_event_t *ev,
			 const ysf_frame_t *frame, void *ctx)
{
	radio2_ysf_service_t *svc = (radio2_ysf_service_t *)ctx;

	if (ev == NULL || (status != YSF_OK && !ev->call_ended_by_sync_loss)) {
		return;
	}
	if (ev->call_started) {
		svc->call_active = true;
		queue_clear(svc);
#if defined(YSF_MODEM_SINK) && YSF_MODEM_SINK
		if (frame_sink_mode(svc)) {
			svc->call_ended_pending = false;
			svc->sink_failed = false;
			if (svc->sink_call) {
				sink_end_call(svc, true);
			}
			if (svc->sink_open &&
			    svc->cfg.frame_sink->begin(svc->cfg.frame_sink_ctx)) {
				svc->sink_call = true;
			} else {
				svc->sink_failed = true;
				svc->call_active = false;
			}
		}
#if !R2_YSF_TARGET_SINK_ONLY
		else if (svc->cfg.codec_ops != NULL && svc->cfg.codec_ops->reset != NULL)
			svc->cfg.codec_ops->reset(svc->cfg.codec_state);
#endif
#endif
	}
	// A full-rate payload cannot be played by the half-rate modem sink.
	if (frame != NULL && ev->voice_ready &&
	    (frame->kind == YSF_FRAME_CC_TYPE1 || frame->kind == YSF_FRAME_CC_TYPE2)) {
#if defined(YSF_MODEM_SINK) && YSF_MODEM_SINK
		if (frame_sink_mode(svc)) {
			unsigned blocks = frame->voice_blocks < YSF_MAX_VOICE_BLOCKS ?
					  frame->voice_blocks : YSF_MAX_VOICE_BLOCKS;
			if (svc->sink_call && !svc->sink_failed) {
				for (unsigned b = 0u; b < blocks; b++) {
					const uint8_t *bits = frame->voice_ok[b] ? frame->voice_halfrate[b] : NULL;
					uint8_t params[AMBE_PARAM_BITS];
					if (frame->kind == YSF_FRAME_CC_TYPE1) {
						// Type 1 carries an interleaved 72-bit modem word.
						// Apply the D107 hard-decision limit before queuing
						// its 49 parameters. Type 2 already supplies them.
						uint8_t air[AMBE_FRAME_BYTES];
						ysf_bits_to_bytes(frame->voice_vch[b], sizeof air, air);
						int errors = ambeFecDecode(air, params, NULL);
						bits = errors >= 0 && errors <= 1 ? params : NULL;
					}
					if (bits) queue_voice(svc, bits);
					else svc->voice_dropped++;
				}
			} else {
				svc->voice_dropped += blocks;
			}
		}
#if !R2_YSF_TARGET_SINK_ONLY
		else
		for (unsigned b = 0u; b < frame->voice_blocks && b < YSF_MAX_VOICE_BLOCKS; b++)
			queue_voice(svc, frame->voice_halfrate[b]);
#endif
#else
		for (unsigned b = 0u; b < frame->voice_blocks && b < YSF_MAX_VOICE_BLOCKS; b++)
			queue_voice(svc, frame->voice_halfrate[b]);
#endif
		svc->frames_rx++;
	}
	if (ev->call_ended) {
		end_native_call(svc);
#if defined(YSF_MODEM_SINK) && YSF_MODEM_SINK
		if (frame_sink_mode(svc)) svc->sink_failed = false;
#endif
	}
}

static void r2_audio_block(const int16_t *mic, int16_t *spk, void *ctx)
{
	radio2_ysf_service_t *svc = (radio2_ysf_service_t *)ctx;
	(void)mic;

	memset(spk, 0, RADIO2_YSF_PCM_SAMPLES * sizeof(int16_t));
#if defined(YSF_D107_PLAYOUT) && YSF_D107_PLAYOUT
	if (svc->timed) return; // no second consumer on PCM ticks
#endif
#if defined(YSF_MODEM_SINK) && YSF_MODEM_SINK
	if (frame_sink_mode(svc)) {
		if (svc->mem != NULL && svc->sink_call && svc->mem->q_count != 0u) {
			uint8_t unpacked[49];
			uint8_t packed[RADIO2_YSF_VOICE_BYTES];
			uint8_t airframe[RADIO2_YSF_AIR_FRAME_BYTES];
			memcpy(packed, svc->mem->queue[svc->mem->q_head], sizeof packed);
			svc->mem->q_head = (uint8_t)((svc->mem->q_head + 1u) % RADIO2_YSF_QUEUE);
			svc->mem->q_count--;
			for (unsigned i = 0u; i < 49u; i++)
				unpacked[i] = (uint8_t)((packed[i >> 3] >> (i & 7u)) & 1u);
			ambeFecEncode(unpacked, airframe);
			svc->blocks_decoded++;
			if (!svc->cfg.frame_sink->frame(airframe, svc->cfg.frame_sink_ctx)) {
				svc->sink_failed = true;
				sink_end_call(svc, true);
				queue_clear(svc);
				svc->call_active = false;
			}
		} else if (svc->sink_call) {
			if (svc->call_ended_pending) {
				sink_end_call(svc, false);
			} else {
				svc->blocks_underrun++;
			}
		} else {
			svc->blocks_underrun++;
		}
		if (svc->cfg.pcm_cb != NULL) {
			svc->cfg.pcm_cb(spk, svc->cfg.pcm_ctx);
		}
		return;
	}
#endif
#if !R2_YSF_TARGET_SINK_ONLY
	if (svc->mem != NULL && svc->mem->q_count != 0u) {
		uint8_t unpacked[49];
		uint8_t packed[RADIO2_YSF_VOICE_BYTES];
		memcpy(packed, svc->mem->queue[svc->mem->q_head], sizeof packed);
		svc->mem->q_head = (uint8_t)((svc->mem->q_head + 1u) % RADIO2_YSF_QUEUE);
		svc->mem->q_count--;
		for (unsigned i = 0u; i < 49u; i++)
			unpacked[i] = (uint8_t)((packed[i >> 3] >> (i & 7u)) & 1u);
		if (svc->cfg.codec_ops != NULL && svc->cfg.codec_ops->decode != NULL &&
		    svc->cfg.codec_state != NULL) {
			if (svc->cfg.codec_ops->decode(svc->cfg.codec_state, unpacked, spk) != 0)
				svc->decode_errors++;
			else {
				unsigned nonzero = 0u;
				int32_t peak = 0;
				for (unsigned i = 0u; i < RADIO2_YSF_PCM_SAMPLES; i++) {
					int32_t v = spk[i];
					if (v != 0) nonzero++;
					if (v < 0) v = -v;
					if (v > peak) peak = v;
				}
				if (nonzero > 8u) svc->pcm_nonzero_blocks++;
				if (peak > svc->pcm_peak) svc->pcm_peak = peak;
			}
		}
		svc->blocks_decoded++;
	} else {
		svc->blocks_underrun++;
	}
	if (svc->cfg.pcm_cb != NULL) {
		svc->cfg.pcm_cb(spk, svc->cfg.pcm_ctx);
	}
#endif
}

static void r2_start_radio(uint8_t mode, void *ctx)
{
	radio2_ysf_service_t *svc = (radio2_ysf_service_t *)ctx;

#if defined(YSF_MODEM_SINK) && YSF_MODEM_SINK
	if (mode != MODE_PACK_ID_YSF || !svc->pack_bound || !profile_admits_ysf(svc) ||
	    !svc->loader.active_loaded || svc->mem == NULL || svc->cfg.audio == NULL) {
		return;
	}
#if R2_YSF_TARGET_SINK_ONLY
	if (svc->cfg.frame_sink == NULL || !frame_sink_valid(svc->cfg.frame_sink)) {
		return;
	}
	const bool use_sink = true;
#else
	bool use_codec = svc->cfg.codec_ops != NULL;
	bool use_sink = svc->cfg.frame_sink != NULL;
	if (use_sink == use_codec) {
		return;	// exactly one decode path; neither/both fail closed
	}
	if (use_codec && (svc->cfg.codec_ops->decode == NULL || svc->cfg.codec_state == NULL)) {
		return;
	}
	if (use_sink && !frame_sink_valid(svc->cfg.frame_sink)) {
		return;
	}
#endif
#else
	if (mode != MODE_PACK_ID_YSF || !svc->pack_bound || !profile_admits_ysf(svc) ||
	    !svc->loader.active_loaded || svc->mem == NULL || svc->cfg.audio == NULL ||
	    svc->cfg.codec_ops == NULL || svc->cfg.codec_ops->decode == NULL ||
	    svc->cfg.codec_state == NULL) {
		return;
	}
#endif
	ysf_rx_stream_init(&svc->mem->stream, &svc->mem->frame, on_ysf_event, svc);
	queue_clear(svc);
#if defined(YSF_MODEM_SINK) && YSF_MODEM_SINK
	svc->sink_open = false;
	svc->sink_call = false;
	svc->call_ended_pending = false;
	svc->sink_failed = false;
	if (use_sink) {
		if (!svc->cfg.frame_sink->open(svc->cfg.frame_sink_ctx)) {
			return;
		}
		svc->sink_open = true;
	}
#endif
#if !R2_YSF_TARGET_SINK_ONLY
#if defined(YSF_MODEM_SINK) && YSF_MODEM_SINK
	if (use_codec && svc->cfg.codec_ops->reset != NULL)
#else
	if (svc->cfg.codec_ops->reset != NULL)
#endif
		svc->cfg.codec_ops->reset(svc->cfg.codec_state);
#endif
	svc->call_active = false;
	svc->rx_active = true;
	svc->records_pushed = 0u;
	svc->symbols_pushed = 0u;
	svc->frames_rx = 0u;
	svc->voice_queued = 0u;
	svc->voice_dropped = 0u;
	svc->blocks_decoded = 0u;
	svc->blocks_underrun = 0u;
	svc->pcm_nonzero_blocks = 0u;
	svc->decode_errors = 0u;
	svc->pcm_peak = 0;
	if (svc->cfg.audio->start != NULL && svc->cfg.audio->start(r2_audio_block, svc)) {
		svc->audio_started = true;
		if (svc->cfg.audio->speaker_pcm != NULL) {
			svc->cfg.audio->speaker_pcm(true);
			svc->speaker_on = true;
		}
	} else {
		svc->audio_start_failures++;
		svc->rx_active = false;
#if defined(YSF_MODEM_SINK) && YSF_MODEM_SINK
		if (use_sink) {
			sink_close_session(svc);
		}
#endif
		return;
	}
	svc->opens_ok++;
}

bool radio2_ysf_init(radio2_ysf_service_t *svc, const radio2_ysf_config_t *cfg)
{
	if (svc == NULL || cfg == NULL) {
		return false;
	}
	memset(svc, 0, sizeof(*svc));
	if (cfg->audio == NULL || cfg->audio->start == NULL || cfg->audio->stop == NULL ||
	    cfg->audio->speaker_pcm == NULL || cfg->busy == NULL ||
	    cfg->mem_acquire == NULL || cfg->mem_release == NULL ||
	    cfg->policy > MODE_PACK_POLICY_SELECTED) {
		return false;
	}
#if defined(YSF_MODEM_SINK) && YSF_MODEM_SINK
#if R2_YSF_TARGET_SINK_ONLY
	if (cfg->codec_ops != NULL || cfg->frame_sink == NULL || !frame_sink_valid(cfg->frame_sink)) {
		return false;
	}
#else
	bool codec_present = cfg->codec_ops != NULL;
	bool codec_valid = codec_present && cfg->codec_ops->decode != NULL &&
			   cfg->codec_state != NULL;
	bool sink_present = cfg->frame_sink != NULL;
	bool sink_valid = frame_sink_valid(cfg->frame_sink);
	if (sink_present == codec_present) {
		return false;	// exactly one decode path; neither/both fail closed
	}
	if (codec_present && !codec_valid) {
		return false;
	}
	if (sink_present && !sink_valid) {
		return false;
	}
#endif
#else
	if (cfg->codec_ops == NULL || cfg->codec_ops->decode == NULL || cfg->codec_state == NULL) {
		return false;
	}
#endif
	mode_storage_t probe;
	bool slot = cfg->flash != NULL && cfg->slot_length >= MODE_PACK_HEADER_SIZE &&
		    mode_storage_open(&probe, cfg->flash, cfg->slot_address, cfg->slot_length);
	bool ram = cfg->ram_pack != NULL && cfg->ram_pack_len >= MODE_PACK_HEADER_SIZE;
	if (!slot && !ram) {
		return false;
	}
	svc->cfg = *cfg;
	svc->cfg.profile = mode_profile_normalize(cfg->profile);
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
	mode_loader_init(&svc->loader, &ops, RADIO2_YSF_PACK_API, RADIO2_YSF_WINDOW_BYTES);
	svc->ready = true;
	return true;
}

void radio2_ysf_set_profile(radio2_ysf_service_t *svc, uint8_t profile)
{
	if (svc != NULL && svc->ready) {
		svc->cfg.profile = mode_profile_normalize(profile);
#if defined(YSF_D107_PLAYOUT) && YSF_D107_PLAYOUT
		if (svc->timed && !mode_profile_allows_extended(svc->cfg.profile)) timed_end(svc);
#endif
	}
}

radio2_ysf_result_t radio2_ysf_open(radio2_ysf_service_t *svc)
{
	if (svc == NULL || !svc->ready) {
		return RADIO2_YSF_UNAVAILABLE;
	}
	if (!profile_admits_ysf(svc)) {
		svc->profile_denials++;
		return RADIO2_YSF_UNAVAILABLE;
	}
	if ((svc->cfg.installed & MODE_PACK_BIT(MODE_PACK_ID_YSF)) == 0u) {
		return RADIO2_YSF_UNAVAILABLE;
	}
	bool busy = svc->cfg.busy(svc->cfg.ctx);
	mode_pack_action_t action = mode_pack_channel_action((mode_pack_policy_t)svc->cfg.policy,
							     svc->cfg.installed, svc->cfg.enabled,
							     MODE_PACK_ID_YSF, busy);
	if (action == MODE_PACK_ACT_DEFER) {
		svc->busy_defers++;
		return RADIO2_YSF_BUSY;
	}
	if (action != MODE_PACK_ACT_LOAD) {
		return RADIO2_YSF_UNAVAILABLE;
	}
	if (svc->mem == NULL) {
		if (svc->cfg.mem_acquire == NULL) {
			return RADIO2_YSF_UNAVAILABLE;
		}
		radio2_ysf_mem_t *mem = svc->cfg.mem_acquire(svc->cfg.ctx);
		if (mem == NULL) {
			svc->activate_failures++;
			return RADIO2_YSF_FAILED;
		}
		svc->mem = mem;
		svc->mem_owned = true;
	}
	mode_pack_source_t source;
	if (svc->slot.source.read != NULL) {
		source = svc->slot.source;
	} else {
		source = (mode_pack_source_t){ .read = ram_source_read, .ctx = svc,
					       .size = svc->cfg.ram_pack_len };
	}
	mode_pack_error_t err = mode_loader_load_source(&svc->loader, MODE_PACK_ID_YSF,
							&source, svc->window,
							(uint32_t)sizeof(svc->window), false);
	if (err == MODE_PACK_OK) {
		if (svc->rx_active && svc->pack_bound && svc->audio_started) {
			return RADIO2_YSF_OK;
		}
		(void)mode_loader_load(&svc->loader, MODE_PACK_ID_NONE, NULL, 0u, false);
		stop_engine(svc);
		release_mem(svc);
		return RADIO2_YSF_FAILED;
	}
	if (!svc->loader.active_loaded) {
		stop_engine(svc);
		release_mem(svc);
	}
	return err == MODE_PACK_ERR_BUSY ? RADIO2_YSF_BUSY : RADIO2_YSF_FAILED;
}

size_t radio2_ysf_push_dibits(radio2_ysf_service_t *svc, const uint8_t *packed_dibits,
			      size_t n_symbols)
{
	if (svc == NULL || !svc->ready || !svc->rx_active || !svc->pack_bound ||
	    !svc->loader.active_loaded || svc->loader.active_mode != MODE_PACK_ID_YSF ||
	    (packed_dibits == NULL && n_symbols != 0u)) {
		return 0u;
	}
#if defined(YSF_D107_PLAYOUT) && YSF_D107_PLAYOUT
	if (svc->timed) return 0;
#endif
	svc->records_pushed++;
	size_t n = ysf_rx_stream_push_dibits_ws(&svc->mem->stream, packed_dibits, n_symbols,
						 &svc->scratch);
	svc->symbols_pushed += (uint32_t)n;
	return n;
}

mode_pack_error_t radio2_ysf_close(radio2_ysf_service_t *svc)
{
	if (svc == NULL || !svc->ready) {
		return MODE_PACK_ERR_MODE;
	}
	mode_pack_error_t err = mode_loader_load(&svc->loader, MODE_PACK_ID_NONE, NULL, 0u, false);
	if (err == MODE_PACK_OK) {
		stop_engine(svc);
		release_mem(svc);
	}
	return err;
}
