// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// D-STAR clear receive voice integration (dstar_rx_voice.h).
#include "dstar_rx_voice.h"

#include <string.h>

static void queue_clear(dstar_rx_voice_t *v)
{
	v->q_head = v->q_tail = v->q_count = 0u;
	v->priming = false;
}

static void stream_header(const dstar_header *h, void *ctx)
{
	dstar_rx_voice_t *v = (dstar_rx_voice_t *)ctx;

	// Generic structural header gate: only a decoded header with valid P_FCS may
	// establish a call/output state. Clear stale state on any rejection.
	if (h == NULL || h->crc_ok == 0u) {
		queue_clear(v);
		mbe2400_dec_init(&v->dec);
		v->header_valid = false;
		v->call_active = false;
		v->stats.errors++;
		return;
	}
	// A new call starts from clean codec prediction and no stale queued frames.
	queue_clear(v);
	mbe2400_dec_init(&v->dec);
	v->header = *h;
	v->priming = true;
	v->header_valid = true;
	v->call_active = true;
	v->stats.calls++;
	if (v->hooks.header != NULL) {
		v->hooks.header(h, v->ctx);
	}
}

static void stream_frame(const dstar_frame *f, void *ctx)
{
	dstar_rx_voice_t *v = (dstar_rx_voice_t *)ctx;

	// Generic structural frame/call-state gate: accept frames only inside an
	// established valid call with coherent frame/resync state.
	if (f == NULL || !v->header_valid || !v->call_active ||
	    (f->is_resync != 0u && f->resync_expected == 0u)) {
		v->stats.frames_dropped++;
		return;
	}
	v->stats.frames_rx++;
	if (f->is_resync != 0u) {
		v->stats.resync_frames++;
	}
	if (v->q_count >= DSTAR_RX_VOICE_QUEUE) {
		v->stats.frames_dropped++;
		return;
	}
	memcpy(v->queue[v->q_tail], f->voice_bytes, MBE2400_BYTES);
	v->q_tail = (uint8_t)((v->q_tail + 1u) % DSTAR_RX_VOICE_QUEUE);
	v->q_count++;
	v->stats.frames_queued++;
}

static void stream_end(uint32_t frames_in_call, void *ctx)
{
	dstar_rx_voice_t *v = (dstar_rx_voice_t *)ctx;

	v->call_active = false;
	v->stats.completed++;
	if (v->hooks.end != NULL) {
		v->hooks.end(frames_in_call, v->ctx);
	}
}

static void stream_error(dstar_status status, void *ctx)
{
	dstar_rx_voice_t *v = (dstar_rx_voice_t *)ctx;

	v->stats.errors++;
	// Generic error/call-state gate: any parser rejection drops queued output
	// and returns to idle/search with no stale audio.
	queue_clear(v);
	mbe2400_dec_init(&v->dec);
	v->call_active = false;
	v->header_valid = false;
	if (v->hooks.error != NULL) {
		v->hooks.error(status, v->ctx);
	}
}

static bool voice_intact(const uint8_t voice[DSTAR_VOICE_BYTES])
{
	uint16_t fields[MBE2400_FIELDS];

	return mbe2400_frame_unpack(voice, fields) == 0;
}

static const dstar_stream_hooks stream_hooks = {
	.voice_intact = voice_intact,
	.header = stream_header,
	.frame = stream_frame,
	.end = stream_end,
	.error = stream_error,
};

bool dstar_rx_voice_init(dstar_rx_voice_t *v, dstar_rx_voice_mem_t *mem,
			 const dstar_rx_config *cfg, const dstar_rx_voice_hooks_t *hooks, void *ctx)
{
	if (v == NULL || mem == NULL) {
		return false;
	}
	memset(v, 0, sizeof(*v));
	memset(mem, 0, sizeof(*mem));
	v->mem = mem;
	v->dec.s = &mem->state;
	v->dec.p = &mem->params;
	v->dec.mbe.s = &mem->synth;
	v->dec.mbe.prev = &mem->prev;
	v->dec.mbe.cur = &mem->cur;
	v->dec.mbe.buf = mem->buf;
	if (hooks != NULL) {
		v->hooks = *hooks;
	}
	v->ctx = ctx;
	if (dstar_stream_rx_init(&v->stream, cfg) != DSTAR_OK) {
		return false;
	}
	mbe2400_dec_init(&v->dec);
	return true;
}

void dstar_rx_voice_reset(dstar_rx_voice_t *v)
{
	if (v == NULL) {
		return;
	}
	dstar_stream_rx_reset_call(&v->stream);
	queue_clear(v);
	mbe2400_dec_init(&v->dec);
	v->header_valid = false;
	v->call_active = false;
}

size_t dstar_rx_voice_push_dibits(dstar_rx_voice_t *v, const uint8_t *packed_dibits,
				  size_t n_symbols)
{
	size_t n;

	if (v == NULL || (packed_dibits == NULL && n_symbols != 0u)) {
		return 0u;
	}
	n = dstar_stream_rx_push_dibits(&v->stream, packed_dibits, n_symbols, &stream_hooks, v);
	v->stats.symbols += (uint32_t)n;
	return n;
}

void dstar_rx_voice_audio_block(const int16_t *mic, int16_t *spk, void *ctx)
{
	dstar_rx_voice_t *v = (dstar_rx_voice_t *)ctx;
	uint8_t errs = 0xFFu;

	(void)mic;
	if (spk == NULL) {
		return;
	}
	if (v == NULL) {
		memset(spk, 0, MBE_FRAME_LEN * sizeof(*spk));
		return;
	}
	if (v->q_count != 0u) {
		uint8_t frame[MBE2400_BYTES];

		// A single first word can be followed by another single word
		// 30 ms later. Delay only once, never hold an ended call.
		if (v->priming) {
			v->priming = false;
			if (v->call_active && v->q_count == 1u) {
				memset(spk, 0, MBE_FRAME_LEN * sizeof(*spk));
				return;
			}
		}
		memcpy(frame, v->queue[v->q_head], sizeof(frame));
		v->q_head = (uint8_t)((v->q_head + 1u) % DSTAR_RX_VOICE_QUEUE);
		v->q_count--;
		(void)mbe2400_dec_frame(&v->dec, frame, &errs, spk);
		v->stats.frames_played++;
		if (MBE2400_ERRS_BAD(errs)) {
			// Uncorrectable MBE2400 FEC: fail closed with digital silence and
			// clear codec prediction instead of emitting concealed/stale audio.
			v->stats.frames_bad++;
			memset(spk, 0, MBE_FRAME_LEN * sizeof(*spk));
			mbe2400_dec_init(&v->dec);
		}
	} else {
		// No queued structural frame for this 20 ms slot: emit digital silence
		// rather than replaying/concealing stale audio; invalid/ended calls
		// (queue cleared, header/call state false) always return silence.
		memset(spk, 0, MBE_FRAME_LEN * sizeof(*spk));
		if (v->header_valid && v->call_active) {
			v->stats.blocks_underrun++;
		}
	}
}

void dstar_rx_voice_get_stats(const dstar_rx_voice_t *v, dstar_rx_voice_stats_t *out)
{
	if (out == NULL) {
		return;
	}
	if (v == NULL) {
		memset(out, 0, sizeof(*out));
		return;
	}
	*out = v->stats;
}
