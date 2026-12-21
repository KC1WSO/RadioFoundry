// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// RT-4D HF6853 audio service glue: baseband D1 08 queue -> audio_stream -> paced B5 opt 7.
#include "audio_service.h"

#include <string.h>

static uint8_t service_out(const uint8_t *ulaw, uint8_t len, void *ctx)
{
	rt4d_audio_service_t *s = ctx;

	if (s == NULL || ulaw == NULL || len == 0u || s->ops.play == NULL) {
		return 0u;
	}
	uint8_t send = len < s->fifo_free ? len : s->fifo_free;
	if (send == 0u) {
		return 0u;
	}
	uint8_t free_after = s->fifo_free;
	if (!s->ops.play(ulaw, send, &free_after, s->ctx)) {
		s->stats.play_fail++;
		return 0u;
	}
	s->fifo_free = (uint8_t)(free_after & 0x7Fu);
	return send;
}

bool rt4d_audio_service_init(rt4d_audio_service_t *s, const rt4d_audio_service_ops_t *ops, void *ctx)
{
	if (s == NULL || ops == NULL) {
		return false;
	}
	memset(s, 0, sizeof(*s));
	s->ops = *ops;
	s->ctx = ctx;
	s->fifo_free = RT4D_AUDIO_FIFO_FREE_INIT;
	return true;
}

bool rt4d_audio_service_start(rt4d_audio_service_t *s, rt4d_audio_stream_block_fn cb, void *block_ctx)
{
	if (s == NULL || cb == NULL) {
		return false;
	}
	s->fifo_free = RT4D_AUDIO_FIFO_FREE_INIT;
	s->started = rt4d_audio_stream_start(&s->stream, cb, block_ctx, service_out, s);
	return s->started;
}

void rt4d_audio_service_stop(rt4d_audio_service_t *s)
{
	if (s == NULL) {
		return;
	}
	rt4d_audio_stream_stop(&s->stream);
	s->started = false;
}

void rt4d_audio_service_speaker(rt4d_audio_service_t *s, bool on)
{
	if (s != NULL) {
		rt4d_audio_stream_speaker(&s->stream, on);
	}
}

static void refresh_free(rt4d_audio_service_t *s)
{
	if (s->ops.play == NULL) {
		return;
	}
	uint8_t free_now = s->fifo_free;
	if (s->ops.play(NULL, 0u, &free_now, s->ctx)) {
		s->fifo_free = (uint8_t)(free_now & 0x7Fu);
		s->stats.fifo_queries++;
	} else {
		s->stats.fifo_query_fail++;
	}
}

uint8_t rt4d_audio_service_poll(rt4d_audio_service_t *s)
{
	if (s == NULL || !s->started) {
		return 0u;
	}
	uint8_t produced = 0u;
	uint8_t ulaw[RT4D_AUDIO_CAPTURE_LEN];

	if (s->ops.pop_capture != NULL) {
		// Each B5 wait polls USART3 and can replenish D108 before the next
		// pop. Yield after a finite batch even under continuous arrivals.
		// Cover the four hardware slots and D-STAR's six virtual ticks.
		uint32_t failures = s->stats.play_fail;
		for (unsigned left = 6u; left; --left) {
			bool captured = s->ops.pop_capture(ulaw, s->ctx);
			if (captured) s->stats.frames_in++;
#if RT4D_P25_D106_RX || CONFIG_MODE_PACK
			if (s->rx_clock) {
				if (!captured && s->rx_ticks <= 0) {
					// Retry already queued speech on an idle poll. After the
					// final RX tick there may be no more input to drive playback.
					if (left == 6u && s->fifo_free)
						(void)rt4d_audio_stream_pump(&s->stream);
					break;
				}
				// D108 normally leads D106 by at most one record. Preserve
				// the missing time if only some captures survived the ring.
				if (s->rx_ticks > -3) --s->rx_ticks;
				if (captured) ++s->stream.stats.capture_frames;
				captured = false; // one RX clock phase, no mic data carried into TX
			} else
#endif
			if (!captured) break;
			if (rt4d_audio_stream_capture(&s->stream, captured ? ulaw : NULL)) {
				produced++;
				s->stats.blocks++;
			}
			// Do not chain another blocking send after a timeout.
			// The first send may have been limited by its previous ACK.
			// Leave one full tick for normal pacing. Spend new credit
			// once on a backlog or a short tail of this tick.
			uint16_t pending = rt4d_audio_stream_pending(&s->stream);
			if (s->stats.play_fail == failures && s->fifo_free && pending &&
			    pending != RT4D_AUDIO_OUT_CHUNK)
				(void)rt4d_audio_stream_pump(&s->stream);
			if (s->stats.play_fail != failures) return produced;
		}
	}

	// FIFO full with speaker audio still queued: poll the module for its free
	// byte count (B5 opt 5 ACK) and flush what now fits, once per service call.
	if (s->fifo_free == 0u && rt4d_audio_stream_pending(&s->stream) != 0u && s->stream.speaker) {
		refresh_free(s);
		if (s->fifo_free != 0u) {
			(void)rt4d_audio_stream_pump(&s->stream);
		}
	}
	return produced;
}

void rt4d_audio_service_get_stats(const rt4d_audio_service_t *s, rt4d_audio_service_stats_t *out)
{
	if (out == NULL) {
		return;
	}
	if (s == NULL) {
		memset(out, 0, sizeof(*out));
		return;
	}
	*out = s->stats;
}

void rt4d_audio_service_get_stream_stats(const rt4d_audio_service_t *s,
					 rt4d_audio_stream_stats_t *out)
{
	rt4d_audio_stream_get_stats(s == NULL ? NULL : &s->stream, out);
}
