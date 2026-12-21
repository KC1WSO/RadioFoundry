// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// RT-4D PCM audio HAL over the HF6853 audio bridge (audio_hal.h).
#include "audio_hal.h"
#if RT4D_P25_D106_RX
#include "air_rt4d.h"
#include "audio_bridge.h"
#include "baseband_rt4d.h"
#include "p25/p25Voice.h"
#endif
#if RT4D_P25_PAIRED_DIAG
#include "hal_time.h"
#endif

#include <string.h>

static struct {
	rt4d_audio_hal_ops_t ops;
	rt4d_audio_service_t service;
	bool started;
	bool mode2400;
	bool play_failed;
	uint8_t close_polls;
#if RT4D_P25_PAIRED_DIAG
	uint32_t paired_audio_time;
#endif
} s;

static bool service_pop(uint8_t ulaw[RT4D_AUDIO_CAPTURE_LEN], void *ctx)
{
	(void)ctx;
#if RT4D_P25_D106_RX
	// A B5 playback wait can enqueue D106 as well as fresh D108.
	// Before spending the next audio tick, drain those symbols in the
	// radio task so a six-tick catch-up cannot fill all four RX slots.
	if (s.service.rx_clock && s.service.stream.block == p25VoiceAudioBlock &&
	    rt4d_baseband_rx_pending()) rt4d_air_service();
#endif
	return s.ops.pop_capture != NULL && s.ops.pop_capture(ulaw);
}

static bool service_play(const uint8_t *ulaw, uint8_t len, uint8_t *free_out, void *ctx)
{
	(void)ctx;
	if (len == 0u) {
		return s.ops.query_free != NULL && s.ops.query_free(s.mode2400, free_out);
	}
	s.play_failed = s.ops.send == NULL || !s.ops.send(ulaw, len, free_out);
	return !s.play_failed;
}

void rt4d_audio_hal_bind(const rt4d_audio_hal_ops_t *ops)
{
	memset(&s, 0, sizeof(s));
	if (ops != NULL) {
		s.ops = *ops;
	}
}

void rt4d_audio_hal_set_mode(bool mode2400)
{
	s.mode2400 = mode2400;
#if RT4D_P25_D106_RX || CONFIG_MODE_PACK
	s.service.rx_ticks = 0;
	s.service.stream.rx_half = false;
	s.service.rx_clock = false;
#endif
}

#if RT4D_P25_D106_RX || CONFIG_MODE_PACK
static void record_time(void)
{
	// Bound catch-up to four records. D108 may already have supplied
	// up to three of the 10 ms ticks for this 30 ms record.
	if (s.service.rx_ticks <= 9) s.service.rx_ticks += 3;
}
#endif

#if CONFIG_MODE_PACK
void rt4d_audio_hal_r2_record(const void *owner, unsigned accepted)
{
	if (accepted != 144u || !s.started || !owner || s.service.stream.block_ctx != owner) return;
	if (!s.service.rx_clock) {
		// Before first lock the stream may have used real captures.
		// Retain any half-block's elapsed time, never its audio.
		uint32_t n = s.service.stats.frames_in;
		s.service.rx_ticks = -(int8_t)(n < 3u ? n : 3u);
		s.service.stream.rx_half = s.service.stream.mic_len != 0;
		s.service.stream.mic_len = 0;
		s.service.rx_clock = true;
	}
	record_time();
}
#endif

#if RT4D_P25_D106_RX
void rt4d_audio_hal_p25_record(void)
{
	if (!s.started || s.service.stream.block != p25VoiceAudioBlock) return;
	record_time();
}
#endif

static bool audio_start(audio_block_cb_t cb, void *ctx)
{
	static const rt4d_audio_service_ops_t svc_ops = { .pop_capture = service_pop, .play = service_play };

	if (cb == NULL) {
		return false;
	}
	if (s.started) {
		return false;	// one owner of the bridge stream at a time
	}
	if (!rt4d_audio_service_init(&s.service, &svc_ops, NULL)) {
		return false;
	}
	if (!rt4d_audio_service_start(&s.service, (rt4d_audio_stream_block_fn)cb, ctx)) {
		return false;
	}
	s.started = true;
	s.close_polls = 0u;
#if RT4D_P25_PAIRED_DIAG
	s.paired_audio_time = hal_millis();
#endif
	return true;
}

static void audio_stop(void)
{
	if (!s.started) {
		return;
	}
	if (s.close_polls && s.ops.speaker_route != NULL) s.ops.speaker_route(false);
	s.close_polls = 0u;
	rt4d_audio_service_stop(&s.service);
	s.started = false;
	s.play_failed = false;
}

static void audio_speaker_pcm(bool on)
{
#if RT4D_P25_PAIRED_DIAG
	// The paired P25 test ends at the controller PCM callback. Keep
	// the shared UART on D109 during the capture: synchronous speaker
	// FIFO writes can delay the next voice unit on the radio task.
	if (s.service.stream.block == p25VoiceAudioBlock) return;
#endif
	if (!on && s.started && s.service.stream.speaker &&
	    s.ops.drain_speaker != NULL && s.ops.drain_speaker() &&
	    rt4d_audio_stream_pending(&s.service.stream)) {
		// Retain the last decoded block during temporary FIFO backpressure.
		// The physical route gets one poll to drain after the last write.
		s.service.stream.closing = true;
		s.close_polls = 3u;
		return;
	}
	s.close_polls = 0u;
	if (!on) s.play_failed = false;
	rt4d_audio_service_speaker(&s.service, on);
	if (s.ops.speaker_route != NULL) {
		s.ops.speaker_route(on);
	}
}

const hal_audio_t rt4d_audio = {
	.start = audio_start,
	.stop = audio_stop,
	.speaker_pcm = audio_speaker_pcm,
	.slow_start = true,
};

// The modem decodes protected words itself. Clock its queue from
// D108 while keeping the independent B5 PCM FIFO disabled.
static void clock_only(bool on)
{
	(void)on;
}

const hal_audio_t rt4d_modem_clock = {
	.start = audio_start,
	.stop = audio_stop,
	.speaker_pcm = clock_only,
	.slow_start = true,
};

uint8_t rt4d_audio_hal_poll(void)
{
	if (!s.started) {
		return 0u;
	}
#if RT4D_P25_D106_RX
	// The encoder can start priming before the board has keyed.
	if (s.service.stream.block == p25VoiceAudioBlock)
		s.service.rx_clock = p25VoiceRxClockAllowed();
#if RT4D_P25_PAIRED_DIAG
	if (s.service.rx_clock && s.service.stream.block == p25VoiceAudioBlock) {
		// The diagnostic deliberately suppresses D108. Clock PCM at
		// 10 ms from the controller, including the tail after the last D109.
		uint32_t now = hal_millis();
		uint32_t ticks = (now-s.paired_audio_time)/10u;
		if (ticks > 6u) {
			s.paired_audio_time = now;
			ticks = 6u;
		} else {
			s.paired_audio_time += ticks*10u;
		}
		int pending = s.service.rx_ticks + (int)ticks;
		s.service.rx_ticks = (int8_t)(pending > 6 ? 6 : pending);
	}
#endif
	if (!s.service.rx_clock) {
		s.service.rx_ticks = 0;
		s.service.stream.rx_half = false;
	}
#endif
	bool had_tail = rt4d_audio_stream_pending(&s.service.stream) != 0u;
	uint8_t blocks = rt4d_audio_service_poll(&s.service);
	if (s.close_polls && (!--s.close_polls || !had_tail)) {
		rt4d_audio_service_speaker(&s.service, false);
		if (s.ops.speaker_route != NULL) s.ops.speaker_route(false);
	}
	return blocks;
}

bool rt4d_audio_hal_play_failed(void)
{
	return s.play_failed;
}

bool rt4d_audio_hal_streaming(void)
{
	return s.started;
}

void rt4d_audio_hal_get_stats(rt4d_audio_service_stats_t *svc, rt4d_audio_stream_stats_t *stream)
{
	rt4d_audio_service_get_stats(&s.service, svc);
	rt4d_audio_service_get_stream_stats(&s.service, stream);
}
