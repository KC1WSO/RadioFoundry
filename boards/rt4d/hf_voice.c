// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// RT-4D HF6853 0x52/0x53/0x54 voice tap glue (hf_voice.h). No codec code or state: frames stay 9-byte AMBE+2 air
// frames as the DMR/P25 Phase 2/NXDN voice paths already carry them.
#include "hf_voice.h"

#include <string.h>

#include "baseband_rt4d.h"

#define RT4D_HF_VOICE_TIMEOUT_MS	100u

uint16_t rt4d_hf_voice_build_enable(uint8_t *out, uint16_t cap, uint8_t cmd, bool on)
{
	uint8_t p = on ? 1u : 0u;

	if (out == NULL || cap < (uint16_t)(RT4D_BB_OVERHEAD + 1u) ||
	    (cmd != RT4D_HF_VOICE_CMD_RECORDING && cmd != RT4D_HF_VOICE_CMD_PLAYBACK)) {
		return 0u;
	}
	return rt4d_baseband_build(out, cmd, 1u, 1u, &p, 1u);
}

uint16_t rt4d_hf_voice_build_download(uint8_t *out, uint16_t cap, const uint8_t frame[RT4D_HF_VOICE_FRAME_BYTES])
{
	if (out == NULL || frame == NULL || cap < (uint16_t)(RT4D_BB_OVERHEAD + RT4D_HF_VOICE_FRAME_BYTES)) {
		return 0u;
	}
	return rt4d_baseband_build(out, RT4D_HF_VOICE_CMD_VOICE, 1u, 1u, frame, RT4D_HF_VOICE_FRAME_BYTES);
}

bool rt4d_hf_voice_init(rt4d_hf_voice_t *v, const rt4d_hf_voice_ops_t *ops, void *ctx)
{
	if (v == NULL || ops == NULL) {
		return false;
	}
	memset(v, 0, sizeof(*v));
	v->ops = *ops;
	v->ctx = ctx;
	return true;
}

bool rt4d_hf_voice_play_begin(rt4d_hf_voice_t *v)
{
	if (v == NULL) {
		return false;
	}
	if (v->playback_on) {
		return true;
	}
	if (v->ops.enable_playback == NULL || !v->ops.enable_playback(true, v->ctx)) {
		return false;
	}
	v->playback_on = true;
	v->stats.play_begins++;
	return true;
}

void rt4d_hf_voice_play_frame(rt4d_hf_voice_t *v, const uint8_t frame[RT4D_HF_VOICE_FRAME_BYTES])
{
	if (v == NULL || frame == NULL) {
		return;
	}
	if (!v->playback_on || v->ops.download == NULL || !v->ops.download(frame, v->ctx)) {
		v->stats.play_fail++;
		return;
	}
	v->stats.play_frames++;
}

void rt4d_hf_voice_play_end(rt4d_hf_voice_t *v)
{
	if (v == NULL || !v->playback_on) {
		return;
	}
	if (v->ops.enable_playback != NULL) {
		(void)v->ops.enable_playback(false, v->ctx);
	}
	v->playback_on = false;
	v->stats.play_ends++;
}

bool rt4d_hf_voice_rec_begin(rt4d_hf_voice_t *v)
{
	uint8_t stale[RT4D_HF_VOICE_FRAME_BYTES];

	if (v == NULL) {
		return false;
	}
	if (v->recording_on) {
		return true;
	}
	// Drop uploads left from an earlier recording before asking the module for new ones
	if (v->ops.upload_pop != NULL) {
		for (uint8_t i = 0; i < 8u && v->ops.upload_pop(stale, v->ctx); i++) {
			v->stats.rec_discarded++;
		}
	}
	if (v->ops.enable_recording == NULL || !v->ops.enable_recording(true, v->ctx)) {
		return false;
	}
	v->recording_on = true;
	v->stats.rec_begins++;
	return true;
}

bool rt4d_hf_voice_rec_frame(rt4d_hf_voice_t *v, uint8_t frame[RT4D_HF_VOICE_FRAME_BYTES])
{
	if (v == NULL || frame == NULL || !v->recording_on) {
		return false;
	}
	if (v->ops.upload_pop == NULL || !v->ops.upload_pop(frame, v->ctx)) {
		v->stats.rec_empty++;
		return false;
	}
	v->stats.rec_frames++;
	return true;
}

void rt4d_hf_voice_rec_end(rt4d_hf_voice_t *v)
{
	if (v == NULL || !v->recording_on) {
		return;
	}
	if (v->ops.enable_recording != NULL) {
		(void)v->ops.enable_recording(false, v->ctx);
	}
	v->recording_on = false;
	v->stats.rec_ends++;
}

void rt4d_hf_voice_get_stats(const rt4d_hf_voice_t *v, rt4d_hf_voice_stats_t *out)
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

// ---------------------------------------------------------------------------------------------------------------
// Board binding: USART3 0x68 frames + the baseband parser's 0x54 upload queue.
// On the host build these runtime sends fail cleanly; host tests bind their own ops.

static bool board_enable_recording(bool on, void *ctx)
{
	uint8_t f[RT4D_BB_OVERHEAD + 1u];
	uint16_t n;

	(void)ctx;
	n = rt4d_hf_voice_build_enable(f, sizeof(f), RT4D_HF_VOICE_CMD_RECORDING, on);
	return n != 0u && rt4d_baseband_send(f, n, RT4D_HF_VOICE_TIMEOUT_MS);
}

static bool board_enable_playback(bool on, void *ctx)
{
	uint8_t f[RT4D_BB_OVERHEAD + 1u];
	uint16_t n;

	(void)ctx;
	n = rt4d_hf_voice_build_enable(f, sizeof(f), RT4D_HF_VOICE_CMD_PLAYBACK, on);
	return n != 0u && rt4d_baseband_send(f, n, RT4D_HF_VOICE_TIMEOUT_MS);
}

static bool board_download(const uint8_t frame[RT4D_HF_VOICE_FRAME_BYTES], void *ctx)
{
	uint8_t f[RT4D_BB_OVERHEAD + RT4D_HF_VOICE_FRAME_BYTES];
	uint16_t n;

	(void)ctx;
	n = rt4d_hf_voice_build_download(f, sizeof(f), frame);
	return n != 0u && rt4d_baseband_send(f, n, RT4D_HF_VOICE_TIMEOUT_MS);
}

static bool board_upload_pop(uint8_t frame[RT4D_HF_VOICE_FRAME_BYTES], void *ctx)
{
	(void)ctx;
	return rt4d_baseband_voice_pop(frame);
}

static const rt4d_hf_voice_ops_t board_ops = {
	.enable_recording = board_enable_recording,
	.enable_playback = board_enable_playback,
	.download = board_download,
	.upload_pop = board_upload_pop,
};

static rt4d_hf_voice_t board_voice;

static bool board_last_play_ok;

bool rt4d_hf_voice_board_last_frame_ok(void)
{
	return board_last_play_ok;
}

static bool board_ready(void)
{
	if (board_voice.ops.enable_playback == NULL) {
		return rt4d_hf_voice_init(&board_voice, &board_ops, NULL);
	}
	return true;
}

static bool board_play_begin(void)
{
	board_last_play_ok = false;
	return board_ready() && rt4d_hf_voice_play_begin(&board_voice);
}

static void board_play_frame(const uint8_t frame[RT4D_HF_VOICE_FRAME_BYTES])
{
	board_last_play_ok = false;
	if (board_ready()) {
		uint32_t before = board_voice.stats.play_frames;
		rt4d_hf_voice_play_frame(&board_voice, frame);
		board_last_play_ok = board_voice.stats.play_frames != before;
	}
}

static void board_play_end(void)
{
	board_last_play_ok = false;
	if (board_ready()) {
		rt4d_hf_voice_play_end(&board_voice);
	}
}

static bool board_rec_begin(void)
{
	return board_ready() && rt4d_hf_voice_rec_begin(&board_voice);
}

static bool board_rec_frame(uint8_t frame[RT4D_HF_VOICE_FRAME_BYTES])
{
	return board_ready() && rt4d_hf_voice_rec_frame(&board_voice, frame);
}

static void board_rec_end(void)
{
	if (board_ready()) {
		rt4d_hf_voice_rec_end(&board_voice);
	}
}

const hal_voice_modem_t rt4d_voice_modem = {
	.play_begin = board_play_begin,
	.play_frame = board_play_frame,
	.play_frame_ok = rt4d_hf_voice_board_last_frame_ok,
	.play_end = board_play_end,
	.rec_begin = board_rec_begin,
	.rec_frame = board_rec_frame,
	.rec_end = board_rec_end,
};
