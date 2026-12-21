// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// Target-only YSF HF6853 bench sink. The actual wiring is the existing voice_play modem path:
// board.voice_modem = &rt4d_voice_modem (hf_voice.c) emits 0x53 enable, one 0x54 9-byte
// download per 20 ms frame, and 0x53 disable. No codec state or code is added on the AT32.
#include "config.h"
#include "ysf_hf6853_sink.h"

#if defined(RT4D_YSF_HF6853_BENCH) && RT4D_YSF_HF6853_BENCH

#if !CONFIG_MODE_PACK
#error "RT4D_YSF_HF6853_BENCH requires CONFIG_MODE_PACK=y"
#endif

#include <stddef.h>
#include "hf_voice.h"
#include "radio/voice_play.h"

static bool sink_open(void *ctx)
{
	(void)ctx;
	if (!voice_play_modem()) {
		return false;	// no modem voice path: fail closed, never fall back to a software codec
	}
	voice_play_open();	// modem path: leaves the MCU ambeVoice PCM stream stopped
	return true;
}

static void sink_close(void *ctx)
{
	(void)ctx;
	voice_play_close();	// cuts any call the session close did not end
}

static bool sink_begin(void *ctx)
{
	(void)ctx;
	return voice_play_begin();	// 0x53 enable; false refuses the call
}

static bool sink_frame(const uint8_t frame[9], void *ctx)
{
	(void)ctx;
	if (!voice_play_frame(frame)) {
		return false;	// not playing / no modem hook
	}
	// voice_play_frame's hal hook is void for other modes; the gated board hook reports whether
	// the actual 0x53/0x54 download ACK was accepted, so the target sink fails closed on failure.
	return rt4d_hf_voice_board_last_frame_ok();
}

static void sink_end(void *ctx)
{
	(void)ctx;
	voice_play_end();	// 0x53 disable; also stops an aborted/failed call
}

const radio2_ysf_frame_sink_t rt4d_ysf_hf6853_sink = {
	.open = sink_open,
	.close = sink_close,
	.begin = sink_begin,
	.frame = sink_frame,
	.end = sink_end,
};

#endif
