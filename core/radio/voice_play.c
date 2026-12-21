// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// DMR vocoder frames of another air mode to the speaker (voice_play.h)
#include "config.h"
#if CONFIG_NXDN || CONFIG_P25_PHASE2 || (defined(RT4D_YSF_HF6853_BENCH) && RT4D_YSF_HF6853_BENCH)	// the modes that use it
#include <stddef.h>
#include "board.h"
#include "radio/voice_play.h"
#include "dmr/ambe/ambeVoice.h"

// A baseband that is the core's DMR packet modem (board.dmr, CAP_MODEM_VOICE) or one with its own DMR path that
// still lends the MCU the other modes' voice (board.voice_modem): the latter keeps the DMR stack out of it
static bool dmr_play_hook(void)
{
	return board_modem_voice() && board.dmr != NULL && board.dmr->play_begin != NULL;
}

static bool alt_play_hook(void)
{
	return board.voice_modem != NULL && board.voice_modem->play_begin != NULL;
}

static bool play_begin_hook(void)
{
	if (dmr_play_hook())
		return board.dmr->play_begin();
	return alt_play_hook() ? board.voice_modem->play_begin() : false;
}

static bool play_frame_hook(const uint8_t frame[9])
{
	if (dmr_play_hook()) {
		if (board.dmr->play_frame == NULL)
			return false;
		board.dmr->play_frame(frame);
		return true;
	}
	if (alt_play_hook()) {
		if (board.voice_modem->play_frame == NULL)
			return false;
		board.voice_modem->play_frame(frame);
		return board.voice_modem->play_frame_ok == NULL || board.voice_modem->play_frame_ok();
	}
	return false;
}

static void play_end_hook(void)
{
	if (dmr_play_hook()) {
		if (board.dmr->play_end != NULL)
			board.dmr->play_end();
	} else if (alt_play_hook() && board.voice_modem->play_end != NULL) {
		board.voice_modem->play_end();
	}
}

static bool modem_playing;	// the provider's task, and close once the session is closed

bool voice_play_modem(void)
{
	return dmr_play_hook() || alt_play_hook();
}

bool voice_play_can(void)
{
	return voice_play_modem() ||
	       (board.vocoder != NULL && board.vocoder->present != NULL && board.vocoder->present());
}

void voice_play_open(void)
{
	// A modem that plays the voice itself owns its own speaker path: leave the MCU's audio stream (and its PCM
	// speaker route) stopped
	if (!voice_play_modem())
		ambeVoiceStart();
}

void voice_play_close(void)
{
	// A call cut by the session's close never reached end: the modem's play stops here, or it holds the chip's
	// receiver
	if (modem_playing)
		play_end_hook();
	modem_playing = false;
	if (!voice_play_modem())
		ambeVoiceStop();
}

bool voice_play_begin(void)
{
	const dmr_voice_sink_t *s = ambeVoiceSink();

	if (voice_play_modem()) {
		modem_playing = play_begin_hook();
		return modem_playing;
	}
	s->begin(NULL, s->ctx);
	return true;
}

bool voice_play_frame(const uint8_t frame[9])
{
	const dmr_voice_sink_t *s = ambeVoiceSink();

	if (voice_play_modem()) {
		if (!modem_playing)
			return false;
		return play_frame_hook(frame);
	}
	s->frame(frame, s->ctx);
	return false;
}

void voice_play_end(void)
{
	const dmr_voice_sink_t *s = ambeVoiceSink();

	if (voice_play_modem()) {
		if (modem_playing)
			play_end_hook();
		modem_playing = false;
		return;
	}
	s->end(s->ctx);
}

bool voice_play_rec_begin(void)
{
	if (board_modem_voice() && board.dmr != NULL && board.dmr->rec_begin != NULL)
		return board.dmr->rec_begin();
	if (board.voice_modem != NULL && board.voice_modem->rec_begin != NULL)
		return board.voice_modem->rec_begin();
	return false;
}

bool voice_play_rec_frame(uint8_t frame[9])
{
	if (board_modem_voice() && board.dmr != NULL && board.dmr->rec_frame != NULL)
		return board.dmr->rec_frame(frame);
	if (board.voice_modem != NULL && board.voice_modem->rec_frame != NULL)
		return board.voice_modem->rec_frame(frame);
	return false;
}

void voice_play_rec_end(void)
{
	if (board_modem_voice() && board.dmr != NULL && board.dmr->rec_end != NULL)
		board.dmr->rec_end();
	else if (board.voice_modem != NULL && board.voice_modem->rec_end != NULL)
		board.voice_modem->rec_end();
}

#endif
