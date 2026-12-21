// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
#include "radio2_tx.h"
#include "mode_profile.h"
#include <string.h>

static void close_codec(radio2_tx_t *t)
{
	if (!t->codec_open) return;
	t->codec_open = false;
	if (t->cfg.mode == RADIO_MODE_M17) t->cfg.codec2_end(t->cfg.codec2_ctx);
	if (t->cfg.mode == RADIO_MODE_YSF) t->cfg.modem->rec_end();
}

static radio2_tx_result_t finish(radio2_tx_t *t, bool abort)
{
	close_codec(t);
	t->active = t->draining = false;
	// Release can immediately reuse this storage for the next receiver.
	t->cfg.release(t->cfg.ctx, abort);
	return abort ? R2_TX_FAILED : R2_TX_IDLE;
}

void radio2_tx_abort(radio2_tx_t *t)
{
	if (t && t->active) (void)finish(t, true);
}

static bool emit(radio2_tx_t *t, radio2_tx_part_t part, uint16_t bits)
{
	return t->cfg.write(t->cfg.ctx, part, t->frame, bits);
}

static __attribute__((always_inline)) inline bool supported(const radio2_tx_config_t *c, bool ysf_only)
{
	if (!c || c->rx_only || c->profile != MODE_PROFILE_RADIO2 ||
	    !c->claim || !c->write || !c->drained || !c->release) return false;
	if (ysf_only && c->mode != RADIO_MODE_YSF) return false;
	switch (ysf_only ? RADIO_MODE_YSF : c->mode) {
	case RADIO_MODE_DSTAR:
		return !dstar_header_is_data(&c->header) && !(c->header.flags[0] & DSTAR_FLAG1_CONTROL) &&
		       c->encoder.s && c->encoder.est && c->encoder.p && c->encoder.buf;
	case RADIO_MODE_YSF:
		return c->modem && c->modem->rec_begin && c->modem->rec_frame && c->modem->rec_end && c->silence72;
	case RADIO_MODE_M17: {
		m17_type_t type;
		return c->codec2_begin && c->codec2_encode && c->codec2_end &&
		       m17_lsf_check_stream(&c->lsf, &type) == M17_OK && type.data_type == M17_DATA_VOICE;
	}
	default: return false;
	}
}

static bool ysf_boundary(radio2_tx_t *t, bool end)
{
	ysf_vd1_boundary_bytes(t->frame, &t->cfg.calls, end);
	return emit(t, end ? R2_TX_END : R2_TX_HEADER, YSF_FRAME_BITS);
}

static bool boundary(radio2_tx_t *t, bool end)
{
	uint8_t *p = t->frame;
	unsigned bits;
	if (t->cfg.mode == RADIO_MODE_DSTAR) {
		unsigned n = end ? DSTAR_TERMINATION_BITSYNC_BITS : DSTAR_BITSYNC_BITS;
		for (unsigned i = 0; i < n; i++) p[i] = !(i & 1);
		dstar_word_to_bits_msb(end ? DSTAR_TERMINATION_SYNC_WORD : DSTAR_FRAMESYNC_WORD,
		                       DSTAR_FRAMESYNC_BITS, p+n);
		n += DSTAR_FRAMESYNC_BITS;
		if (end) p[n++] = 0;
		else {
			dstar_header_encode_coded(&t->cfg.header, p+n);
			n += DSTAR_HEADER_CODED_BITS;
		}
		bits = n;
	} else if (t->cfg.mode == RADIO_MODE_YSF) {
		return ysf_boundary(t, end);
	} else if (end) {
		for (unsigned i = 0; i < M17_EOT_SYMBOLS/4; i++) p[i] = (i & 1) ? 0x5d : 0x55;
		bits = 2*M17_EOT_SYMBOLS;
	} else {
		memset(p, 0x77, M17_TX_DEFAULT_PREAMBLE_SYMBOLS/4);
		if (m17_lsf_frame_encode(&t->cfg.lsf, p+M17_TX_DEFAULT_PREAMBLE_SYMBOLS/4) != M17_OK) return false;
		bits = 2*M17_TX_DEFAULT_PREAMBLE_SYMBOLS + 8*M17_FRAME_BYTES;
	}
	return emit(t, end ? R2_TX_END : R2_TX_HEADER, bits);
}

static __attribute__((always_inline)) inline bool tx_begin(radio2_tx_t *t, const radio2_tx_config_t *c,
							    uint32_t now, bool ysf_only)
{
	if (!t || t->active || !supported(c, ysf_only) || !c->claim(c->ctx, c->mode)) return false;
	if (!ysf_only || c != &t->cfg) t->cfg = *c;
	t->active = true;
	t->seq = t->count = t->lich = 0;
	t->ysf_sent_cc = false;
	uint8_t mode = ysf_only ? RADIO_MODE_YSF : c->mode;
	if (mode == RADIO_MODE_DSTAR) {
		mbe2400_enc_init(&t->cfg.encoder);
		t->codec_open = true;
	} else if (mode == RADIO_MODE_M17) t->codec_open = c->codec2_begin(c->codec2_ctx);
	else t->codec_open = c->modem->rec_begin();
	if (!t->codec_open || !(ysf_only ? ysf_boundary(t, false) : boundary(t, false)) ||
	    (mode == RADIO_MODE_YSF && c->ysf_header_lead && !ysf_boundary(t, false))) {
		radio2_tx_abort(t);
		return false;
	}
	t->next_ms = now + 20;
	return true;
}

bool radio2_tx_begin(radio2_tx_t *t, const radio2_tx_config_t *c, uint32_t now)
{
	return tx_begin(t, c, now, false);
}

bool radio2_tx_ysf_begin(radio2_tx_t *t, const radio2_tx_config_t *c, uint32_t now)
{
	return tx_begin(t, c, now, true);
}

static const int16_t silence[160];

_Static_assert(DSTAR_HEADER_OPENING_BITS >= YSF_FRAME_BITS / 8u &&
               DSTAR_HEADER_OPENING_BITS >= M17_TX_DEFAULT_PREAMBLE_SYMBOLS / 4u + M17_FRAME_BYTES,
               "Radio 2 shared pack buffer fits each wire representation");

static bool dstar_block(radio2_tx_t *t, const int16_t *pcm)
{
	uint8_t voice[9], slow[3] = {0};
	mbe2400_enc_frame(&t->cfg.encoder, pcm, voice);
	dstar_bytes_to_bits_lsb(voice, sizeof voice, t->frame);
	if (t->seq == 0) dstar_word_to_bits_msb(DSTAR_RESYNC_WORD, DSTAR_RESYNC_BITS, t->frame+72);
	else {
		dstar_slow_data_scramble(slow);
		dstar_bytes_to_bits_lsb(slow, sizeof slow, t->frame+72);
	}
	t->seq = (t->seq+1) % DSTAR_RESYNC_INTERVAL_FRAMES;
	return emit(t, R2_TX_VOICE, DSTAR_FRAME_BITS);
}

static bool m17_block(radio2_tx_t *t, const int16_t *pcm, bool last)
{
	if (!t->cfg.codec2_encode(t->cfg.codec2_ctx, pcm, t->payload+8*t->count)) return false;
	if (++t->count < 2) {
		if (!last) return true;
		if (!t->cfg.codec2_encode(t->cfg.codec2_ctx, silence, t->payload+8)) return false;
	}
	uint16_t fn = t->seq | (last ? 0x8000u : 0);
	if (m17_stream_frame_encode_lsf(&t->cfg.lsf, t->lich, fn, t->payload, t->frame) != M17_OK) return false;
	t->count = 0;
	t->seq = (t->seq+1) & 0x7fff;
	t->lich = (t->lich+1) % 6;
	return emit(t, R2_TX_VOICE, M17_FRAME_BYTES*8);
}

static bool ysf_block(radio2_tx_t *t, const uint8_t *air, bool last)
{
	do {
		// Accumulate protected words in their final VCH slots.
		uint8_t *vch = t->frame + 39u + 18u * t->count;
		memcpy(vch, air, 9u);
		air = t->cfg.silence72;
	} while (++t->count < 5 && last);
	if (t->count < 5) return true;
	t->count = 0;
	ysf_vd1_voice_bytes(t->frame, &t->cfg.calls, t->seq);
	t->seq = (t->seq + 1u) % 4u;
	t->ysf_sent_cc = true;
	return emit(t, R2_TX_VOICE, YSF_FRAME_BITS);
}

radio2_tx_result_t radio2_tx_ysf_end(radio2_tx_t *t, uint32_t now)
{
	if (!t || !t->active) return R2_TX_IDLE;
	if (t->cfg.mode != RADIO_MODE_YSF) return R2_TX_FAILED;
	if (t->draining) return R2_TX_DRAIN;
	if (((t->count || !t->ysf_sent_cc) && !ysf_block(t, t->cfg.silence72, true)) || !ysf_boundary(t, true))
		return finish(t, true);
	// Leave the modem's route intact until the final symbol drains. An
	// early release can leave two headers, a padded frame and the terminator.
	t->draining = true;
	// Four 100 ms frames round up to 14 x 30 ms provider chunks.
	// Allow the empty dwell (30 ms) and final query/stop (50 ms).
	t->next_ms = now + 500u;
	return R2_TX_DRAIN;
}

radio2_tx_result_t radio2_tx_poll(radio2_tx_t *t, uint32_t now)
{
	if (!t || !t->active) return R2_TX_IDLE;
	if (t->draining && t->cfg.drained(t->cfg.ctx)) return finish(t, false);
	if ((int32_t)(now-t->next_ms) >= (t->draining ? 0 : 20)) return finish(t, true);
	return t->draining ? R2_TX_DRAIN : R2_TX_WAIT;
}

radio2_tx_result_t radio2_tx_ysf_step(radio2_tx_t *t, uint32_t now, bool last)
{
	if (t && t->active && t->cfg.mode != RADIO_MODE_YSF) return R2_TX_FAILED;
	radio2_tx_result_t state = radio2_tx_poll(t, now);
	if (state != R2_TX_WAIT || (int32_t)(now-t->next_ms) < 0) return state;
	uint8_t air[9];
	if (!t->cfg.modem->rec_frame(air)) return R2_TX_WAIT;
	if (!ysf_block(t, air, last)) return finish(t, true);
	t->next_ms += 20;
	return last ? radio2_tx_ysf_end(t, now) : R2_TX_ACCEPTED;
}

radio2_tx_result_t radio2_tx_step(radio2_tx_t *t, uint32_t now, const int16_t pcm[160], bool last)
{
	if (t && t->active && t->cfg.mode == RADIO_MODE_YSF) return radio2_tx_ysf_step(t, now, last);
	radio2_tx_result_t state = radio2_tx_poll(t, now);
	if (state != R2_TX_WAIT || (int32_t)(now-t->next_ms) < 0) return state;
	if (!pcm && !last) return finish(t, true);
	// PTT release can arrive after PCM capture has already stopped.
	if (!pcm) pcm = silence;
	bool ok = t->cfg.mode == RADIO_MODE_M17 ? m17_block(t, pcm, last) : dstar_block(t, pcm);
	if (!ok) return finish(t, true);
	t->next_ms += 20;
	if (!last) return R2_TX_ACCEPTED;
	close_codec(t);
	if (!boundary(t, true)) return finish(t, true);
	t->draining = true;
	t->next_ms = now + 350; // remaining header lead, padded voice and trailer
	return R2_TX_DRAIN;
}
