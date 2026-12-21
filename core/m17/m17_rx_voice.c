// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// M17 Stream Voice (Codec 2 3200) decode/audio adapter (m17_rx_voice.h).
#include "m17_rx_voice.h"

#include <string.h>

static void clear_queue(m17_rx_voice_t *v)
{
	v->q_head = 0u;
	v->q_tail = 0u;
	v->q_count = 0u;
	v->q_half = 0u;
	memset(v->q_flags, 0, sizeof(v->q_flags));
}

static void close_codec(m17_rx_voice_t *v)
{
	if (v->codec != NULL && v->ops != NULL && v->ops->destroy != NULL) {
		v->ops->destroy(v->ops->ctx, v->codec);
	}
	v->codec = NULL;
	v->active = false;
	v->have_seq = false;
	clear_queue(v);
}

static int open_codec(m17_rx_voice_t *v)
{
	close_codec(v);
	if (v->ops == NULL || v->ops->create == NULL) {
		return M17_RX_VOICE_ERR_NO_CODEC;
	}
	v->codec = v->ops->create(v->ops->ctx);
	if (v->codec == NULL) {
		return M17_RX_VOICE_ERR_NO_CODEC;
	}
	return M17_RX_VOICE_OK;
}

static int finish(m17_rx_voice_t *v, m17_rx_voice_result_t *info, int status)
{
	if (info != NULL) {
		info->status = status;
	}
	if (status != M17_RX_VOICE_OK) {
		v->refused++;
	}
	return status;
}

int m17_rx_voice_init(m17_rx_voice_t *v, const m17_rx_voice_codec_ops_t *ops)
{
	int st;

	if (v == NULL) {
		return M17_RX_VOICE_ERR_ARG;
	}
	memset(v, 0, sizeof(*v));
	if (ops == NULL || ops->create == NULL || ops->destroy == NULL ||
	    ops->decode == NULL) {
		return M17_RX_VOICE_ERR_NO_CODEC;
	}
	v->ops = ops;
	st = open_codec(v);
	if (st != M17_RX_VOICE_OK) {
		v->ops = NULL;
		return st;
	}
	return M17_RX_VOICE_OK;
}

void m17_rx_voice_close(m17_rx_voice_t *v)
{
	if (v == NULL) {
		return;
	}
	close_codec(v);
	memset(v, 0, sizeof(*v));
}

void m17_rx_voice_discard(m17_rx_voice_t *v)
{
	close_codec(v);
}

void m17_rx_voice_reset(m17_rx_voice_t *v)
{
	const m17_rx_voice_codec_ops_t *ops;

	if (v == NULL) {
		return;
	}
	ops = v->ops;
	close_codec(v);
	memset(v, 0, sizeof(*v));
	v->ops = ops;
}

static int handle_lsf(m17_rx_voice_t *v, const m17_rx_stream_event_t *ev,
		      m17_rx_voice_result_t *info)
{
	m17_type_t ty;
	int st = m17_lsf_check_stream(&ev->lsf, &ty);

	// Any direct LSF ends the previous call, valid or not.  Encrypted,
	// signed, reserved, Packet, unsupported or CRC-failed LSFs never open a
	// decoder and never produce PCM.
	close_codec(v);
	if (ev->status != M17_OK || !ev->lsf_direct || !ev->lsf_known ||
	    !ev->lsf_supported || st != M17_OK) {
		return finish(v, info, M17_RX_VOICE_ERR_REFUSED);
	}
	if (ty.data_type != M17_DATA_VOICE) {
		// Data and Voice+Data streams are not Voice 3200: no decode.
		return finish(v, info, M17_RX_VOICE_ERR_UNSUPPORTED);
	}
	st = open_codec(v);
	if (st != M17_RX_VOICE_OK) {
		return finish(v, info, st);
	}
	v->data_type = ty.data_type;
	v->active = true;
	return M17_RX_VOICE_OK;
}

static int handle_frame(m17_rx_voice_t *v, const m17_rx_stream_event_t *ev,
			int16_t pcm[M17_RX_VOICE_PCM_SAMPLES],
			m17_rx_voice_result_t *info)
{
	m17_type_t ty;
	bool gap;
	uint16_t missed;
	int st;

	if (ev->status != M17_OK || !ev->payload_valid || !ev->lsf_known ||
	    !ev->lsf_supported || m17_lsf_check_stream(&ev->lsf, &ty) != M17_OK) {
		// Generic structural/format/policy gate: FEC failure, withheld
		// payload, invalid/unsupported LSF or encrypted stream fails closed
		// immediately (decoder and any stale queued output cleared).
		close_codec(v);
		return finish(v, info, M17_RX_VOICE_ERR_REFUSED);
	}
	if (ty.data_type != M17_DATA_VOICE) {
		close_codec(v);
		return finish(v, info, M17_RX_VOICE_ERR_UNSUPPORTED);
	}
	if (!v->active || v->codec == NULL) {
		// Late entry: start decoding only at the first payload released
		// after the LSF has been rebuilt and validated.  Continue an
		// existing session without resetting decoder state.
		st = open_codec(v);
		if (st != M17_RX_VOICE_OK) {
			return finish(v, info, st);
		}
		v->active = true;
	}
	v->data_type = ty.data_type;

	gap = ev->gap_detected || ev->missed_frames != 0u;
	missed = ev->missed_frames;
	if (v->have_seq) {
		uint16_t delta = (uint16_t)((ev->seq - v->last_seq) & 0x7FFFu);

		if (delta > 1u) {
			gap = true;
			if (missed == 0u) {
				missed = (uint16_t)(delta - 1u);
			}
		}
	}

	for (unsigned k = 0u; k < M17_RX_VOICE_CODEC_FRAMES; k++) {
		const uint8_t *bits = &ev->payload[k * M17_RX_VOICE_CODEC_BYTES];
		int16_t *out = &pcm[k * M17_RX_VOICE_CODEC_SAMPLES];
		int dst = v->ops->decode(v->ops->ctx, v->codec, out, bits);

		if (dst != 0) {
			v->decode_errors++;
			memset(pcm, 0, M17_RX_VOICE_PCM_SAMPLES * sizeof(int16_t));
			// Decoder failure fails closed for both queued and direct event
			// paths: clear call state, queue and codec immediately.
			close_codec(v);
			return finish(v, info, M17_RX_VOICE_ERR_DECODE);
		}
	}

	v->payloads_decoded++;
	v->samples_decoded += M17_RX_VOICE_PCM_SAMPLES;
	if (gap) {
		v->gaps++;
	}
	v->last_seq = ev->seq;
	v->have_seq = true;
	if (info != NULL) {
		info->pcm_valid = true;
		info->end_of_stream = ev->end_of_stream;
		info->gap_detected = gap;
		info->late_entry = ev->lsf_from_late_entry;
		info->seq = ev->seq;
		info->missed_frames = missed;
	}
	if (ev->end_of_stream) {
		// Final payload decoded; drop the decoder so the next call starts
		// from fresh Codec 2 state.
		close_codec(v);
	}
	return M17_RX_VOICE_OK;
}

int m17_rx_voice_event(m17_rx_voice_t *v, const m17_rx_stream_event_t *ev,
		       int16_t pcm[M17_RX_VOICE_PCM_SAMPLES],
		       m17_rx_voice_result_t *info)
{
	int st;

	if (pcm != NULL) {
		memset(pcm, 0, M17_RX_VOICE_PCM_SAMPLES * sizeof(int16_t));
	}
	if (info != NULL) {
		memset(info, 0, sizeof(*info));
	}
	if (v == NULL || ev == NULL || pcm == NULL) {
		return M17_RX_VOICE_ERR_ARG;
	}
	if (info != NULL) {
		info->m17_status = ev->status;
	}
	if (v->ops == NULL) {
		// No external decoder backend: report unavailable, never PCM.
		if (info != NULL) {
			info->status = M17_RX_VOICE_ERR_NO_CODEC;
		}
		return M17_RX_VOICE_ERR_NO_CODEC;
	}
	v->events++;
	switch (ev->stage) {
	case M17_RX_STREAM_STAGE_LSF:
		st = handle_lsf(v, ev, info);
		break;
	case M17_RX_STREAM_STAGE_FRAME:
		st = handle_frame(v, ev, pcm, info);
		break;
	case M17_RX_STREAM_STAGE_MISS:
		if (ev->status == M17_ERR_TIMEOUT || ev->end_of_stream) {
			close_codec(v);
			if (info != NULL) {
				info->end_of_stream = true;
			}
		}
		st = M17_RX_VOICE_OK;
		break;
	default:
		st = finish(v, info, M17_RX_VOICE_ERR_ARG);
		break;
	}
	if (info != NULL) {
		info->status = st;
	}
	return st;
}

static int handle_frame_queued(m17_rx_voice_t *v, const m17_rx_stream_event_t *ev,
			       m17_rx_voice_result_t *info)
{
	m17_type_t ty;
	bool gap;
	uint16_t missed;
	uint8_t idx;
	int st;

	if (ev->status != M17_OK || !ev->payload_valid || !ev->lsf_known ||
	    !ev->lsf_supported || m17_lsf_check_stream(&ev->lsf, &ty) != M17_OK) {
		// Structural/format/policy rejection clears queued stale audio and
		// closes the decoder for this call (no late playback).
		close_codec(v);
		return finish(v, info, M17_RX_VOICE_ERR_REFUSED);
	}
	if (ty.data_type != M17_DATA_VOICE) {
		close_codec(v);
		return finish(v, info, M17_RX_VOICE_ERR_UNSUPPORTED);
	}
	if (!v->active || v->codec == NULL) {
		st = open_codec(v);
		if (st != M17_RX_VOICE_OK) {
			return finish(v, info, st);
		}
		v->active = true;
	}
	v->data_type = ty.data_type;

	gap = ev->gap_detected || ev->missed_frames != 0u;
	missed = ev->missed_frames;
	if (v->have_seq) {
		uint16_t delta = (uint16_t)((ev->seq - v->last_seq) & 0x7FFFu);

		if (delta > 1u) {
			gap = true;
			if (missed == 0u) {
				missed = (uint16_t)(delta - 1u);
			}
		}
	}
	if (v->q_count >= M17_RX_VOICE_QUEUE_DEPTH) {
		v->decode_errors++;
		if (ev->end_of_stream) {
			close_codec(v);
		}
		return finish(v, info, M17_RX_VOICE_ERR_DECODE);
	}
	idx = v->q_tail;
	memcpy(v->q_payload[idx], ev->payload, M17_RX_VOICE_PAYLOAD_BYTES);
	v->q_flags[idx] = ev->end_of_stream ? 1u : 0u;
	v->q_tail = (uint8_t)((idx + 1u) % M17_RX_VOICE_QUEUE_DEPTH);
	v->q_count++;
	if (gap) {
		v->gaps++;
	}
	v->last_seq = ev->seq;
	v->have_seq = true;
	if (info != NULL) {
		info->end_of_stream = ev->end_of_stream;
		info->gap_detected = gap;
		info->late_entry = ev->lsf_from_late_entry;
		info->seq = ev->seq;
		info->missed_frames = missed;
	}
	return M17_RX_VOICE_OK;
}

int m17_rx_voice_event_queued(m17_rx_voice_t *v, const m17_rx_stream_event_t *ev,
			      m17_rx_voice_result_t *info)
{
	int st;

	if (info != NULL) {
		memset(info, 0, sizeof(*info));
	}
	if (v == NULL || ev == NULL) {
		return M17_RX_VOICE_ERR_ARG;
	}
	if (info != NULL) {
		info->m17_status = ev->status;
	}
	if (v->ops == NULL) {
		if (info != NULL) {
			info->status = M17_RX_VOICE_ERR_NO_CODEC;
		}
		return M17_RX_VOICE_ERR_NO_CODEC;
	}
	v->events++;
	switch (ev->stage) {
	case M17_RX_STREAM_STAGE_LSF:
		st = handle_lsf(v, ev, info);
		break;
	case M17_RX_STREAM_STAGE_FRAME:
		st = handle_frame_queued(v, ev, info);
		break;
	case M17_RX_STREAM_STAGE_MISS:
		if (ev->status == M17_ERR_TIMEOUT || ev->end_of_stream) {
			close_codec(v);
			if (info != NULL) {
				info->end_of_stream = true;
			}
		}
		st = M17_RX_VOICE_OK;
		break;
	default:
		st = finish(v, info, M17_RX_VOICE_ERR_ARG);
		break;
	}
	if (info != NULL) {
		info->status = st;
	}
	return st;
}

bool m17_rx_voice_audio_block(m17_rx_voice_t *v,
			      int16_t pcm[M17_RX_VOICE_CODEC_SAMPLES])
{
	uint8_t idx;
	bool eos;
	int st;

	if (pcm == NULL) {
		return false;
	}
	memset(pcm, 0, M17_RX_VOICE_CODEC_SAMPLES * sizeof(int16_t));
	if (v == NULL || !v->active || v->codec == NULL || v->ops == NULL ||
	    v->ops->decode == NULL || v->q_count == 0u) {
		return false;
	}
	idx = v->q_head;
	eos = (v->q_flags[idx] & 1u) != 0u;
	st = v->ops->decode(v->ops->ctx, v->codec, pcm,
			    &v->q_payload[idx][(size_t)v->q_half * M17_RX_VOICE_CODEC_BYTES]);
	if (st != 0) {
		v->decode_errors++;
		memset(pcm, 0, M17_RX_VOICE_CODEC_SAMPLES * sizeof(int16_t));
		// Decoder failure fails closed: clear current/queued stale output.
		close_codec(v);
		return false;
	}
	v->samples_decoded += M17_RX_VOICE_CODEC_SAMPLES;
	if (v->q_half == 0u) {
		v->q_half = 1u;
		return true;
	}
	v->q_half = 0u;
	v->q_head = (uint8_t)((idx + 1u) % M17_RX_VOICE_QUEUE_DEPTH);
	v->q_count--;
	v->payloads_decoded++;
	if (eos) {
		close_codec(v);
	}
	return true;
}

bool m17_rx_voice_audio_pending(const m17_rx_voice_t *v)
{
	return v != NULL && v->q_count != 0u;
}
