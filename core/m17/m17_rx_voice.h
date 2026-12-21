// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
//
// M17 Stream Voice (Codec 2 3200) decode/audio adapter around m17_rx_stream.
//
// A Voice Stream payload carries 128 bits = two packed 64-bit Codec 2 3200
// frames (8 bytes each, MSB first; 160 samples / 20 ms at 8 kHz per native
// frame), so one 40 ms M17 frame produces 320 signed 16-bit 8 kHz PCM samples.
// The adapter validates each m17_rx_stream event, refuses encrypted,
// unsupported, non-Voice and undecoded payloads (zeroing PCM), splits accepted
// payloads into native Codec 2 frames and calls a caller-supplied decoder
// backend.
//
// This file is MIT-licensed and contains no Codec 2 source or headers.  The
// external LGPL v2.1 Codec 2 library is supplied at build time by the caller;
// without a backend m17_rx_voice_init() returns M17_RX_VOICE_ERR_NO_CODEC and
// no PCM is ever produced.  A host backend for external Codec 2 1.3.0 lives
// under tools/e2e/m17_voice/ and is not part of the default firmware build.
#ifndef RFOUNDRY_M17_RX_VOICE_H
#define RFOUNDRY_M17_RX_VOICE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "m17.h"
#include "m17_rx_stream.h"

#ifdef __cplusplus
extern "C" {
#endif

#define M17_RX_VOICE_RATE_HZ		8000u
#define M17_RX_VOICE_CODEC_SAMPLES	160u	// Codec 2 3200: 20 ms at 8 kHz
#define M17_RX_VOICE_CODEC_BYTES	8u	// 64 packed bits, MSB first
#define M17_RX_VOICE_CODEC_FRAMES	2u	// two native frames per 128-bit payload
#define M17_RX_VOICE_PCM_SAMPLES	320u	// 40 ms at 8 kHz
#define M17_RX_VOICE_PAYLOAD_BYTES	M17_STREAM_PAYLOAD_BYTES
#define M17_RX_VOICE_QUEUE_DEPTH	4u	// audio-facing deferred payload queue

typedef enum {
	M17_RX_VOICE_OK = 0,
	M17_RX_VOICE_ERR_ARG = -1,
	M17_RX_VOICE_ERR_NO_CODEC = -2,		// backend absent or create failed
	M17_RX_VOICE_ERR_REFUSED = -3,		// event withheld by engine/policy
	M17_RX_VOICE_ERR_UNSUPPORTED = -4,	// supported stream, not Voice 3200
	M17_RX_VOICE_ERR_DECODE = -5		// backend failed; PCM withheld
} m17_rx_voice_status_t;

// External decoder backend.  create() returns an opaque decoder state or NULL.
// decode() fills pcm[160] with signed 8 kHz PCM from one packed 64-bit
// Codec 2 3200 frame and returns 0 on success, nonzero on failure.  The caller
// owns the backend and its codec state; the adapter never heap-allocates.
typedef struct {
	void *ctx;
	void *(*create)(void *ctx);
	void (*destroy)(void *ctx, void *codec);
	int (*decode)(void *ctx, void *codec,
		      int16_t pcm[M17_RX_VOICE_CODEC_SAMPLES],
		      const uint8_t bits[M17_RX_VOICE_CODEC_BYTES]);
} m17_rx_voice_codec_ops_t;

typedef struct {
	int status;			// M17_RX_VOICE_OK or a negative status
	int m17_status;			// source event status (M17_OK or m17_status_t)
	bool pcm_valid;			// pcm holds decoded PCM from a received Voice frame
	bool end_of_stream;		// final payload (FN bit 15) or timeout
	bool gap_detected;		// missed frame(s) before this payload
	bool late_entry;		// LSF came from late entry
	uint16_t seq;			// low 15-bit FN of this payload
	uint16_t missed_frames;		// FN gap count before this payload
} m17_rx_voice_result_t;

typedef struct {
	const m17_rx_voice_codec_ops_t *ops;
	void *codec;			// backend decoder instance
	bool active;			// inside a Voice call (decoder ready)
	bool have_seq;
	uint8_t data_type;
	uint16_t last_seq;
	uint32_t events;		// events handled
	uint32_t payloads_decoded;	// payloads turned into PCM
	uint32_t samples_decoded;	// PCM samples produced
	uint32_t refused;		// events that produced no PCM by policy
	uint32_t decode_errors;		// backend decode failures
	uint32_t gaps;			// payloads delivered after a gap
	// Deferred audio path: validated payloads queued for 20 ms audio callbacks.
	uint8_t q_payload[M17_RX_VOICE_QUEUE_DEPTH][M17_RX_VOICE_PAYLOAD_BYTES];
	uint8_t q_flags[M17_RX_VOICE_QUEUE_DEPTH];	// bit 0: EoS payload
	uint8_t q_head, q_tail, q_count, q_half;
} m17_rx_voice_t;

// Create the adapter and external decoder.  Returns M17_RX_VOICE_ERR_NO_CODEC
// (and leaves the adapter closed) when ops is NULL/incomplete or create fails.
int m17_rx_voice_init(m17_rx_voice_t *v, const m17_rx_voice_codec_ops_t *ops);
// Destroy the external decoder and clear all state/counters.
void m17_rx_voice_close(m17_rx_voice_t *v);
// Forfeit stalled playout, preserving the bound codec operations and counters.
void m17_rx_voice_discard(m17_rx_voice_t *v);
// Abort a call (retune, profile change): decoder state is discarded, ops stays
// valid so a later LSF or late entry can start a fresh decoder instance.
void m17_rx_voice_reset(m17_rx_voice_t *v);

// Handle one m17_rx_stream event.  On success with pcm_valid, pcm receives 320
// signed 8 kHz samples (two Codec 2 3200 frames, 40 ms).  On every other
// outcome pcm is zeroed and pcm_valid is false; info (optional) is filled.
// LSF/MISS events can return M17_RX_VOICE_OK with pcm_valid false.
int m17_rx_voice_event(m17_rx_voice_t *v, const m17_rx_stream_event_t *ev,
		       int16_t pcm[M17_RX_VOICE_PCM_SAMPLES],
		       m17_rx_voice_result_t *info);

// Audio-facing deferred path (radio-task audio callback binding): queue each
// validated Voice payload instead of decoding all 320 samples at once.  One
// call to m17_rx_voice_audio_block() decodes one 160-sample/20 ms Codec 2
// frame into pcm; it returns true when a queued frame was decoded (including
// digital silence) and false (with pcm zeroed) when the queue is empty, the
// call ended, or the backend failed.  The queued path preserves the exact
// per-frame decode order and state of m17_rx_voice_event().
int m17_rx_voice_event_queued(m17_rx_voice_t *v, const m17_rx_stream_event_t *ev,
			      m17_rx_voice_result_t *info);
bool m17_rx_voice_audio_block(m17_rx_voice_t *v,
			      int16_t pcm[M17_RX_VOICE_CODEC_SAMPLES]);
bool m17_rx_voice_audio_pending(const m17_rx_voice_t *v);

#ifdef __cplusplus
}
#endif

#endif
