// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
//
// Bounded real M17 Radio-mode/audio receive service on RT-4D.
//
// This is the MIT glue between the clean-room M17 stream/voice adapter, the
// external lean Codec 2 3200 decoder boundary (m17_rx_voice_lean_backend), the
// borrowed RT-4D pools (m17_rx_voice_mem) and hal_audio_t (RT-4D: rt4d_audio).
// It does not include Codec 2 source or headers and never heap-allocates.
//
// Admission uses the existing mode_profile/mode_pack rules; the service never
// edits the stored profile or loads a pack itself.  The active mode is
// exclusive: open acquires all three borrowed pools (storage buffer, P25/NXDN
// idle memory and the D-STAR controller pool) and starts the 20 ms audio block
// callback; close/release stops the stream, closes the decoder and returns the
// pools in reverse order.  A live call or TX defers release and preserves the
// active state until the call ends (tick retries).  Profile loss or a failed
// open restores the FM route.
#ifndef RFOUNDRY_RADIO2_M17_H
#define RFOUNDRY_RADIO2_M17_H

#include <stdbool.h>
#include "radio2_rx_hint.h"
#include <stddef.h>
#include <stdint.h>

#include "hal_audio.h"
#include "m17/m17_rx_stream.h"
#include "m17/m17_rx_voice.h"
#include "m17/m17_rx_voice_lean_backend.h"
#include "m17/m17_rx_voice_mem.h"
#include "mode/mode_pack.h"
#include "mode/mode_profile.h"

#define RADIO2_M17_ARENA3 2064u
#define RADIO2_M17_FRAME_MS	40u	// one 192-symbol M17 frame at 4800 sym/s

typedef enum {
	RADIO2_M17_OK = 0,
	RADIO2_M17_UNAVAILABLE,	// profile/policy/installed/audio/memory refusal
	RADIO2_M17_BUSY,	// call/TX busy: deferred, active state kept
	RADIO2_M17_FAILED,	// memory/backend/audio start failure: baseline restored
} radio2_m17_result_t;

typedef void (*radio2_m17_pcm_fn)(const int16_t pcm[M17_RX_VOICE_CODEC_SAMPLES], void *ctx);

typedef struct {
	uint32_t installed;		// MODE_PACK_BIT(MODE_PACK_ID_M17) required
	uint32_t enabled;
	uint8_t policy;			// mode_pack_policy_t
	uint8_t profile;		// current mode_profile value; service never writes it
	bool d106_clock;		// 30 ms batches feeding a 20 ms audio clock
	bool (*busy)(void *ctx);	// true while TX or another air mode owns the radio
	void *ctx;
	const hal_audio_t *audio;	// 20 ms PCM block sink (RT-4D: &rt4d_audio)
	bool (*mem_acquire)(m17_rx_voice_mem_t *out, void *ctx);
	void (*mem_release)(m17_rx_voice_mem_t *mem, void *ctx);
	void (*restore_fm)(void *ctx);	// analog FM audio/route after release/errors
	radio2_m17_pcm_fn pcm_cb;	// optional 20 ms PCM observer (host proof)
	void *pcm_ctx;
} radio2_m17_config_t;

typedef struct {
	bool ready;
	bool active;
	bool audio_started;
	bool speaker_on;
	radio2_rx_hint_t rx_hint;
	bool playing;	// latest audio callback decoded an admitted voice block
	bool pending_release;
	bool mem_owned;
	bool prime_playout;
	uint8_t d106_ticks; // pending 10 ms receive clock intervals
	radio2_m17_config_t cfg;	// normalized copy; cfg.profile is read-only state
#if !RT4D_R2_SHARED_RX
	m17_rx_stream_t rx;
#endif
	m17_rx_voice_t voice;
	m17_rx_voice_lean_backend_t backend;
	m17_rx_voice_mem_t mem;
	uint32_t opens_ok;
	uint32_t profile_denials;
	uint32_t busy_defers;
	uint32_t activate_failures;
	uint32_t release_busy_defers;
	uint32_t profile_releases;
	uint32_t restores_fm;
	uint32_t events;
	uint32_t lsf_events;
	uint32_t frame_events;
	uint32_t miss_events;
	uint32_t timeout_events;
	uint32_t blocks_decoded;
	uint32_t samples_decoded;
	uint32_t pcm_nonzero_blocks;
	uint32_t pcm_zero_blocks;
	int32_t pcm_peak;
	uint32_t last_feed_ms;
} radio2_m17_service_t;

// Validate the service binding without touching pools/audio.  Profile is
// normalized like mode_control_t; no stored setting is modified.
bool radio2_m17_init(radio2_m17_service_t *svc, const radio2_m17_config_t *cfg);

// Update admission for the next open; an active call is preserved while busy
// and released once idle when the new profile no longer admits M17.
void radio2_m17_set_profile(radio2_m17_service_t *svc, uint8_t profile);

// Load/bind the lean backend to the borrowed pools, start the M17 stream adapter
// and the 20 ms audio callback.  Refuses Radio 1/profile/policy/busy without
// acquiring memory or starting audio; failures restore FM and release memory.
radio2_m17_result_t radio2_m17_open(radio2_m17_service_t *svc, uint32_t now_ms);

// Feed packed hard dibits (D1 06 payload: 144 symbols in 36 bytes at 4800).
size_t radio2_m17_push_dibits(radio2_m17_service_t *svc, const uint8_t *packed_dibits,
			      size_t n_symbols, uint32_t now_ms);

// Before a discontinuous D106 record. Completed audio remains queued.
void radio2_m17_gap(radio2_m17_service_t *svc);

// Radio task only, before a manual receive retune. Discard queued old-frequency audio.
void radio2_m17_abort_rx(radio2_m17_service_t *svc);

// Idle release: stops audio, closes decoder and returns borrowed pools.  A
// live call or TX defers and keeps the active state; tick finishes it.
radio2_m17_result_t radio2_m17_release(radio2_m17_service_t *svc, bool restore_fm);

// Radio-task poll: tick the 40 ms stream timeout when no frame completed and
// finish a deferred/final release once the call and TX are idle.  Returns true
// when this call completed the release.
bool radio2_m17_tick(radio2_m17_service_t *svc, uint32_t now_ms);

bool radio2_m17_call_active(const radio2_m17_service_t *svc);

#endif /* RFOUNDRY_RADIO2_M17_H */
