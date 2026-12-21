// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// Radio 2 YSF working-set pack binding (host-testable prototype).
// Reuses RFMP mode_pack/mode_loader/mode_storage and the Radio 2 profile gate.
// The AMBE+2 decoder is NOT included: the caller supplies a separately built external
// codec backend through radio2_ysf_codec_ops_t or a modem frame sink.
#ifndef RFOUNDRY_RADIO2_YSF_H
#define RFOUNDRY_RADIO2_YSF_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "hal_audio.h"
#include "hal_flash.h"
#include "mode/mode_loader.h"
#include "mode/mode_pack.h"
#include "mode/mode_profile.h"
#include "mode/mode_storage.h"
#include "ysf/ysf_rx_stream.h"
#if defined(YSF_D107_RX) && YSF_D107_RX
#include "ysf_d107_state.h"
_Static_assert(sizeof(rt4d_ysf_rx_t) <= sizeof(ysf_frame_t), "D107 frame overlay");
#endif

#define RADIO2_YSF_PACK_MAGIC		0x52325950u	// "R2YP" in RFMP descriptor order
#define RADIO2_YSF_PACK_API		1u
#define RADIO2_YSF_WINDOW_BYTES		256u
#define RADIO2_YSF_ENTRY_VOICE_AUDIO	1u
#define RADIO2_YSF_FLAG_VOICE		0x01u
#define RADIO2_YSF_RATE_HZ		8000u
#define RADIO2_YSF_PCM_SAMPLES		160u
#define RADIO2_YSF_VOICE_BITS		49u
#define RADIO2_YSF_VOICE_BYTES		7u	// 49 bits packed MSB-first in 7 bytes
#define RADIO2_YSF_QUEUE		16u

// Expanded 256 B working-set descriptor (RFMP payload, optionally LZ4 compressed).
typedef struct {
	uint32_t magic;
	uint16_t header_size;
	uint16_t api_version;
	uint8_t mode_id;
	uint8_t flags;
	uint8_t queue_depth;
	uint8_t reserved0;
	uint16_t entry_id;
	uint16_t audio_block_samples;
	uint16_t voice_bits;
	uint16_t voice_bytes;
	uint32_t sample_rate_hz;
	uint32_t rx_state_bytes;
	uint32_t codec_state_bytes;
	char mode_name[16];
	char codec_name[16];
	uint8_t reserved[192];
} radio2_ysf_pack_t;

_Static_assert(sizeof(radio2_ysf_pack_t) == RADIO2_YSF_WINDOW_BYTES,
	       "YSF pack window descriptor size");

// External AMBE+2 decode boundary (no codec code or tables in this MIT tree).
// reset: initialise codec state for a new call/stream.
// decode: 49-bit AMBE+2 half-rate payload -> 160 PCM samples (8 kHz, signed 16-bit); 0 on success.
typedef struct {
	void (*reset)(void *state);
	int (*decode)(void *state, const uint8_t bits[49], int16_t pcm[RADIO2_YSF_PCM_SAMPLES]);
} radio2_ysf_codec_ops_t;

#if defined(YSF_MODEM_SINK) && YSF_MODEM_SINK
// Target-only clean-room frame sink (compile-time bench gate, default off). radio2_ysf applies
// the in-tree MIT ambeFecEncode to each recovered 49-bit YSF payload and hands the 9-byte 72-bit
// AMBE+2 air frame to these callbacks. Open and close bracket the
// YSF engine session; begin/end bracket one received call; frame is one 20 ms frame from the
// audio-clock callback. Any false result fails closed (no software codec fallback).
#define RADIO2_YSF_AIR_FRAME_BYTES 9u
typedef struct {
	bool (*open)(void *ctx);
	void (*close)(void *ctx);
	bool (*begin)(void *ctx);
	bool (*frame)(const uint8_t frame[RADIO2_YSF_AIR_FRAME_BYTES], void *ctx);
	void (*end)(void *ctx);
} radio2_ysf_frame_sink_t;
#endif

// Borrowed 4 KB-class workspace: ysf_rx_stream + frame + 16 x 49-bit voice queue.
// Fits the existing shared STORAGE_SECTOR buffer and the 3,552 B budget.
typedef struct {
#if defined(YSF_D107_RX) && YSF_D107_RX
	union { ysf_rx_stream_t stream; rt4d_ysf_scan_t scan; };
	union { ysf_frame_t frame; rt4d_ysf_rx_t samples; };
#else
	ysf_rx_stream_t stream;
	ysf_frame_t frame;
#endif
	uint8_t queue[RADIO2_YSF_QUEUE][RADIO2_YSF_VOICE_BYTES];
	uint8_t q_head, q_tail, q_count;
} radio2_ysf_mem_t;

_Static_assert(sizeof(radio2_ysf_mem_t) <= 4096u, "YSF working set fits 4 KB lend");
_Static_assert(sizeof(radio2_ysf_mem_t) <= 3552u, "YSF working set fits 3,552 B budget");

typedef enum {
	RADIO2_YSF_OK = 0,
	RADIO2_YSF_UNAVAILABLE,	// profile/policy/installed/slot/codec refusal, no load attempted
	RADIO2_YSF_BUSY,	// call/TX busy: deferred
	RADIO2_YSF_FAILED,	// read/CRC/expand/ABI/audio/codec failure: loader fell back
} radio2_ysf_result_t;

typedef void (*radio2_ysf_pcm_fn)(const int16_t pcm[RADIO2_YSF_PCM_SAMPLES], void *ctx);

typedef struct {
	const hal_flash_t *flash;	// read-only RFMP slot (NULL when using ram_pack only)
	uint32_t slot_address;
	uint32_t slot_length;
	uint32_t installed;		// MODE_PACK_BIT(MODE_PACK_ID_YSF) required
	uint32_t enabled;
	uint8_t policy;			// mode_pack_policy_t
	uint8_t profile;		// current mode_profile value; service never writes it
	bool (*busy)(void *ctx);	// true while a call or TX is active
	void *ctx;
	const hal_audio_t *audio;	// PCM block sink
	radio2_ysf_pcm_fn pcm_cb;	// optional observer of decoded 20 ms PCM
	void *pcm_ctx;
	const uint8_t *ram_pack;	// optional complete RFMP image (host/read-only source)
	uint32_t ram_pack_len;
	radio2_ysf_mem_t *(*mem_acquire)(void *ctx);	// borrow 4 KB workspace while active
	void (*mem_release)(void *ctx);
	const radio2_ysf_codec_ops_t *codec_ops;	// external AMBE+2 boundary; NULL fails closed
	void *codec_state;		// caller-owned decoder state
#if defined(YSF_MODEM_SINK) && YSF_MODEM_SINK
	const radio2_ysf_frame_sink_t *frame_sink;	// target-only bench frame sink; exclusive with codec_ops
	void *frame_sink_ctx;
#endif
} radio2_ysf_config_t;

// Isolated Radio 2 bench adapter for a caller-authorized YSF session.
// Use one serial owner, never concurrently with the native stream queue.
// Owner opens/closes the sink. Begin and end bracket each confirmed call.
// The config and its backend must remain valid until end, including errors.
typedef struct {
	const radio2_ysf_config_t *cfg;
	uint32_t due_ms, delivered, erasures, missed, rejected, failures;
	uint8_t frame[5][9];
	uint8_t valid, cursor;
	bool scheduled;
} radio2_ysf_slots_t;

typedef struct {
	bool ready;
	radio2_ysf_config_t cfg;
	mode_storage_t slot;
	mode_loader_t loader;
	uint8_t window[RADIO2_YSF_WINDOW_BYTES] __attribute__((aligned(4)));
	// Bounded persistent parser scratch inside the shared D-STAR/YSF service union;
	// removes DCH/Viterbi/FICH scratch from the radio task stack.
#if defined(YSF_D107_PLAYOUT) && YSF_D107_PLAYOUT
#if !defined(YSF_MODEM_SINK) || !YSF_MODEM_SINK
#error "YSF_D107_PLAYOUT requires YSF_MODEM_SINK"
#endif
	union {
		ysf_scratch_t scratch;
#if defined(YSF_D107_RX) && YSF_D107_RX
		struct {
			radio2_ysf_slots_t slots;
			rt4d_ysf_work_t work;
		};
#else
		radio2_ysf_slots_t slots;
#endif
	};
	bool timed;
#else
	ysf_scratch_t scratch;
#endif
	bool pack_bound;
	bool mem_owned;
	bool rx_active;
	bool audio_started;
	bool speaker_on;
	bool call_active;
	radio2_ysf_mem_t *mem;
	uint32_t records_pushed;
	uint32_t symbols_pushed;
	uint32_t frames_rx;
	uint32_t voice_queued;
	uint32_t voice_dropped;
	uint32_t blocks_decoded;
	uint32_t blocks_underrun;
	uint32_t pcm_nonzero_blocks;
	uint32_t decode_errors;
	int32_t pcm_peak;
	uint32_t opens_ok;
	uint32_t profile_denials;
	uint32_t busy_defers;
	uint32_t activate_failures;
	uint32_t audio_start_failures;
#if defined(YSF_MODEM_SINK) && YSF_MODEM_SINK
	bool sink_open;
	bool sink_call;
	bool call_ended_pending;
	bool sink_failed;
#endif
} radio2_ysf_service_t;

#if defined(YSF_D107_PLAYOUT) && YSF_D107_PLAYOUT
// Radio-task bench ingress. Begin on an accepted DT0 header in an open
// Radio 2 modem session before any native dibits. Submit confirmed groups
// only, then finish with drain=true on TC or false on loss/abort. Poll from
// the same task with a monotonic clock independent of PCM capture timing.
bool radio2_ysf_timed_attach(radio2_ysf_service_t *svc);
bool radio2_ysf_timed_begin(radio2_ysf_service_t *svc);
bool radio2_ysf_timed_push(radio2_ysf_service_t *svc, uint32_t first_ms, unsigned mask,
                          const uint8_t frames[5][9]);
void radio2_ysf_timed_finish(radio2_ysf_service_t *svc, bool drain);
bool radio2_ysf_timed_poll(radio2_ysf_service_t *svc, uint32_t now_ms);
#endif

void radio2_ysf_pack_default(radio2_ysf_pack_t *p);
bool radio2_ysf_init(radio2_ysf_service_t *svc, const radio2_ysf_config_t *cfg);
void radio2_ysf_set_profile(radio2_ysf_service_t *svc, uint8_t profile);
radio2_ysf_result_t radio2_ysf_open(radio2_ysf_service_t *svc);
void radio2_ysf_hard_gap(radio2_ysf_service_t *svc);
size_t radio2_ysf_push_dibits(radio2_ysf_service_t *svc, const uint8_t *packed_dibits,
			      size_t n_symbols);
mode_pack_error_t radio2_ysf_close(radio2_ysf_service_t *svc);

#endif
