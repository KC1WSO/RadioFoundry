// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
//
// Radio 2 D-STAR working-set pack binding (host-testable prototype).
//
// This is the smallest real loaded/working D-STAR receive path on the existing
// RFMP mode-pack loader/working-set code: a compressed LZ4 RFMP pack for
// MODE_PACK_ID_DSTAR is read from an explicit read-only flash slot through
// mode_storage_t/mode_loader_load_source(), expanded into a bounded caller-
// owned window, validated by activate_window() as the D-STAR voice+audio ABI
// descriptor, and only then started. start_radio() binds the in-tree
// dstar_rx_voice/MBE2400 path to a hal_audio_t (RT-4D: rt4d_audio / BMC B5 opt
// 7) and receives packed D1 06 hard-dibit records.
//
// Profile admission uses the existing mode_profile/mode_pack rules (Radio 1
// never admits the D-STAR pack; Radio 2/legacy Auto do). The service never
// edits the stored profile and never reloads or swaps on its own; a profile
// change only affects the next explicit open. Validation, read, CRC, expand
// or ABI failures fall back to no pack/no audio through the loader.
//
// The descriptor carries the fixed ABI entry ID and the decoder's memory
// sizes; the decoder/audio functions themselves are linked into the host
// proof. Compressed native executable code for a target working-set window is
// not implemented here (see the reported target memory blocker).
#ifndef RFOUNDRY_RADIO2_DSTAR_H
#define RFOUNDRY_RADIO2_DSTAR_H

#include <stdbool.h>
#include "radio2_rx_hint.h"
#include <stddef.h>
#include <stdint.h>

#include "dstar/dstar_rx_voice.h"
#if CONFIG_DSTAR_D107
#include "dstar/dstar_d107.h"
#define RADIO2_DSTAR_SAMPLE_BYTES 180u

// Optional caller-owned diagnostics. Use an independent monotonic 32-bit
// cycle source. Deadlines and deltas must stay within half its range.
typedef struct {
	uint32_t (*cycles)(void *ctx);
	void *ctx;
	uint32_t service_calls, max_service_cycles, max_audio_cycles;
	uint32_t due, produced, late, missed, unscheduled, cancelled;
	uint32_t deadline;
	bool outstanding;
} radio2_dstar_meter_t;
#endif
#include "hal_audio.h"
#include "hal_flash.h"
#include "mode/mode_loader.h"
#include "mode/mode_pack.h"
#include "mode/mode_profile.h"
#include "mode/mode_storage.h"

#define RADIO2_DSTAR_PACK_MAGIC		0x52324450u	// "R2DP"
#define RADIO2_DSTAR_PACK_API		1u
#define RADIO2_DSTAR_WINDOW_BYTES	256u
#define RADIO2_DSTAR_VOICE_STATE_BYTES	1424u	// canonical ABI size; target dstar_rx_voice_t is 1424 B
#define RADIO2_DSTAR_CODEC_MEM_BYTES	3440u	// shared MBE2400 working set
#define RADIO2_DSTAR_ENTRY_VOICE_AUDIO	1u
#define RADIO2_DSTAR_FLAG_VOICE		0x01u

// Expanded working-set window contents (256 B, zero-padded reserved bytes).
// The RFMP payload is this structure, LZ4 compressed in flash.
typedef struct {
	uint32_t magic;
	uint16_t header_size;
	uint16_t api_version;
	uint8_t mode_id;
	uint8_t flags;
	uint8_t polarity;
	uint8_t queue_depth;
	uint16_t entry_id;
	uint16_t audio_block_samples;
	uint32_t voice_state_bytes;
	uint32_t codec_mem_bytes;
	char mode_name[16];
	char codec_name[16];
	uint8_t reserved[200];
} radio2_dstar_pack_t;

_Static_assert(sizeof(radio2_dstar_pack_t) == RADIO2_DSTAR_WINDOW_BYTES,
	       "D-STAR pack window descriptor size");

typedef enum {
	RADIO2_DSTAR_OK = 0,
	RADIO2_DSTAR_UNAVAILABLE,	// profile/policy/installed/slot refusal, no load attempted
	RADIO2_DSTAR_BUSY,		// call/TX busy: deferred, active state untouched
	RADIO2_DSTAR_FAILED,		// read/CRC/expand/ABI failure: loader fell back
} radio2_dstar_result_t;

typedef void (*radio2_dstar_pcm_fn)(const int16_t pcm[MBE_FRAME_LEN], void *ctx);

typedef struct {
	const hal_flash_t *flash;	// read-only slot holding one complete RFMP image (NULL when unbound)
	uint32_t slot_address;
	uint32_t slot_length;		// exact RFMP length; 0 with flash NULL keeps the flash slot fail-closed
	uint32_t installed;		// MODE_PACK_BIT(MODE_PACK_ID_DSTAR) required
	uint32_t enabled;
	uint8_t policy;			// mode_pack_policy_t
	uint8_t profile;		// current mode_profile value (service never writes it)
	bool (*busy)(void *ctx);	// true while a call or TX is active
	void *ctx;
	const hal_audio_t *audio;	// PCM block sink (RT-4D: &rt4d_audio)
	dstar_rx_voice_mem_t *codec_mem;	// caller-owned 3,440 B MBE2400 working set
	radio2_dstar_pcm_fn pcm_cb;	// optional observer of decoded 20 ms PCM
	void *pcm_ctx;
	// Optional RAM/read-only loading source when no external flash slot is bound (the conservative
	// target default: no address guessing or flash writes). It is a complete RFMP image expanded with
	// the same streaming validator/decompressor as a flash slot.
	const uint8_t *ram_pack;
	uint32_t ram_pack_len;
	// Optional shared-memory lend for the 3,440 B MBE2400 working set (RT-4D borrows the storage
	// sector buffer only while D-STAR is active; released on stop/fallback/close).
	dstar_rx_voice_mem_t *(*mem_acquire)(void *ctx);
	void (*mem_release)(void *ctx);
} radio2_dstar_config_t;

typedef struct {
	bool ready;
	radio2_dstar_config_t cfg;	// normalized copy; cfg.profile is read-only state
	mode_storage_t slot;
	mode_loader_t loader;
	uint8_t window[RADIO2_DSTAR_WINDOW_BYTES] __attribute__((aligned(4)));
	bool pack_bound;
	bool mem_owned;		// codec_mem was lent by mem_acquire and must be returned
	uint8_t active_polarity;
	bool audio_started;
	bool speaker_on;
	radio2_rx_hint_t rx_hint;
	bool playing;	// latest audio callback decoded an admitted voice block
	bool rx_active;
	dstar_rx_voice_t rx;
	dstar_rx_voice_mem_t *codec_mem;
	// Session counters (reset on a successful start; open/error counters cumulative).
	uint32_t records_pushed;
	uint32_t symbols_pushed;
	uint32_t blocks_decoded;
	uint32_t pcm_nonzero_blocks;
	uint32_t first_audio_record;	// records_pushed when first non-silent PCM block arrived
	uint32_t first_audio_block;	// blocks_decoded at that first non-silent block
	bool first_audio_seen;
	int32_t pcm_peak;
	uint64_t pcm_energy;
	// Admission/lifecycle counters.
	uint32_t opens_ok;
	uint32_t profile_denials;
	uint32_t busy_defers;
	uint32_t activate_failures;
	uint32_t audio_start_failures;
#if CONFIG_DSTAR_D107
	// One D1 07 source per opened session. The caller owns the record
	// until the entire input and all pending acquisition steps complete.
	dstar_d107 samples;
	radio2_dstar_meter_t *meter;
	uint32_t erased_records;
	uint16_t sample_offset;
	bool sample_input;
#endif
} radio2_dstar_service_t;

#if CONFIG_DSTAR_D107
// Select exclusive D1 07 input before feeding any D1 06 records. The
// receiver and audio callback must be serialized by the caller.
bool radio2_dstar_sample_begin(radio2_dstar_service_t *svc);
// Attach once after begin. Keep storage alive through close. Announce
// every 20 ms slot independently of callback delivery, in schedule order.
bool radio2_dstar_meter_attach(radio2_dstar_service_t *svc, radio2_dstar_meter_t *meter,
				uint32_t (*cycles)(void *), void *ctx);
bool radio2_dstar_audio_due(radio2_dstar_service_t *svc, uint32_t deadline_cycles);
// One bounded unit for the current 180-byte payload. Call again with the
// same unchanged payload until *complete. Never retain a caller pointer.
bool radio2_dstar_sample_step(radio2_dstar_service_t *svc, const uint8_t *payload,
			      size_t length, bool *complete);
// Explicitly discard partial processing on discontinuity. Count only known
// missing records. Use zero for a reset with no known missing length.
bool radio2_dstar_sample_gap(radio2_dstar_service_t *svc, uint32_t missing);
#endif

// Fill the canonical D-STAR ABI descriptor (used by pack builders and tests).
void radio2_dstar_pack_default(radio2_dstar_pack_t *p);

// Validate board/service binding and slot bounds without reading flash. Does
// not start anything or change the stored profile.
bool radio2_dstar_init(radio2_dstar_service_t *svc, const radio2_dstar_config_t *cfg);

// Update the admission profile for the next open; an active working set/audio
// stream is left untouched (no silent reload/swap).
void radio2_dstar_set_profile(radio2_dstar_service_t *svc, uint8_t profile);

// Load/activate/start the compressed D-STAR working set when idle. Requires the
// current profile to admit MODE_PACK_ID_DSTAR (Radio 1 returns UNAVAILABLE
// before any flash read, stop or profile change).
radio2_dstar_result_t radio2_dstar_open(radio2_dstar_service_t *svc);

// Feed packed hard-dibit symbols (D1 06 payload: 144 symbols in 36 bytes).
// Returns symbols consumed; 0 when no D-STAR working set is active.
size_t radio2_dstar_push_dibits(radio2_dstar_service_t *svc, const uint8_t *packed_dibits,
				size_t n_symbols);

// Leave the active D-STAR working set (idle): stop audio and fall back to none.
mode_pack_error_t radio2_dstar_close(radio2_dstar_service_t *svc);

#endif
