// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// RT-4D Radio 1/2 on-demand mode-pack controller: one active extended engine at a time,
// explicit read-only flash slot (fail-closed when unbound) or an explicit RAM/const RFMP
// pack, shared MBE2400 working-set lend, busy deferral and FM fallback on release/errors.
#ifndef RFOUNDRY_RT4D_MODE_CONTROL_H
#define RFOUNDRY_RT4D_MODE_CONTROL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "mode/mode_pack.h"
#include "mode/mode_profile.h"
#include "mode/radio2_dstar.h"
#include "radio/radio.h"
#if YSF_MODEM_SINK
#include "mode/radio2_ysf.h"
#endif

typedef enum {
	MODE_CONTROL_OK = 0,
	MODE_CONTROL_UNAVAILABLE,	// profile/policy/installed/engine refusal, no switch
	MODE_CONTROL_BUSY,		// call/TX busy: deferred, active state kept
	MODE_CONTROL_FAILED,		// pack/validate/ABI/audio failure: baseline restored
} mode_control_result_t;

typedef struct {
	// Explicit read-only external flash slot. Leave flash NULL / slot_length 0 unless a board-owned
	// partition exists: the controller then performs no flash probe or read.
	const hal_flash_t *flash;
	uint32_t slot_address;
	uint32_t slot_length;
	// Complete RFMP image in RAM/read-only memory, used when no flash slot is explicitly bound.
	const uint8_t *ram_pack;
	uint32_t ram_pack_len;
	uint32_t installed;
	uint32_t enabled;
	uint8_t policy;			// mode_pack_policy_t
	uint8_t profile;		// mode_profile_t
	const hal_audio_t *audio;	// hal_audio_t PCM sink (RT-4D: rt4d_audio)
	bool (*busy)(void *ctx);	// true while TX or a call is active
	void *ctx;
	// Shared working-set lend for the 3,440 B MBE2400 state; acquired only while D-STAR runs.
	dstar_rx_voice_mem_t *(*mem_acquire)(void *ctx);
	void (*mem_release)(void *ctx);
	// Restore the available FM audio/route after a D-STAR release or a failed/refused load.
	void (*restore_fm)(void *ctx);
	radio2_dstar_pcm_fn pcm_cb;
	void *pcm_ctx;
#if YSF_MODEM_SINK
	const uint8_t *ysf_pack;
	uint32_t ysf_pack_len;
	radio2_ysf_mem_t *(*ysf_acquire)(void *ctx);
	const radio2_ysf_frame_sink_t *ysf_frame_sink;
	const hal_audio_t *ysf_clock; // optional D108 timing without competing speaker PCM
#endif
} mode_control_config_t;

typedef struct {
	union {
		radio2_dstar_service_t dstar;
#if YSF_MODEM_SINK
		radio2_ysf_service_t ysf;
#endif
	};
	mode_control_config_t cfg;
	bool ready;
	uint8_t profile;
	uint8_t active_mode;		// MODE_PACK_ID_NONE or the loaded service ID
	bool pending_unload;		// profile/menu change arrived while busy; release when idle
	uint32_t enters_ok;
	uint32_t enters_refused;
	uint32_t enters_busy;
	uint32_t releases_ok;
	uint32_t release_busy_defers;
	uint32_t profile_releases;
	uint32_t restores_fm;
	uint32_t feeds;
} mode_control_t;

// Set up the controller without flash I/O. Returns false (fail-closed, ready=false) when no
// explicit slot or RAM pack exists or required callbacks/audio are missing.
bool mode_control_init(mode_control_t *mc, const mode_control_config_t *cfg);
// Apply a stored profile immediately when idle (release the active extended engine and restore FM
// if the new profile forbids it); while busy, defer and keep the old active state until idle.
void mode_control_set_profile(mode_control_t *mc, uint8_t profile);
// Enter a core radio mode on demand. D-STAR loads the validated RFMP pack, binds the descriptor,
// starts the MBE2400 decoder/audio and returns OK only when the engine is active. The optional YSF
// service shares its workspace and uses the modem sink.
mode_control_result_t mode_control_enter(mode_control_t *mc, uint8_t radio_mode);
// Discard an incomplete native hard-symbol frame. The next record is valid.
void mode_control_hard_gap(mode_control_t *mc);
// Feed packed D1 06 hard-dibit records (144 symbols in 36 bytes) to the active decoder.
size_t mode_control_feed(mode_control_t *mc, uint8_t radio_mode, const uint8_t *dibits, size_t n_symbols);
// Idle release of the active extended engine and its audio/callback/memory lend. Busy defers and
// keeps the old state; caller retries via mode_control_tick().
mode_control_result_t mode_control_release(mode_control_t *mc, bool restore_fm);
// Explicit VFO retune/leave abort for a stuck active D-STAR call (for example a truncated or
// missing-EOT stream): bypass the internal call_active deferral, stop decoder/audio, return lent
// memory and restore FM. Normal release/profile-change busy deferral remains unchanged.
mode_control_result_t mode_control_abort(mode_control_t *mc, bool restore_fm);
// Radio-task poll: finish a deferred unload once busy clears, or a profile change that now forbids
// the active pack.
void mode_control_tick(mode_control_t *mc);
bool mode_control_active_call(const mode_control_t *mc);
uint8_t mode_control_active_mode(const mode_control_t *mc);

#endif /* RFOUNDRY_RT4D_MODE_CONTROL_H */
