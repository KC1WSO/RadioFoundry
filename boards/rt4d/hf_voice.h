// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// RT-4D HF6853 built-in vocoder voice tap (V5.2 0x52/0x53/0x54): the module's AMBE+2 codec plays host-supplied
// 72-bit DMR voice frames (0x53 + 0x54) and uploads its encoder's 72-bit frames (0x52 + 0x54). This keeps voice on
// the HF6853 with no software codec state on the AT32. The protocol is the model-derived contract of
// docs/spec/rt4d-hf6853-mock.md and docs/spec/clean-room/ysf.md; hardware validation is still required.
#ifndef RT4D_HF_VOICE_H
#define RT4D_HF_VOICE_H

#include <stdbool.h>
#include <stdint.h>

#include "hal_dmr_modem.h"

#define RT4D_HF_VOICE_FRAME_BYTES	9u
#define RT4D_HF_VOICE_CMD_RECORDING	0x52u	// host->module: enable module->host 0x54 uploads
#define RT4D_HF_VOICE_CMD_PLAYBACK	0x53u	// host->module: enable host->module 0x54 decode/play
#define RT4D_HF_VOICE_CMD_VOICE		0x54u	// 9-byte compressed voice frame, both directions

// Transport seam (host tests plug a fake; the board binds the USART3 runtime helpers below).
typedef struct {
	// Send 0x52 on/off and wait for its ACK.
	bool (*enable_recording)(bool on, void *ctx);
	// Send 0x53 on/off and wait for its ACK.
	bool (*enable_playback)(bool on, void *ctx);
	// Send one 9-byte 0x54 download and wait for its ACK.
	bool (*download)(const uint8_t frame[RT4D_HF_VOICE_FRAME_BYTES], void *ctx);
	// Pop one module->host 0x54 upload; false when none is queued.
	bool (*upload_pop)(uint8_t frame[RT4D_HF_VOICE_FRAME_BYTES], void *ctx);
} rt4d_hf_voice_ops_t;

typedef struct {
	uint32_t play_begins, play_frames, play_fail, play_ends;
	uint32_t rec_begins, rec_frames, rec_empty, rec_discarded, rec_ends;
} rt4d_hf_voice_stats_t;

typedef struct {
	rt4d_hf_voice_ops_t ops;
	void *ctx;
	bool playback_on;
	bool recording_on;
	rt4d_hf_voice_stats_t stats;
} rt4d_hf_voice_t;

// Frame builders (pure; same 0x68 layout as the mock contract builders in boards/rt4d/mock/rt4d_v52.py).
// out needs RT4D_BB_OVERHEAD + 1 bytes.
uint16_t rt4d_hf_voice_build_enable(uint8_t *out, uint16_t cap, uint8_t cmd, bool on);
// out needs RT4D_BB_OVERHEAD + 9 bytes.
uint16_t rt4d_hf_voice_build_download(uint8_t *out, uint16_t cap, const uint8_t frame[RT4D_HF_VOICE_FRAME_BYTES]);

bool rt4d_hf_voice_init(rt4d_hf_voice_t *v, const rt4d_hf_voice_ops_t *ops, void *ctx);
// Decode/play path (hal_voice_modem_t.play_*): 0x53 on, one 0x54 download per 9-byte frame, 0x53 off.
bool rt4d_hf_voice_play_begin(rt4d_hf_voice_t *v);
void rt4d_hf_voice_play_frame(rt4d_hf_voice_t *v, const uint8_t frame[RT4D_HF_VOICE_FRAME_BYTES]);
void rt4d_hf_voice_play_end(rt4d_hf_voice_t *v);
// Encode path (hal_voice_modem_t.rec_*): 0x52 on, pop module->host 0x54 uploads, 0x52 off.
bool rt4d_hf_voice_rec_begin(rt4d_hf_voice_t *v);
bool rt4d_hf_voice_rec_frame(rt4d_hf_voice_t *v, uint8_t frame[RT4D_HF_VOICE_FRAME_BYTES]);
void rt4d_hf_voice_rec_end(rt4d_hf_voice_t *v);
void rt4d_hf_voice_get_stats(const rt4d_hf_voice_t *v, rt4d_hf_voice_stats_t *out);

// The board's hal_voice_modem_t entry (board.voice_modem): routes through USART3 and the baseband 0x54 upload queue.
extern const hal_voice_modem_t rt4d_voice_modem;

// Synchronous board completion for the last playback frame.
bool rt4d_hf_voice_board_last_frame_ok(void);

#endif
