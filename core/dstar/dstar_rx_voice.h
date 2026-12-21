// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
//
// D-STAR clear receive voice integration: packed HF6853 hard dibits (D1 06
// records) -> continuous dstar_stream receiver -> queued 72-bit voice frames ->
// in-tree MBE2400 decoder -> 20 ms / 160-sample 8 kHz PCM blocks for the
// board's hal_audio_t block callback (the RT-4D binds rt4d_audio / BMC B5 opt 7).
//
// Frame delivery is split like the P25 voice path: push_dibits runs where the
// symbol records arrive and queues decoded voice frames; audio_block runs in
// the audio stream callback and decodes one queued frame per 20 ms block.
// The first isolated voice word waits at most one block for the next record.
// Empty queues and uncorrectable voice frames yield digital silence.
//
// No GMSK demodulation, symbol clock recovery, transmit path, heap or global
// state. The decoder's 3440 B working set is caller-owned (dstar_rx_voice_mem_t)
// so a target can place it in lent sector RAM; the stream state is about 1.2 KB.
#ifndef RFOUNDRY_DSTAR_RX_VOICE_H
#define RFOUNDRY_DSTAR_RX_VOICE_H

#include <stdbool.h>
#include <stdint.h>

#include "dstar_stream.h"
#include "../mbe/mbe2400.h"

#define DSTAR_RX_VOICE_QUEUE	16u	// 20 ms frames queued (320 ms), power of two

// D1 07 uses the synthesis scratch only under exclusive ownership.
// No active voice frame depends on scratch across audio callbacks.
#define DSTAR_D107_TAPS 25

typedef struct {
	union {
		float gram[DSTAR_D107_TAPS * (DSTAR_D107_TAPS + 1) / 2];
		struct {
			uint8_t bits[DSTAR_HEADER_ENCODER_IN_BITS];
			uint8_t coded[DSTAR_HEADER_CODED_BITS];
		} labels;
	} work;
	union {
		uint8_t dibits[(739 + 3) / 4];
		float rhs[DSTAR_D107_TAPS];
	};
	uint8_t history[560];
} dstar_d107_scratch;

// Everything the MBE2400 decoder needs, placed by the caller (3440 B on a
// 32-bit target). Kept state and synthesis scratch live together here so the
// whole codec can sit in memory lent while D-STAR runs.
typedef struct {
	mbe2400_state_t state;
	mbe_params_t params;
	mbe_state_t synth;
	mbe_frame_t prev, cur;
	union {
		int32_t buf[MBE_BUF_WORDS];
		dstar_d107_scratch acquisition;
	};
} dstar_rx_voice_mem_t;

typedef void (*dstar_rx_voice_header_fn)(const dstar_header *header, void *ctx);
typedef void (*dstar_rx_voice_end_fn)(uint32_t frames_in_call, void *ctx);
typedef void (*dstar_rx_voice_error_fn)(dstar_status status, void *ctx);

typedef struct {
	dstar_rx_voice_header_fn header;	// valid header decoded (P_FCS checked by dstar_stream)
	dstar_rx_voice_end_fn end;		// termination pattern; parser re-arms
	dstar_rx_voice_error_fn error;		// rejected header / framing error
} dstar_rx_voice_hooks_t;

typedef struct {
	uint32_t symbols;		// packed hard-dibit symbols consumed
	uint32_t calls;			// valid headers decoded
	uint32_t completed;		// calls ended by a termination pattern
	uint32_t frames_rx;		// decoded voice/resync frames from the stream
	uint32_t resync_frames;		// frames carrying the resync slow-data word
	uint32_t frames_queued;		// frames accepted into the voice queue
	uint32_t frames_dropped;	// frames dropped because the queue was full
	uint32_t frames_played;		// frames decoded into speaker PCM blocks
	uint32_t frames_bad;		// played frames whose MBE2400 FEC flagged a bad frame
	uint32_t blocks_underrun;	// active-call blocks with no frame queued (silent)
	uint32_t errors;		// stream error events (rejected header/framing)
} dstar_rx_voice_stats_t;

typedef struct {
	dstar_stream_rx stream;		// continuous receiver state (about 1.1 KB)
	dstar_rx_voice_mem_t *mem;	// caller-owned codec working set
	mbe2400_mem_t dec;		// decoder view into mem
	dstar_rx_voice_hooks_t hooks;
	void *ctx;
	dstar_header header;		// last decoded call header
	bool header_valid;
	bool call_active;		// between a valid header and termination/error/reset
	uint8_t queue[DSTAR_RX_VOICE_QUEUE][MBE2400_BYTES];
	uint8_t q_head, q_tail, q_count;
	bool priming;		// one-block lead for 30 ms input, 20 ms callbacks
	dstar_rx_voice_stats_t stats;
} dstar_rx_voice_t;

// Bind the receiver to caller-owned state/memory. cfg may be NULL for normal
// polarity and all resync forms (pass DSTAR_POLARITY_INVERTED from the board's
// detector when it locked on the inverted sync). hooks may be NULL.
bool dstar_rx_voice_init(dstar_rx_voice_t *v, dstar_rx_voice_mem_t *mem,
			 const dstar_rx_config *cfg, const dstar_rx_voice_hooks_t *hooks, void *ctx);
// Retune/squelch drop: clear the call, queue and codec state, keep configuration
// and cumulative statistics (the parser returns to SEARCH).
void dstar_rx_voice_reset(dstar_rx_voice_t *v);
// Feed n_symbols packed hard dibits (four per byte, first in bits 7-6; a D1 06
// record is 144 symbols in 36 payload bytes). Returns symbols consumed (0 on
// invalid arguments). Header/frame/end/error callbacks and queuing run here.
size_t dstar_rx_voice_push_dibits(dstar_rx_voice_t *v, const uint8_t *packed_dibits,
				  size_t n_symbols);
// hal_audio_t block callback shape: mic is ignored (receive-only), spk receives
// 160 PCM samples (20 ms at 8 kHz). Wire as the audio stream block callback.
void dstar_rx_voice_audio_block(const int16_t *mic, int16_t *spk, void *ctx);
void dstar_rx_voice_get_stats(const dstar_rx_voice_t *v, dstar_rx_voice_stats_t *out);

#endif
