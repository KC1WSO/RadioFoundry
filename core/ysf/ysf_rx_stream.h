// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
//
// YSF clear receive integration from a continuous packed hard-dibit stream
// (HF6853 D1 06 records: four symbols per byte, first in bits 7-6) through
// core/ysf's ysf_stream_rx state machine to frame events, callsigns and opaque
// 49-bit / 88-bit voice payloads.
//
// The module finds the 20-dibit YSF frame sync (FS) in the unaligned symbol
// stream, then consumes fixed 480-dibit (100 ms) frame slots and hands each
// slot to ysf_stream_rx_frame_dibits(), so HC/TC ordering, FICH errors, voice
// block accounting and the N2=4 missed-slot sync loss are the engine's.
// Missing slots can also be reported explicitly with ysf_rx_stream_miss().
// During a call a rejected FS keeps the 480-symbol cadence until sync loss.
// Between calls, search for the next FS even off the preceding cadence.
//
// No AMBE+2 codec or audio path is included: voice stays opaque bit vectors.
// No heap, global state or RF/TX path. The caller owns the 2.7 KB
// ysf_frame_t scratch; the module state is small (about 680 B on a 32-bit
// target, including the 480-byte unpacked frame-symbol buffer).
#ifndef RFOUNDRY_YSF_RX_STREAM_H
#define RFOUNDRY_YSF_RX_STREAM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "ysf.h"

// Called once per dispatched frame slot or explicit miss. frame is NULL for
// an explicit miss (and remains owned by the caller / valid during the call).
typedef void (*ysf_rx_stream_cb_t)(ysf_status_t status, const ysf_stream_event_t *ev,
				   const ysf_frame_t *frame, void *ctx);

typedef struct {
	ysf_stream_rx_t stream;			// protocol stream state (about 156 B)
	ysf_frame_t *frame;			// caller-owned decoded-frame scratch (2.7 KB)
	ysf_rx_stream_cb_t cb;
	void *ctx;
	uint8_t dibits[YSF_FRAME_SYMBOLS];	// unpacked frame symbols (0..3)
	uint64_t fs_reg;			// last 20 packed dibits during FS search
	uint16_t fill;				// symbols collected into dibits[]
	uint8_t search_count;			// symbols shifted into fs_reg (saturates at 20)
	bool aligned;				// 480-symbol slot cadence acquired
	uint32_t symbols;			// packed symbols consumed
	uint32_t frames_dispatched;		// slots handed to ysf_stream_rx_frame_dibits
	uint32_t fs_matches;			// FS matches that acquired the cadence
} ysf_rx_stream_t;

// frame_scratch must persist while the receiver is used. cb may be NULL.
bool ysf_rx_stream_init(ysf_rx_stream_t *rx, ysf_frame_t *frame_scratch,
			ysf_rx_stream_cb_t cb, void *ctx);
// Drop sync, partial slot and protocol statistics (retune/reset).
void ysf_rx_stream_reset(ysf_rx_stream_t *rx);
// Feed n_symbols packed hard dibits (four per byte, first in bits 7-6). Returns
// symbols consumed (0 on invalid arguments).
size_t ysf_rx_stream_push_dibits(ysf_rx_stream_t *rx, const uint8_t *packed_dibits,
				 size_t n_symbols);
/* Workspace form: all frame/DCH/Viterbi scratch comes from scratch (target radio task). */
size_t ysf_rx_stream_push_dibits_ws(ysf_rx_stream_t *rx, const uint8_t *packed_dibits,
				    size_t n_symbols, ysf_scratch_t *scratch);
// Report one 100 ms slot with no received frame sync through ysf_stream_rx_miss.
ysf_status_t ysf_rx_stream_miss(ysf_rx_stream_t *rx);

#endif
