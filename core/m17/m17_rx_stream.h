// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
//
// M17 Stream Mode clear receive integration from a continuous packed hard-dibit
// stream (HF6853 D1 06 records: four symbols per byte, first in bits 7-6) through
// core/m17's m17_stream_rx state machine to LSF callsigns and opaque 128-bit
// Stream payloads.
//
// The module scans the symbol stream for the 8-symbol M17 sync bursts (exact
// match; LSF 0x55F7 and Stream 0xFF5D are decoded, BERT/Packet syncs are counted
// and ignored), collects each 192-symbol frame into 48 bytes and dispatches it:
//   - LSF: m17_lsf_frame_decode_stream() + m17_stream_rx_set_lsf()
//   - Stream: m17_stream_rx_frame(); EoS (FN bit 15), FN gaps/order, FEC/LICH
//     errors, late entry and the encrypted/unsupported policy are the engine's.
// Callers drive the 40 ms timeout with m17_rx_stream_miss(), which calls
// m17_stream_rx_lost() and clears the module on M17_ERR_TIMEOUT.
//
// No Codec 2 or audio path is included; payloads stay opaque 16-byte blocks.
// No heap, global state or RF/TX path. State is about 500 B on a 32-bit target.
#ifndef RFOUNDRY_M17_RX_STREAM_H
#define RFOUNDRY_M17_RX_STREAM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "m17.h"

#define M17_RX_STREAM_STAGE_LSF		0u	// direct LSF frame decoded
#define M17_RX_STREAM_STAGE_FRAME	1u	// Stream frame or a late-entry LSF update
#define M17_RX_STREAM_STAGE_MISS	2u	// explicit 40 ms timeout tick

typedef struct {
	int status;			// M17_OK or a negative m17_status_t/policy error
	uint8_t stage;			// M17_RX_STREAM_STAGE_*
	bool lsf_direct;		// this event is a direct LSF frame (lsf is valid)
	bool lsf_known;			// lsf is a validated direct or late-entry LSF
	bool lsf_supported;		// passed m17_lsf_check_stream (clear unsigned Stream)
	bool lsf_from_late_entry;	// LSF rebuilt from the six LICH chunks
	m17_lsf_t lsf;			// valid when lsf_known || lsf_direct
	char dst[10];			// decoded destination callsign ("@ALL", "#hash", ...)
	char src[10];			// decoded source callsign
	bool payload_valid;		// stream.payload is safe to consume (unencrypted, LSF ok)
	bool end_of_stream;		// FN bit 15 on this Stream frame; session reset
	bool gap_detected;		// FN gap before this frame
	uint16_t fn;			// raw 16-bit FN
	uint16_t seq;			// FN & 0x7FFF
	uint16_t missed_frames;		// FN gap count before this frame
	uint16_t lich_cnt;
	uint8_t lich_errors_total;
	uint8_t payload[M17_STREAM_PAYLOAD_BYTES];	// valid when payload_valid
} m17_rx_stream_event_t;

typedef void (*m17_rx_stream_cb_t)(const m17_rx_stream_event_t *ev, void *ctx);

typedef struct {
	m17_stream_rx_t stream;			// protocol session state (132 B)
	m17_late_entry_t late;			// parallel late-entry LSF for callsign text
	m17_lsf_t lsf_cache;			// last known LSF (survives EoS reset for the event)
	bool lsf_cache_valid;
	bool lsf_cache_supported;
	bool lsf_cache_late;
	m17_rx_stream_cb_t cb;
	void *ctx;
	int8_t frame_syms[M17_FRAME_SYMBOLS];	// symbols of the frame being collected
	uint16_t dibit_reg;			// last 8 packed dibits for sync search
	uint16_t fill;				// symbols collected (8 after sync, up to 192)
	uint8_t sym_count;			// symbols shifted into dibit_reg (saturates at 8)
	bool collecting;			// inside a frame after a decoded sync burst
	uint8_t frame_type;			// m17_frame_type_t of the frame being collected
	uint32_t symbols;			// packed symbols consumed
	uint32_t sync_matches;			// matched LSF/Stream sync bursts
	uint32_t frames_dispatched;		// collected frames handed to the decoder
	uint32_t unsupported_syncs;		// BERT/Packet sync bursts ignored
} m17_rx_stream_t;

bool m17_rx_stream_init(m17_rx_stream_t *rx, m17_rx_stream_cb_t cb, void *ctx);
// Drop session, partial frame, sync search and statistics (retune/reset).
void m17_rx_stream_reset(m17_rx_stream_t *rx);
// Drop partial symbols on loss. An interrupted setup emits one failed
// LSF event so the previous call cannot admit the following payload.
void m17_rx_stream_gap(m17_rx_stream_t *rx);
// Feed n_symbols packed hard dibits (four per byte, first in bits 7-6). D1 06
// records carry 144 symbols per 36-byte payload. Returns symbols consumed (0 on
// invalid arguments).
size_t m17_rx_stream_push_dibits(m17_rx_stream_t *rx, const uint8_t *packed_dibits,
				 size_t n_symbols);
// Tick one 40 ms frame period with no received Stream frame (m17_stream_rx_lost).
// Returns M17_ERR_TIMEOUT on the sixth consecutive missed period (session reset),
// otherwise M17_OK.
int m17_rx_stream_miss(m17_rx_stream_t *rx);

#endif
