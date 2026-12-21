/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 The RadioFoundry Authors
 *
 * Continuous receive over a sign-sliced D-STAR hard-dibit stream.
 *
 * D-STAR's GMSK signal is delivered here as packed hard dibits from a
 * four-level slicer (four symbols per octet, first symbol in bits 7-6).
 * The two-level hard decision is the sign bit of each symbol: 00/01 (positive
 * deviation) -> JARL logical 1 and 10/11 (negative deviation) -> logical 0;
 * the magnitude bit is discarded. dstar_rx accepts one normalised bit at a
 * time and stops in DSTAR_RX_DONE at a termination pattern. This wrapper
 * unpacks packed hard dibits, delivers call events to optional callbacks and
 * re-arms the parser after termination so the next transmission can be
 * received without a caller reset. With voice_intact set, an alternating
 * preamble (at least 32 bits) followed by sync inside a damaged word
 * reports truncation and re-arms coded header validation. A one-bit sync
 * miss only abandons the old call. Opaque users keep all payloads.
 *
 * It performs no GMSK filtering, clock recovery, audio output or RF control.
 * Clean-room implementation from the RadioFoundry D-STAR specification.
 */
#ifndef RADIOFOUNDRY_DSTAR_STREAM_H
#define RADIOFOUNDRY_DSTAR_STREAM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "dstar.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*dstar_stream_header_fn)(const dstar_header *header, void *ctx);
typedef void (*dstar_stream_frame_fn)(const dstar_frame *frame, void *ctx);
typedef void (*dstar_stream_end_fn)(uint32_t frames_in_call, void *ctx);
typedef void (*dstar_stream_error_fn)(dstar_status status, void *ctx);

typedef struct {
    dstar_stream_header_fn header; /* valid header decoded */
    dstar_stream_frame_fn frame;   /* DSTAR_EVT_FRAME or DSTAR_EVT_RESYNC */
    dstar_stream_end_fn end;       /* termination pattern; parser then re-arms */
    dstar_stream_error_fn error;   /* truncation, bad sync or rejected header */
    /* Optional during DATA. Return true to preserve an intact in-band
     * voice word. Without this check there is no implicit re-acquisition. */
    bool (*voice_intact)(const uint8_t voice[DSTAR_VOICE_BYTES]);
} dstar_stream_hooks;

typedef struct {
    dstar_rx rx;          /* parser for the call in progress */
    dstar_rx_config cfg;  /* saved configuration for re-arm */
    bool in_call;         /* valid header seen and no termination/error since */
    uint32_t symbols;     /* sign-sliced symbols pushed */
    uint32_t calls;       /* valid headers decoded */
    uint32_t completed;   /* calls ended by a termination pattern */
    uint32_t frames;      /* decoded frames delivered (voice/resync) */
    uint32_t resync_frames;
    uint32_t errors;      /* bad-sync/header error events */
    uint32_t call_frames; /* frames in the current or last call */
} dstar_stream_rx;

/* cfg may be NULL for normal polarity and all resync forms. */
dstar_status dstar_stream_rx_init(dstar_stream_rx *rx,
                                  const dstar_rx_config *cfg);
/* Drop the call in progress and search again; keeps cfg and cumulative stats. */
void dstar_stream_rx_reset_call(dstar_stream_rx *rx);
/* Seed a newly opened receiver before feeding the record containing the
 * lock. history contains the previous record's sign bits, newest in bit 0,
 * before polarity correction. No header or call is admitted here. */
void dstar_stream_rx_handoff(dstar_stream_rx *rx, uint64_t history,
                             bool have_record, bool inverted);
/* Push n_symbols packed hard dibits (4 per octet, first in bits 7-6).
 * Returns the number of symbols consumed, 0 on invalid arguments. Optional
 * hooks run synchronously; frame pointers remain valid during the callback.
 * A termination callback is followed by an automatic parser re-arm. */
size_t dstar_stream_rx_push_dibits(dstar_stream_rx *rx,
                                   const uint8_t *packed_dibits,
                                   size_t n_symbols,
                                   const dstar_stream_hooks *hooks,
                                   void *ctx);

#ifdef __cplusplus
}
#endif

#endif /* RADIOFOUNDRY_DSTAR_STREAM_H */
