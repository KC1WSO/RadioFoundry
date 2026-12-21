// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
//
// Clean-room MIT backend binding for the RX89 lean M17 Codec 2 3200 decoder.
// The decoder itself is an out-of-tree LGPL-2.1 Codec 2 1.3.0 derivative; this
// header/implementation only name the external decode-only ABI and place the
// decoder in caller-owned arena segments.  No Codec 2 source or header is
// included here.
#ifndef RFOUNDRY_M17_RX_VOICE_LEAN_BACKEND_H
#define RFOUNDRY_M17_RX_VOICE_LEAN_BACKEND_H

#include <stddef.h>
#include <stdint.h>

#include "m17_rx_voice.h"

#ifdef __cplusplus
extern "C" {
#endif

#define M17_RX_VOICE_LEAN_MAX_SEGS	4u

// Caller-owned arena segments (each 8-byte aligned), e.g. shared board pools.
typedef struct {
	void *segs[M17_RX_VOICE_LEAN_MAX_SEGS];
	size_t lens[M17_RX_VOICE_LEAN_MAX_SEGS];
	unsigned nseg;
} m17_rx_voice_lean_mem_t;

// Ops instance bound to one memory descriptor.  Keep both alive while the
// adapter owns a decoder, and pass &backend.ops to m17_rx_voice_init().
typedef struct {
	m17_rx_voice_codec_ops_t ops;
	m17_rx_voice_lean_mem_t *mem;
} m17_rx_voice_lean_backend_t;

// Total bytes the external lean decoder requires across the supplied segments.
size_t m17_rx_voice_lean_arena_bytes(void);

// Fill backend->ops (create/destroy/decode) bound to *mem.  create() returns
// NULL unless the linked decoder reports 64 bits / 160 samples per frame.
void m17_rx_voice_lean_backend_init(m17_rx_voice_lean_backend_t *backend,
				    m17_rx_voice_lean_mem_t *mem);

#ifdef __cplusplus
}
#endif

#endif
