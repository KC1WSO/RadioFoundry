// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// Clean-room MIT backend binding for the RX89 lean decode-only Codec 2 3200
// prototype (m17_rx_voice_lean_backend.h).  The LGPL decoder is linked from an
// isolated build; this file has no Codec 2 source or headers.
#include "m17_rx_voice_lean_backend.h"

#include <stddef.h>

// External decode-only LGPL prototype ABI (see out-of-tree rx89_lean.h).
struct CODEC2;
extern size_t codec2_lean_arena_bytes(void);
extern struct CODEC2 *codec2_lean_create(void *const seg_ptrs[],
					 const size_t seg_lens[], unsigned nseg);
extern void codec2_lean_destroy(struct CODEC2 *c2);
extern int codec2_bits_per_frame(struct CODEC2 *c2);
extern int codec2_samples_per_frame(struct CODEC2 *c2);
extern void codec2_decode(struct CODEC2 *c2, short speech[],
			  const unsigned char bits[]);

_Static_assert(sizeof(short) == 2u, "M17 PCM requires 16-bit short");

size_t m17_rx_voice_lean_arena_bytes(void)
{
	return codec2_lean_arena_bytes();
}

static void *lean_create(void *ctx)
{
	m17_rx_voice_lean_backend_t *b = (m17_rx_voice_lean_backend_t *)ctx;
	struct CODEC2 *c2;

	if (b == NULL || b->mem == NULL || b->mem->nseg == 0u) {
		return NULL;
	}
	c2 = codec2_lean_create(b->mem->segs, b->mem->lens, b->mem->nseg);
	if (c2 == NULL) {
		return NULL;
	}
	if (codec2_bits_per_frame(c2) != (int)(M17_RX_VOICE_CODEC_BYTES * 8u) ||
	    codec2_samples_per_frame(c2) != (int)M17_RX_VOICE_CODEC_SAMPLES) {
		codec2_lean_destroy(c2);
		return NULL;
	}
	return c2;
}

static void lean_destroy(void *ctx, void *codec)
{
	(void)ctx;
	if (codec != NULL) {
		codec2_lean_destroy((struct CODEC2 *)codec);
	}
}

static int lean_decode(void *ctx, void *codec,
		       int16_t pcm[M17_RX_VOICE_CODEC_SAMPLES],
		       const uint8_t bits[M17_RX_VOICE_CODEC_BYTES])
{
	struct CODEC2 *c2 = (struct CODEC2 *)codec;
	short out[M17_RX_VOICE_CODEC_SAMPLES];

	(void)ctx;
	if (c2 == NULL || pcm == NULL || bits == NULL) {
		return -1;
	}
	codec2_decode(c2, out, bits);
	for (unsigned i = 0u; i < M17_RX_VOICE_CODEC_SAMPLES; i++) {
		pcm[i] = (int16_t)out[i];
	}
	return 0;
}

void m17_rx_voice_lean_backend_init(m17_rx_voice_lean_backend_t *backend,
				    m17_rx_voice_lean_mem_t *mem)
{
	if (backend == NULL) {
		return;
	}
	backend->mem = mem;
	backend->ops.ctx = backend;
	backend->ops.create = lean_create;
	backend->ops.destroy = lean_destroy;
	backend->ops.decode = lean_decode;
}
