// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// External full Codec 2 ABI. The lean receive-only library lacks codec2_encode.
#include "m17_tx_voice.h"

#include <string.h>

extern struct CODEC2 *codec2_create(int mode);
extern void codec2_destroy(struct CODEC2 *codec);
extern int codec2_bits_per_frame(struct CODEC2 *codec);
extern int codec2_samples_per_frame(struct CODEC2 *codec);
extern void codec2_encode(struct CODEC2 *codec, unsigned char bits[], short speech[]);

enum { CODEC2_3200 = 0 };
_Static_assert(sizeof(short) == sizeof(int16_t), "Codec 2 requires 16-bit PCM");

bool m17_codec2_begin(void *ctx)
{
	m17_tx_voice_t *s = ctx;
	if (!s || s->encoder) return false;
	struct CODEC2 *codec = codec2_create(CODEC2_3200);
	if (!codec) return false;
	if (codec2_bits_per_frame(codec) != 64 || codec2_samples_per_frame(codec) != 160) {
		codec2_destroy(codec);
		return false;
	}
	s->encoder = codec;
	return true;
}

bool m17_codec2_encode_3200(void *ctx, const int16_t pcm[160], uint8_t out[8])
{
	m17_tx_voice_t *s = ctx;
	if (!s || !s->encoder || !pcm || !out) return false;
	// Codec 2 takes mutable input. Keep the caller's captured block intact.
	short speech[160];
	memcpy(speech, pcm, sizeof speech);
	codec2_encode(s->encoder, out, speech);
	return true;
}

void m17_codec2_end(void *ctx)
{
	m17_tx_voice_t *s = ctx;
	if (s && s->encoder) {
		codec2_destroy(s->encoder);
		s->encoder = NULL;
	}
}
