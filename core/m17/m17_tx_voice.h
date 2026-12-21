// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
#ifndef RFOUNDRY_M17_TX_VOICE_H
#define RFOUNDRY_M17_TX_VOICE_H

#include <stdbool.h>
#include <stdint.h>

// One zero-initialized context per voice stream. Begin once per call, then
// encode consecutive 20 ms blocks of 8 kHz PCM. End releases the encoder.
typedef struct {
	struct CODEC2 *encoder;
} m17_tx_voice_t;

bool m17_codec2_begin(void *ctx);
bool m17_codec2_encode_3200(void *ctx, const int16_t pcm[160], uint8_t out[8]);
void m17_codec2_end(void *ctx);

#endif
