// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
#ifndef RT4D_M17_CLOCK_H
#define RT4D_M17_CLOCK_H

#include <string.h>
#include "baseband_rt4d.h"
#include "audio_bridge.h"
#include "mode/radio2_m17.h"

// Pass the recovered setup through the ordinary CRC, type and voice gates.
// No D106 clock credit or synthetic ticks for acquisition history.
static inline void rt4d_m17_setup(radio2_m17_service_t *svc, const uint8_t *history,
				  unsigned bytes, uint32_t now)
{
	if (bytes == M17_FRAME_BYTES)
		(void)radio2_m17_push_dibits(svc, history, M17_FRAME_SYMBOLS, now);
}

// Only live records grant time. Decoder history and repeated polls do not.
// 144 dibits at 4800/s give three 10 ms ticks. Bound backlog to four records.
static inline void rt4d_m17_record(radio2_m17_service_t *svc, const uint8_t *frame,
				    unsigned symbols, uint32_t now)
{
	if (radio2_m17_push_dibits(svc, frame, symbols, now) == 144u)
		rt4d_d106_grant(&svc->d106_ticks);
}

static inline bool rt4d_m17_clock(radio2_m17_service_t *svc, uint8_t *ulaw)
{
	if (!svc->d106_ticks) return false;
	svc->d106_ticks--;
	// M17 RX ignores the microphone. Prefer real capture when available,
	// but never advance playback twice for the same receive interval.
	if (!rt4d_baseband_audio_pop(ulaw)) memset(ulaw, 0xff, RT4D_AUDIO_SAMPLES);
	return true;
}
#endif
