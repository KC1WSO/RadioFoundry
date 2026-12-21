// SPDX-License-Identifier: MIT
// Experimental 12 kSa/s signed-nibble D-STAR receiver. Single task owner.
#ifndef RADIOFOUNDRY_DSTAR_D107_H
#define RADIOFOUNDRY_DSTAR_D107_H

#include "dstar_rx_voice.h"

#define DSTAR_D107_HISTORY (1847 + 12)

typedef struct {
    dstar_d107_scratch *scratch; // bound by reset until release or retune
    // The rest of the packed acquisition window lives in idle codec
    // scratch. This prefix retains the entire 266-sample voice window.
    float taps[DSTAR_D107_TAPS];
    uint8_t samples[370];
    uint16_t head, available, until_frame, refill;
    uint8_t credits, phase;
    int8_t polarity;
    uint8_t stage, chunk, saved_low;
    uint32_t attempts, throttled, near_sync, loss, interrupted;
} dstar_d107;

// Scan without a codec loan. The packed tail lives here only for the
// idle scanner. Trial and admitted decoders use their own codec scratch.
typedef struct {
    dstar_d107 ring;
    uint8_t tail[sizeof(((dstar_d107_scratch *)0)->history)];
} dstar_d107_probe;

// Reset ring with dstar_d107_reset(&probe.ring, NULL) at every gap.
// Return the nibble offset through a possible opener, or zero if none.
// Continue at the returned offset on rejection. No audio or call decision.
size_t dstar_d107_scan(dstar_d107_probe *probe, const uint8_t *bytes, size_t first, size_t count);
// Resume an opener in a fresh, normal-polarity receiver. Validation
// still requires the complete existing header decoder and voice checks.
void dstar_d107_resume(const dstar_d107_probe *probe, dstar_d107 *r, dstar_rx_voice_t *voice);

// Reset on tune, gap or discontinuity. The caller supplies a voice instance
// initialized with normal polarity. Serialize the push, reset and audio callbacks on one
// task. Never re-enter from hooks or interleave another symbol source.
void dstar_d107_reset(dstar_d107 *r, dstar_rx_voice_t *voice);
// One cooperative work unit. Keep the unconsumed suffix until accepted.
// With pending work, pass NULL and zero to resume without new bytes.
// A successful step may consume zero bytes while advancing acquisition.
// Pass the same initialized voice instance throughout. Reset on any gap.
#define DSTAR_D107_STEP_BYTES 8u
bool dstar_d107_step(dstar_d107 *r, dstar_rx_voice_t *voice,
                     const uint8_t *bytes, size_t count, size_t *consumed);
bool dstar_d107_pending(const dstar_d107 *r);

// Synchronous convenience wrapper. Signed 4-bit samples, high nibble first.
// Drains all pending work before returning. Use step for bounded latency.
size_t dstar_d107_push(dstar_d107 *r, dstar_rx_voice_t *voice,
                       const uint8_t *bytes, size_t count);
#endif
