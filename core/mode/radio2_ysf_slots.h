// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
#pragma once
#include "radio2_ysf.h"

// Zero-initialize once. Begin resets counters only on the next call.
bool radio2_ysf_slots_begin(radio2_ysf_slots_t *q, const radio2_ysf_config_t *cfg);
void radio2_ysf_slots_end(radio2_ysf_slots_t *q);

// One five-slot group at a time. Bit b indicates a corrected frame for
// slot b. A zero mask is a full group of erasures. Use monotonic playout
// start times less than 2^31 ms apart. Never replace a pending group.
bool radio2_ysf_slots_push(radio2_ysf_slots_t *q, uint32_t first_ms, unsigned mask,
                            const uint8_t frames[5][9]);

// Consume at most one current slot. Skip expired good frames and count
// them separately from input erasures. PCM is required for a codec and
// cleared for silence. Backend failure aborts this call. True means one
// frame was accepted by the sink or successfully decoded.
bool radio2_ysf_slots_service(radio2_ysf_slots_t *q, uint32_t now_ms,
                               int16_t pcm[RADIO2_YSF_PCM_SAMPLES]);
