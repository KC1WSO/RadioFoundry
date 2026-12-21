// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// RT-4D generic discriminator sample path (HF6853 5F5F D1 07, B5 opt 6 mode 2).
//
// The patched HF6853 can stream 12 kSa/s 4-bit signed nibble-packed discriminator samples (180 bytes per 30 ms,
// baseband_rt4d.h RT4D_D107_*) instead of hard 4800/2400 sym/s dibits (D1 06). This module describes that tap to the
// core soft modem (air_softmodem_rx_fit) so any profile the soft modem fits at 12 kSa/s (P25 Phase 2 H-DQPSK
// 6000 sym/s first; wider-band modes need a faster stream) can be received through the D1 07 path. The board's
// air provider (air_rt4d.c) integrates the soft modem over the baseband sample queue; a board that uses air_tap can
// fill its hal_baseband_t from rt4d_disc_fill_tap().
#ifndef RFOUNDRY_RT4D_DISC_H
#define RFOUNDRY_RT4D_DISC_H

#include <stdbool.h>
#include <stdint.h>

#include "../../hal/hal_air.h"
#include "../../hal/hal_baseband.h"

// The D1 07 stream's nominal tap: 12 kSa/s, 1 channel, 30 ms blocks.
#define RT4D_DISC_RATE_HZ	12000u
// Band assumed/validated for the 24 kSa/s ring -> 12 kSa/s path. 3.8 kHz carries 6000 sym/s H-DQPSK (the soft
// modem's fit needs 31/60 x symbol rate = 3.1 kHz; a modeled 3.4 kHz copy left frames marginal, 3.8 kHz decoded).
// This is a host-model assumption until measured on the HF6853 bench path.
#define RT4D_DISC_BAND_LO_HZ	0u
#define RT4D_DISC_BAND_HI_HZ	3800u
// The cave quantizes each 30 ms block with an adaptive power-of-two scale, so the tap has no fixed counts/kHz:
// the soft modem tracks level and offset (air_softmodem_rx_open(..., rx_counts_per_khz = 0, ...)).
#define RT4D_DISC_COUNTS_PER_KHZ	0u

// Fill bb with the tap's fixed receive description (rx_start/rx_read/rx_stop are left for the caller: the
// integrated air_rt4d path drains rt4d_baseband_sample_pop(), an air_tap board wraps the same queue).
void rt4d_disc_fill_tap(hal_baseband_t *bb);
// Fit flags the D1 07 sample path gives profile p: AIR_FIT_RX | AIR_FIT_SOFT, or 0 when the soft modem's rate or
// band check refuses it. Receive only (no D1 07 transmit path).
uint32_t rt4d_disc_rx_fit(const air_profile_t *p);

#endif
