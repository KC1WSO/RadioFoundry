// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// The full-rate vocoder's dequantizer tables (imbe_tab.c)
#ifndef IMBE_TAB_H
#define IMBE_TAB_H

#include <stdint.h>

extern const uint8_t imbe_gain_index[48 * 5];
extern const uint8_t imbe_gain_bits[40];
extern const uint16_t imbe_gain_step[40];
static inline uint8_t imbe_ba_bits(unsigned i) { return imbe_gain_bits[imbe_gain_index[i]]; }
static inline uint16_t imbe_ba_step(unsigned i) { return imbe_gain_step[imbe_gain_index[i]]; }
uint8_t imbe_hoba_pair(unsigned index);
extern const uint16_t imbe_b2[64];		// the first gain's codebook: (value + 3) * 4096
extern const uint8_t imbe_qstep[10];		// step size by bits, units of 0.01
extern const uint16_t imbe_sdev[9];		// standard deviation by coefficient, units of 0.001

#endif
