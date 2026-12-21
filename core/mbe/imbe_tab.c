// SPDX-License-Identifier: ISC
/*
 * Copyright (C) 2010 mbelib Author
 * GPG Key ID: 0xEA5EFE2C (9E7A 5527 9CDC EBF7 BF1B  D772 4F98 E863 EA5E FE2C)
 *
 * Permission to use, copy, modify, and/or distribute this software for any
 * purpose with or without fee is hereby granted, provided that the above
 * copyright notice and this permission notice appear in all copies.
 *
 * THE SOFTWARE IS PROVIDED "AS IS" AND ISC DISCLAIMS ALL WARRANTIES WITH
 * REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF MERCHANTABILITY
 * AND FITNESS.  IN NO EVENT SHALL ISC BE LIABLE FOR ANY SPECIAL, DIRECT,
 * INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES WHATSOEVER RESULTING FROM
 * LOSS OF USE, DATA OR PROFITS, WHETHER IN AN ACTION OF CONTRACT, NEGLIGENCE
 * OR OTHER TORTIOUS ACTION, ARISING OUT OF OR IN CONNECTION WITH THE USE OR
 * PERFORMANCE OF THIS SOFTWARE.
 */
// Copyright (c) 2026 The RadioFoundry Authors

// Tables of the full-rate vocoder's parameter dequantizer (TIA-102.BABA, bit allocation and quantizer annexes), in
// integers: bit counts, step sizes in units of 1e-5, the gain codebook as Q12 plus 3, the higher-order coefficient step
// sizes (units of 0.01) and standard deviations (units of 0.001). The bit order within the frame is not tabulated: it is
// generated in imbe_dec.c.
#include "imbe_tab.h"

// Each L=9..56 has five G2..G6 entries. Only 40 distinct
// (bit count, step in units of 1e-5) pairs occur in the 240 positions.
// Index both columns together. No rounding or per-frame unpack buffer.
const uint8_t imbe_gain_index[240] = {
	39, 37, 36, 35, 34, 38, 37, 31, 30, 29, 33, 32, 31, 25, 24,
	33, 27, 26, 25, 24, 28, 27, 26, 20, 19, 28, 22, 21, 20, 19,
	28, 22, 21, 20, 14, 23, 22, 21, 15, 14, 23, 22, 16, 15, 14,
	23, 17, 16, 15, 14, 23, 17, 16, 9, 8, 23, 17, 16, 9, 8,
	18, 17, 16, 9, 8, 18, 17, 10, 9, 8, 18, 12, 10, 11, 8,
	18, 12, 10, 9, 8, 18, 12, 10, 9, 3, 18, 12, 10, 4, 3,
	18, 12, 10, 4, 3, 13, 12, 10, 4, 3, 13, 12, 10, 4, 3,
	13, 12, 10, 4, 3, 13, 12, 5, 4, 3, 13, 12, 5, 4, 3,
	13, 6, 5, 4, 3, 13, 6, 5, 4, 3, 13, 6, 5, 4, 3,
	13, 6, 5, 4, 3, 13, 6, 5, 4, 0, 13, 6, 5, 4, 0,
	13, 6, 5, 4, 0, 13, 6, 5, 4, 0, 13, 6, 5, 1, 0,
	13, 6, 5, 1, 0, 13, 6, 5, 1, 0, 13, 6, 5, 1, 0,
	13, 6, 5, 1, 0, 7, 6, 5, 1, 0, 7, 6, 5, 1, 0,
	7, 6, 5, 1, 0, 7, 6, 5, 1, 0, 7, 6, 5, 1, 0,
	7, 6, 5, 1, 0, 7, 6, 2, 1, 0, 7, 6, 2, 1, 0,
	7, 6, 2, 1, 0, 7, 6, 2, 1, 0, 7, 6, 2, 1, 0,
};
const uint8_t imbe_gain_bits[40] = {
	2, 2, 2, 3, 3, 3, 3, 3, 4, 4,
	4, 4, 4, 4, 5, 5, 5, 5, 5, 6,
	6, 6, 6, 6, 7, 7, 7, 7, 7, 8,
	8, 8, 8, 8, 9, 9, 9, 9, 9, 10,
};
const uint16_t imbe_gain_step[40] = {
	11220, 12325, 14280, 8580, 9425, 10920, 13065, 20150, 5280, 5800,
	6720, 6800, 8040, 12400, 3696, 4060, 4704, 5628, 8680, 1980,
	2175, 2520, 3015, 4650, 1056, 1160, 1344, 1608, 2480, 528,
	580, 672, 804, 1240, 264, 290, 336, 402, 620, 310,
};

// bits of the higher-order coefficients b8.., L - 6 nibbles for each L from 9 up, the low nibble first
static const uint8_t hoba_values[32] = {
	0, 1, 17, 18, 32, 33, 34, 35, 48, 49, 50, 51, 52, 65, 66, 67,
	68, 69, 82, 84, 85, 86, 87, 99, 102, 103, 115, 119, 120, 137, 149, 151,
};
static const uint8_t hoba_indices[399] = {
	253, 103, 159, 35, 175, 108, 87, 166, 45, 124, 215, 194, 181, 112, 100, 235,
	208, 8, 151, 146, 51, 174, 101, 228, 132, 107, 169, 17, 35, 59, 39, 13,
	24, 217, 81, 227, 52, 8, 207, 81, 195, 180, 199, 152, 50, 166, 12, 246,
	214, 82, 195, 148, 193, 222, 90, 106, 152, 34, 218, 98, 203, 156, 50, 202,
	104, 135, 41, 115, 134, 17, 70, 48, 119, 142, 57, 194, 136, 33, 150, 59,
	202, 168, 81, 68, 17, 233, 168, 163, 76, 26, 69, 20, 145, 142, 58, 202,
	148, 81, 68, 17, 98, 153, 101, 206, 48, 98, 136, 34, 194, 50, 203, 28,
	97, 68, 17, 98, 136, 100, 148, 81, 70, 24, 81, 132, 24, 2, 25, 101,
	204, 17, 101, 136, 33, 136, 8, 199, 36, 51, 142, 40, 67, 12, 65, 68,
	56, 38, 25, 115, 68, 17, 98, 8, 34, 4, 50, 227, 152, 52, 196, 16,
	69, 8, 34, 4, 50, 227, 152, 52, 132, 17, 97, 136, 48, 4, 56, 38,
	25, 113, 132, 48, 34, 12, 17, 134, 0, 103, 36, 51, 210, 16, 101, 8,
	34, 4, 17, 1, 153, 145, 204, 40, 67, 148, 33, 136, 8, 68, 4, 100,
	70, 50, 163, 12, 81, 132, 32, 34, 16, 33, 192, 25, 226, 24, 97, 132,
	24, 34, 12, 17, 136, 16, 224, 12, 113, 134, 48, 66, 24, 17, 136, 16,
	96, 136, 128, 140, 72, 70, 148, 33, 132, 17, 129, 8, 1, 134, 8, 200,
	136, 100, 132, 48, 66, 148, 33, 192, 16, 129, 136, 0, 206, 16, 201, 8,
	97, 132, 40, 67, 128, 33, 0, 17, 1, 156, 33, 146, 17, 194, 8, 65,
	134, 0, 67, 0, 34, 4, 64, 70, 136, 51, 68, 25, 34, 24, 17, 136,
	16, 128, 136, 0, 144, 17, 226, 8, 81, 134, 8, 70, 4, 48, 68, 0,
	67, 4, 112, 132, 72, 70, 8, 35, 68, 48, 34, 128, 33, 2, 24, 34,
	128, 35, 68, 50, 66, 148, 33, 4, 25, 2, 16, 33, 0, 17, 1, 32,
	35, 4, 50, 66, 144, 33, 4, 25, 2, 16, 33, 0, 17, 1, 32, 35,
	4, 50, 66, 144, 33, 4, 25, 2, 16, 17, 0, 17, 2, 128, 51, 68,
	56, 67, 4, 35, 68, 48, 34, 128, 33, 2, 32, 34, 0, 0, 0,
};

uint8_t imbe_hoba_pair(unsigned index)
{
	unsigned bit = index * 5u;
	const uint8_t *p = &hoba_indices[bit >> 3];

	return hoba_values[(((unsigned)p[0] | (unsigned)p[1] << 8) >> (bit & 7u)) & 31u];
}

const uint16_t imbe_b2[64] = {
	646, 1252, 1809, 2528, 3191, 3705, 4174, 4768, 5548, 6481, 7122, 7677,
	8363, 9087, 10011, 10867, 11685, 12402, 13154, 13879, 14553, 15308, 16106, 16953,
	17699, 18364, 19039, 19667, 20245, 20966, 21797, 22546, 23158, 23678, 24270, 24889,
	25480, 26226, 26973, 27790, 28490, 29309, 29958, 30491, 31038, 31685, 32397, 33117,
	33812, 34455, 35095, 35793, 36533, 37223, 38014, 38765, 39517, 40283, 41052, 41827,
	42889, 43987, 45567, 47906,
};

const uint8_t imbe_qstep[10] = {
	120, 85, 65, 40, 28, 15, 8, 4, 2, 1,
};

const uint16_t imbe_sdev[9] = {
	307, 241, 207, 190, 179, 173, 165, 170, 170,
};
