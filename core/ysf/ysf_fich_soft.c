/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 The RadioFoundry Authors
 *
 * Joint maximum-likelihood decoding of the four extended Golay words
 * and the terminated 16-state convolutional code in a YSF FICH.
 * CRC is a final validation only. It is never used to rank alternatives.
 */
#include "ysf_fich_soft.h"

static unsigned parity(unsigned v)
{
    v ^= v >> 4;
    v ^= v >> 2;
    return (v ^ (v >> 1)) & 1u;
}

/* Squared distance, dropping the identical observation-squared term
 * and dividing by 256. Even full int16 input costs <200000 per step. */
static int32_t cost(const int16_t *rx, unsigned t, int32_t level)
{
    int32_t sample = rx[(t % 5u) * 20u + t / 5u];
    return level * (256 * level - 2 * sample);
}

ysf_status_t ysf_fich_decode_soft_ws(const int16_t rx[YSF_FICH_DIBITS],
                                     ysf_fich_fields_t *fields,
                                     ysf_fich_soft_work_t *ws,
                                     int8_t training[YSF_FICH_DIBITS])
{
    if (!rx || !fields || !ws) return YSF_ERR_ARG;
    static const int8_t levels[4] = {1,3,-1,-3};
    for (unsigned s = 0; s < 32; s++)
        ws->dibit[s] = (uint8_t)(2*parity(s & YSF_CONV_POLY_G1) + parity(s & YSF_CONV_POLY_G2));

    /* Binary increment changes a trailing run of bits. By linearity,
     * pre-encode the twelve possible XOR masks once, in data order. */
    uint16_t high[12];
    uint8_t src[12] = {0}, bits[24];
    for (unsigned k = 0; k < 12; k++) {
        src[11-k] = 1;
        ysf_golay24_encode(src, bits);
        uint32_t cw = 0;
        for (unsigned j = 0; j < 24; j++) cw = (cw << 1) | bits[j];
        /* The convolutional code is linear too. Store its last 20
         * output pairs directly to avoid a state lookup for every branch.
         * The low four bits of the high half retain the ending state. */
        uint32_t lo = 0, hi = cw & 15u;
        for (unsigned j = 0; j < 20; j++) {
            uint32_t d = ws->dibit[(cw >> (19-j)) & 31u];
            if (j < 16) lo |= d << (2*j);
            else hi |= d << (4 + 2*(j-16));
        }
        ws->transition[k] = lo;
        high[k] = (uint16_t)hi;
    }
    int32_t *prev = ws->prev, *best = ws->best, *prefix = ws->prefix;
    uint8_t *from = ws->from;
    const int32_t inf = INT32_MAX / 2;
    prev[0] = 0;
    for (unsigned s = 1; s < 16; s++) prev[s] = inf;
    for (unsigned word = 0; word < 4; word++) {
        unsigned base = 24 * word;
        /* Two consecutive dibits index a single exact branch metric. */
        for (unsigned j = 0; j < 10; j++)
            for (unsigned d = 0; d < 16; d++)
                ws->branch[j][d] = cost(rx, base + 4 + 2*j, levels[d & 3u]) +
                                   cost(rx, base + 5 + 2*j, levels[d >> 2]);
        /* Four new bits flush all previous encoder history. The prefix
         * is known from the systematic data, independent of parity. */
        for (unsigned p = 0; p < 16; p++) {
            prefix[p] = best[p] = inf;
            for (unsigned s = 0; s < 16; s++) {
                if (prev[s] == inf) continue;
                unsigned reg = (s << 4) | p;
                int32_t value = prev[s];
                for (unsigned j = 0; j < 4; j++)
                    value += cost(rx, base + j, levels[ws->dibit[(reg >> (3-j)) & 31u]]);
                if (value < prefix[p]) {
                    prefix[p] = value;
                    from[p] = (uint8_t)s;
                }
            }
        }
        uint32_t cw = 0, tail = 0;
        for (unsigned data = 0; data < 4096; data++) {
            if (data) {
                unsigned k = (unsigned)__builtin_ctz(data);
                tail ^= high[k];
                cw ^= ws->transition[k];
            }
            unsigned p = data >> 8;
            int32_t value = prefix[p];
#define PAIR(i, v, b) ws->branch[i][((v)>>(b)) & 15u]
            value += PAIR(0,cw,0) + PAIR(1,cw,4) + PAIR(2,cw,8) + PAIR(3,cw,12) +
                     PAIR(4,cw,16) + PAIR(5,cw,20) + PAIR(6,cw,24) + PAIR(7,cw,28) +
                     PAIR(8,tail,4) + PAIR(9,tail,8);
#undef PAIR
            unsigned state = tail & 15u;
            if (value < best[state]) {
                best[state] = value;
                ws->path[word][state] = (uint16_t)(((unsigned)from[p] << 12) | data);
            }
        }
        for (unsigned s = 0; s < 16; s++) prev[s] = best[s];
    }

    unsigned state = 0;
    int32_t min_cost = inf;
    for (unsigned s = 0; s < 16; s++) {
        int32_t value = prev[s];
        for (unsigned j = 0; j < 4; j++)
            value += cost(rx, 96 + j, levels[ws->dibit[(s << (j+1)) & 31u]]);
        if (value < min_cost) {
            state = s;
            min_cost = value;
        }
    }
    uint8_t *raw = ws->raw;
    for (unsigned w = 4; w > 0; w--) {
        uint16_t item = ws->path[w-1][state];
        state = item >> 12;
        for (unsigned j = 0; j < 12; j++)
            raw[(w-1)*12+j] = (item >> (11-j)) & 1u;
    }
    uint16_t sent = 0;
    for (unsigned j = 32; j < 48; j++) sent = (uint16_t)((sent << 1) | raw[j]);
    if (ysf_crc16_bits(raw, 32) != sent) return YSF_ERR_FICH_CRC;
    if (training) {
        unsigned reg = 0;
        for (unsigned t = 0; t < 100; t++) {
            if (t < 96 && !(t % 24)) ysf_golay24_encode(raw + t/2, bits);
            reg = ((reg << 1) | (t < 96 ? bits[t%24] : 0u)) & 31u;
            training[(t%5)*20 + t/5] = levels[ws->dibit[reg]];
        }
    }
    ysf_fich_fields_unpack(raw, fields);
    return YSF_OK;
}


ysf_status_t ysf_fich_decode_soft(const int16_t rx[YSF_FICH_DIBITS],
                                  ysf_fich_fields_t *fields)
{
    ysf_fich_soft_work_t work;
    return ysf_fich_decode_soft_ws(rx, fields, &work, NULL);
}
