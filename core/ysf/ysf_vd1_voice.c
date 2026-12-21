/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 The RadioFoundry Authors */
#include "ysf_vd1_voice.h"
#include "../dmr/ambe/ambeFec.h"

int ysf_vd1_voice_frame(const ysf_fich_fields_t *fich, const uint8_t *payload,
                        size_t n_bits, unsigned slot, uint8_t out[9])
{
    if (!fich || !payload || !out || slot >= YSF_MAX_VOICE_BLOCKS ||
        n_bits != YSF_PAYLOAD_BITS) return YSF_ERR_ARG;
    if (fich->fi != YSF_FI_COMM || fich->dt != YSF_DT_VD_TYPE1)
        return YSF_ERR_UNSUPPORTED;
    if (fich->ft > 7 || fich->fn > fich->ft) return YSF_ERR_STATE;

    /* Each of the five pairs carries DCH(72) then VCH(72). */
    const uint8_t *vch = payload + (2 * slot + 1) * YSF_VCH_HALFRATE_BITS;
    uint8_t air[AMBE_FRAME_BYTES] = {0}, params[AMBE_PARAM_BITS];
    for (unsigned i = 0; i < AMBE_FRAME_BITS; i++) {
        if (vch[i] > 1) return YSF_ERR_ARG;
        air[i / 8] |= vch[i] << (7 - i % 8);
    }
    /* A perfect C1 code always offers a solution. Require a tight joint
     * distance before forwarding anything, even if both words decode. */
    int errors = ambeFecDecode(air, params, NULL);
    if (errors < 0 || errors > 1) return YSF_ERR_UNCORRECTABLE;
    ambeFecEncode(params, out);
    return errors;
}

int ysf_vd1_voice_soft(const ysf_fich_fields_t *fich, const int16_t *vch,
                       size_t n_symbols, uint8_t out[9])
{
    if (!fich || !vch || !out || n_symbols != YSF_VCH_HALFRATE_BITS / 2)
        return YSF_ERR_ARG;
    if (fich->fi != YSF_FI_COMM || fich->dt != YSF_DT_VD_TYPE1)
        return YSF_ERR_UNSUPPORTED;
    if (fich->ft > 7 || fich->fn > fich->ft) return YSF_ERR_STATE;

    uint8_t air[AMBE_FRAME_BYTES] = {0}, params[AMBE_PARAM_BITS];
    for (unsigned j = 0; j < n_symbols; j++) {
        int y = vch[j];
        unsigned d = 2u * (y < 0) + (y < -512 || y > 512);
        air[j / 4] |= d << (6 - 2 * (j % 4));
    }
    int errors = ambeFecDecode(air, params, NULL);
    if (errors < 0 || errors > 3) return YSF_ERR_UNCORRECTABLE;

    uint8_t repaired[AMBE_FRAME_BYTES];
    ambeFecEncode(params, repaired);
    static const int8_t level[] = {1, 3, -1, -3};
    int32_t total = 0, residual = 0;
    for (unsigned j = 0; j < n_symbols; j++) {
        unsigned shift = 6 - 2 * (j % 4);
        int a = level[(repaired[j / 4] >> shift) & 3];
        int b = level[(air[j / 4] >> shift) & 3];
        int y = vch[j];
        /* Additional squared distance in Q8 divided by the squared
         * symbol spacing (4). Never override a full spacing of evidence.
         * Three changes can average at most half that distance each. */
        int32_t cost = (a-b) * (128*(a+b) - y) / 2;
        if (cost >= 256) return YSF_ERR_UNCORRECTABLE;
        total += cost;
        /* Stop on gross outliers or a block of ambiguous symbols.
         * Early exit bounds the running sum even for full-scale input. */
        int32_t delta = y - 256*b;
        residual += delta*delta;
        if (total > 384 || residual > 18 * 256 * 256) return YSF_ERR_UNCORRECTABLE;
    }
    for (unsigned i = 0; i < AMBE_FRAME_BYTES; i++) out[i] = repaired[i];
    return errors;
}

/* Estimate slow additive drift independently of the voice code. For
 * quarter-level steps, minimize squared distance to the nearest of four
 * levels, plus twice the squared change and a 1/32 zero-offset prior.
 * All costs use units of (1/32 level)^2. Bound the input before squaring. */
static int remove_drift(const int16_t *x, ysf_vd1_work_t *w)
{
    int32_t *prev = w->metric[0], *next = w->metric[1];
    for (int s = 0; s < 17; s++) prev[s] = 0;
    for (unsigned j = 0; j < 36; j++) {
        if (x[j] < -6*256 || x[j] > 6*256) return 0;
        for (int s = 0; s < 17; s++) {
            int best = INT32_MAX;
            for (int p = 0; p < 17; p++) {
                int cost = prev[p] + 128*(s-p)*(s-p);
                if (cost < best) {
                    best = cost;
                    w->path[j][s] = (uint8_t)p;
                }
            }
            int y = x[j] + 64*(s-8);
            int d = (y < 0 ? -y : y) - 512;
            int err = ((d < 0 ? -d : d) - 256)/8;
            next[s] = best + err*err + 2*(s-8)*(s-8);
        }
        int32_t *tmp = prev;
        prev = next;
        next = tmp;
    }
    int s = 0;
    for (int i = 1; i < 17; i++) if (prev[i] < prev[s]) s = i;
    for (int j = 35; j >= 0; j--) {
        w->aligned[j] = (int16_t)(x[j] + 64*(s-8));
        s = w->path[j][s];
    }
    return 1;
}

int ysf_vd1_recover_group(const ysf_fich_fields_t *fich, const int16_t *vch[5],
                          unsigned existing, uint8_t frames[5][9], ysf_vd1_work_t *w)
{
    if (!fich || !vch || !frames || !w || existing > 31) return YSF_ERR_ARG;
    if (fich->fi != YSF_FI_COMM || fich->dt != YSF_DT_VD_TYPE1)
        return YSF_ERR_UNSUPPORTED;
    if (fich->ft > 7 || fich->fn > fich->ft) return YSF_ERR_STATE;
    unsigned candidates = 0;
    for (unsigned b = 0; b < 5; b++) {
        if ((existing & (1u << b)) || !vch[b]) continue;
        if (remove_drift(vch[b], w) &&
            ysf_vd1_voice_soft(fich, w->aligned, 36, w->pending[b]) >= 0)
            candidates |= 1u << b;
    }
    unsigned hits = existing | candidates;
    unsigned added = candidates & ((hits << 1) | (hits >> 1));
    for (unsigned b = 0; b < 5; b++)
        if (added & (1u << b))
            for (unsigned j = 0; j < 9; j++) frames[b][j] = w->pending[b][j];
    w->candidates = (uint8_t)candidates;
    return (int)added;
}
