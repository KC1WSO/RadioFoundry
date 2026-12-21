/* SPDX-License-Identifier: MIT */
#ifndef YSF_FICH_SOFT_H
#define YSF_FICH_SOFT_H

#include "ysf.h"

#ifdef __cplusplus
extern "C" {
#endif

/* A caller-owned workspace for the same decoder. The optional training
 * output is the accepted path in nominal air-order levels, written only
 * after CRC verification. No FICH data or CRC alternatives are assumed. */
typedef struct {
    int32_t prev[16], best[16], branch[10][16];
    union { int32_t prefix[16]; uint8_t raw[48]; };
    uint32_t transition[12];
    uint16_t path[4][16];
    uint8_t from[16], dibit[32];
} ysf_fich_soft_work_t;

ysf_status_t ysf_fich_decode_soft_ws(const int16_t symbols[YSF_FICH_DIBITS],
                                     ysf_fich_fields_t *fields,
                                     ysf_fich_soft_work_t *work,
                                     int8_t training[YSF_FICH_DIBITS]);

/* Optional high-cost FICH decoder. Supply all 100 equalized symbols in
 * transmission order, signed Q8: 00,01,10,11 map to 256,768,-256,-768.
 * Use only after sync validation. No phase or polarity search is done.
 * Fields are written only if the single best path passes CRC. */
ysf_status_t ysf_fich_decode_soft(const int16_t symbols[YSF_FICH_DIBITS],
                                  ysf_fich_fields_t *fields);

#ifdef __cplusplus
}
#endif
#endif
