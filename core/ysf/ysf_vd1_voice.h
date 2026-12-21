/* SPDX-License-Identifier: MIT */
#ifndef YSF_VD1_VOICE_H
#define YSF_VD1_VOICE_H

#include "ysf.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Experimental DT0 receive boundary. Caller supplies a CRC-accepted FICH
 * from an active call and its complete 720 unpacked payload bits in air
 * order. Request one 20 ms slot (0..4) at a time to preserve erasures.
 * On success, return the protected-bit correction count (0 or 1) and
 * write a corrected, interleaved 9-byte modem frame. On any negative
 * YSF status leave output untouched. There is no CRC over the voice.
 * 25 unprotected parameter bits cannot be validated by this check. */
int ysf_vd1_voice_frame(const ysf_fich_fields_t *fich, const uint8_t *payload,
                        size_t n_bits, unsigned slot, uint8_t out[9]);

/* Optional erasure recovery for ONE aligned VCH, 36 signed Q8 symbols
 * in air order (00,01,10,11 map to 256,768,-256,-768). The caller selects
 * a single alignment independently of FEC and enforces active call state.
 * Returns 0..3 protected-bit corrections or a negative status. The same
 * 25 unprotected bits and no-write-on-failure rules apply. */
int ysf_vd1_voice_soft(const ysf_fich_fields_t *fich, const int16_t *vch,
                       size_t n_symbols, uint8_t out[9]);

/* Scratch only. May reuse the equalizer loan after fitting. Contents of
 * pending are provisional and must never be sent to the voice sink. */
typedef struct {
    int32_t metric[2][17];
    uint8_t path[36][17];
    int16_t aligned[36];
    uint8_t pending[5][9];
    uint8_t candidates; /* diagnostic mask from the latest successful call */
} ysf_vd1_work_t;

/* Process the five slots of one CRC-accepted, active DT0 frame. Each
 * non-null entry points to 36 aligned Q8 symbols. Null means unavailable.
 * existing is the bit mask of slots already accepted by the primary pass.
 * Only add drift-corrected slots supported by an immediate neighbor
 * within this frame. Return the added mask or a negative YSF status.
 * Write only the added frames and preserve all prior slots and erasures.
 * These are FEC consistency checks, not a CRC over the voice data. */
int ysf_vd1_recover_group(const ysf_fich_fields_t *fich, const int16_t *vch[5],
                          unsigned existing, uint8_t frames[5][9], ysf_vd1_work_t *work);

#ifdef __cplusplus
}
#endif
#endif
