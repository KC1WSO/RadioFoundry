/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 The RadioFoundry Authors
 *
 * Continuous receive over a sign-sliced D-STAR hard-dibit stream.
 * Clean-room implementation, no static mutable state and no allocation.
 */
#include "dstar_stream.h"

#include <string.h>

/* Four hard dibits per octet, first symbol in bits 7-6. The dibit's bit 1 is
 * the deviation sign (0 positive, 1 negative); JARL logical 1 is positive. */
static uint8_t sign_bit(const uint8_t *packed, size_t index)
{
    uint8_t dibit = (uint8_t)((packed[index >> 2] >>
                               (6u - 2u * (index & 3u))) & 3u);

    return (uint8_t)(((dibit >> 1) & 1u) ^ 1u);
}

dstar_status dstar_stream_rx_init(dstar_stream_rx *rx,
                                  const dstar_rx_config *cfg)
{
    dstar_status status;

    if (rx == NULL) {
        return DSTAR_ERR_ARGUMENT;
    }
    memset(rx, 0, sizeof(*rx));
    status = dstar_rx_init(&rx->rx, cfg);
    if (status != DSTAR_OK) {
        return status;
    }
    rx->cfg = rx->rx.cfg;
    return DSTAR_OK;
}

void dstar_stream_rx_reset_call(dstar_stream_rx *rx)
{
    if (rx == NULL) {
        return;
    }
    (void)dstar_rx_init(&rx->rx, &rx->cfg);
    rx->in_call = false;
    rx->call_frames = 0u;
}

void dstar_stream_rx_handoff(dstar_stream_rx *rx, uint64_t history,
                             bool have_record, bool inverted)
{
    if (rx == NULL || rx->symbols || rx->rx.state != DSTAR_RX_SEARCH) return;
    rx->rx.cfg.polarity = rx->cfg.polarity =
        inverted ? DSTAR_POLARITY_INVERTED : DSTAR_POLARITY_NORMAL;
    if (have_record) {
        /* Up to 46 bits of the 47-bit signature can precede the lock
         * record. The last bit and all coded header bits still arrive
         * through the normal stream parser. */
        rx->rx.acq_window = (inverted ? ~history : history) & ((1ULL << 46) - 1);
        rx->rx.acq_count = 46;
    }
}

/* Only voice-aware consumers can distinguish an in-band marker from
 * probable interruption. Reuse the idle acquisition and header registers
 * in DATA. Defer the decision until the whole current 72-bit voice word
 * is available, before publishing the frame. */
static dstar_event push_symbol(dstar_stream_rx *stream, uint8_t bit,
                               const dstar_stream_hooks *hooks)
{
    dstar_rx *rx = &stream->rx;

    if (rx->state == DSTAR_RX_DATA && (!hooks || !hooks->voice_intact)) {
        /* A change to opaque delivery cancels any partial candidate. */
        rx->acq_window = rx->acq_count = rx->header_pos = 0u;
    } else if (rx->state == DSTAR_RX_DATA) {
        uint8_t b = bit ^ (rx->cfg.polarity == DSTAR_POLARITY_INVERTED);
        unsigned pos = rx->frame_pos + 1u;

        if (!rx->header_pos) {
            uint32_t window = ((uint32_t)rx->acq_window << 1) | b;
            uint32_t diff = (window & 0x7FFFu) ^ DSTAR_FRAMESYNC_WORD;

            rx->acq_window = window;
            if (rx->frame_index || rx->frame_pos >= DSTAR_FRAMESYNC_BITS) {
                uint8_t pair = (uint8_t)((window >> DSTAR_FRAMESYNC_BITS) & 3u);
                if (pair == 0u || pair == 3u) {
                    rx->acq_count = 1u;
                } else if (rx->acq_count < DSTAR_BITSYNC_BITS) {
                    rx->acq_count++;
                }
            }
            if (rx->acq_count >= DSTAR_TX_MIN_PREAMBLE_BITS && (diff & (diff - 1u)) == 0u) {
                rx->header_pos = pos;
            }
        }
        if (rx->header_pos && pos >= DSTAR_VOICE_BITS) {
            bool exact = (rx->acq_window & 0x7FFFu) == DSTAR_FRAMESYNC_WORD;
            unsigned prefix = pos - rx->header_pos;
            uint8_t voice[DSTAR_VOICE_BYTES];

            rx->acq_window = rx->acq_count = rx->header_pos = 0u;
            rx->frame_bits[pos - 1u] = b;
            dstar_bits_to_bytes_lsb(rx->frame_bits, DSTAR_VOICE_BITS, voice);
            if (!hooks->voice_intact(voice)) {
                rx->header_valid = 0u;
                rx->frame_pos = 0u;
                rx->bits_seen++;
                rx->state = DSTAR_RX_SEARCH;
                if (exact) {
                    /* Restore the post-sync bits collected during the check.
                     * Only the normal coded header and P_FCS can admit a call. */
                    rx->state = DSTAR_RX_HEADER;
                    rx->header_start_bit = rx->bits_seen - prefix;
                    rx->header_pos = prefix;
                    memcpy(rx->header_bits, rx->frame_bits + pos - prefix, prefix);
                }
                rx->status = DSTAR_ERR_TRUNCATED;
                return DSTAR_EVT_ERROR;
            }
        }
    }
    return dstar_rx_push_bit(rx, bit);
}

size_t dstar_stream_rx_push_dibits(dstar_stream_rx *rx,
                                   const uint8_t *packed_dibits,
                                   size_t n_symbols,
                                   const dstar_stream_hooks *hooks,
                                   void *ctx)
{
    size_t i;

    if (rx == NULL || (packed_dibits == NULL && n_symbols != 0u)) {
        return 0u;
    }

    for (i = 0u; i < n_symbols; i++) {
        dstar_event ev = push_symbol(rx, sign_bit(packed_dibits, i), hooks);

        rx->symbols++;
        switch (ev) {
        case DSTAR_EVT_HEADER:
            rx->calls++;
            rx->in_call = true;
            rx->call_frames = 0u;
            if (hooks != NULL && hooks->header != NULL) {
                hooks->header(&rx->rx.header, ctx);
            }
            break;
        case DSTAR_EVT_FRAME:
        case DSTAR_EVT_RESYNC:
            rx->frames++;
            rx->call_frames++;
            if (ev == DSTAR_EVT_RESYNC) {
                rx->resync_frames++;
            }
            if (hooks != NULL && hooks->frame != NULL) {
                hooks->frame(&rx->rx.frame, ctx);
            }
            break;
        case DSTAR_EVT_TERMINATION: {
            uint32_t frames = rx->call_frames;

            rx->completed++;
            rx->in_call = false;
            rx->call_frames = 0u;
            if (hooks != NULL && hooks->end != NULL) {
                hooks->end(frames, ctx);
            }
            /* Re-arm for the next call while preserving the configuration and
             * cumulative counts. The termination event's parser state was
             * DSTAR_RX_DONE; the next symbol is acquisition again. */
            (void)dstar_rx_init(&rx->rx, &rx->cfg);
            break;
        }
        case DSTAR_EVT_ERROR:
            rx->errors++;
            rx->in_call = false;
            rx->call_frames = 0u;
            if (hooks != NULL && hooks->error != NULL) {
                hooks->error(rx->rx.status, ctx);
            }
            break;
        case DSTAR_EVT_NONE:
        default:
            break;
        }
    }
    return i;
}
