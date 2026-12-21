// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// YSF clear receive packed-dibit stream integration (ysf_rx_stream.h).
#include "ysf_rx_stream.h"

#include <string.h>

#define YSF_FS_DIBITS	20u
#define YSF_FS_MASK	((1ULL << (2u * YSF_FS_DIBITS)) - 1u)

static void drop_cadence(ysf_rx_stream_t *rx)
{
	rx->aligned = false;
	rx->fs_reg = 0u;
	rx->search_count = 0u;
	rx->fill = 0u;
}

bool ysf_rx_stream_init(ysf_rx_stream_t *rx, ysf_frame_t *frame_scratch,
			ysf_rx_stream_cb_t cb, void *ctx)
{
	if (rx == NULL || frame_scratch == NULL) {
		return false;
	}
	memset(rx, 0, sizeof(*rx));
	rx->frame = frame_scratch;
	rx->cb = cb;
	rx->ctx = ctx;
	ysf_stream_rx_init(&rx->stream);
	return true;
}

void ysf_rx_stream_reset(ysf_rx_stream_t *rx)
{
	if (rx == NULL) {
		return;
	}
	ysf_frame_t *frame = rx->frame;
	ysf_rx_stream_cb_t cb = rx->cb;
	void *ctx = rx->ctx;

	memset(rx, 0, sizeof(*rx));
	rx->frame = frame;
	rx->cb = cb;
	rx->ctx = ctx;
	ysf_stream_rx_init(&rx->stream);
}

static void dispatch_slot(ysf_rx_stream_t *rx, ysf_scratch_t *scratch)
{
	ysf_stream_event_t ev;
	ysf_status_t st = ysf_stream_rx_frame_dibits_ws(&rx->stream, rx->dibits, rx->frame, &ev,
							scratch);

	rx->frames_dispatched++;
	if (rx->cb != NULL) {
		rx->cb(st, &ev, rx->frame, rx->ctx);
	}
	// The engine counts a wrong/missing FS as one missed slot and clears synced
	// on the N2=4 loss. Until then stay on the 480-symbol slot cadence; after
	// sync loss search for FS again (the next call starts at any symbol).
	if (rx->stream.synced == 0u) {
		// fill is already zero. A new FS may straddle this last missed
		// slot between calls, so preserve the running search register.
		rx->aligned = false;
	}
}

size_t ysf_rx_stream_push_dibits_ws(ysf_rx_stream_t *rx, const uint8_t *packed_dibits,
				    size_t n_symbols, ysf_scratch_t *scratch)
{
	size_t i;

	if (rx == NULL || rx->frame == NULL || scratch == NULL ||
	    (packed_dibits == NULL && n_symbols != 0u)) {
		return 0u;
	}
	for (i = 0u; i < n_symbols; i++) {
		uint8_t d = (uint8_t)((packed_dibits[i >> 2] >> (6u - 2u * (i & 3u))) & 3u);

		rx->symbols++;
		// Between calls a different sender may start at any symbol. Keep
		// counting missed slots, but search across the old slot boundary
		// until FS is found. Never search inside a synchronized payload.
		if (!rx->aligned || (!rx->stream.call_active &&
		    (rx->fill < YSF_FS_DIBITS || rx->search_count != 0u))) {
			rx->fs_reg = ((rx->fs_reg << 2) | d) & YSF_FS_MASK;
			if (rx->search_count < YSF_FS_DIBITS) {
				rx->search_count++;
			}
			if (rx->search_count >= YSF_FS_DIBITS &&
			    rx->fs_reg == ((uint64_t)YSF_FS_VALUE & YSF_FS_MASK)) {
				// The 20 FS dibits are the first 20 symbols of the frame.
				for (unsigned k = 0u; k < YSF_FS_DIBITS; k++) {
					rx->dibits[k] = (uint8_t)((rx->fs_reg >>
								   (2u * (YSF_FS_DIBITS - 1u - k))) & 3u);
				}
				if (!rx->aligned || rx->fill != YSF_FS_DIBITS - 1u) {
					rx->fs_matches++;
				}
				rx->fill = YSF_FS_DIBITS;
				rx->aligned = true;
				rx->search_count = 0u;
				continue;
			}
			if (!rx->aligned) {
				continue;
			}
		}
		rx->dibits[rx->fill++] = d;
		if (rx->fill >= YSF_FRAME_SYMBOLS) {
			rx->fill = 0u;
			dispatch_slot(rx, scratch);
		}
	}
	return i;
}

size_t ysf_rx_stream_push_dibits(ysf_rx_stream_t *rx, const uint8_t *packed_dibits,
				 size_t n_symbols)
{
	ysf_scratch_t scratch;
	return ysf_rx_stream_push_dibits_ws(rx, packed_dibits, n_symbols, &scratch);
}

ysf_status_t ysf_rx_stream_miss(ysf_rx_stream_t *rx)
{
	ysf_stream_event_t ev;
	ysf_status_t st;

	if (rx == NULL || rx->frame == NULL) {
		return YSF_ERR_ARG;
	}
	st = ysf_stream_rx_miss(&rx->stream, &ev);
	if (rx->cb != NULL) {
		rx->cb(st, &ev, NULL, rx->ctx);
	}
	if (rx->stream.synced == 0u) {
		drop_cadence(rx);
	}
	return st;
}
