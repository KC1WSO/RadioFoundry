// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// M17 Stream clear receive packed-dibit integration (m17_rx_stream.h).
#include "m17_rx_stream.h"

#include <string.h>

static void clear_lsf_state(m17_rx_stream_t *rx)
{
	memset(&rx->lsf_cache, 0, sizeof(rx->lsf_cache));
	rx->lsf_cache_valid = false;
	rx->lsf_cache_supported = false;
	rx->lsf_cache_late = false;
	m17_late_entry_init(&rx->late);
}

static void decode_callsigns(const m17_lsf_t *lsf, char dst[10], char src[10])
{
	if (lsf == NULL) {
		dst[0] = '\0';
		src[0] = '\0';
		return;
	}
	if (m17_address_decode(lsf->dst, dst) != M17_OK) {
		dst[0] = '\0';
	}
	if (m17_address_decode(lsf->src, src) != M17_OK) {
		src[0] = '\0';
	}
}

static void event_init(m17_rx_stream_event_t *ev, uint8_t stage)
{
	memset(ev, 0, sizeof(*ev));
	ev->stage = stage;
	ev->dst[0] = '\0';
	ev->src[0] = '\0';
}

static void fill_lsf_fields(m17_rx_stream_event_t *ev, const m17_lsf_t *lsf, bool supported,
			    bool from_late)
{
	ev->lsf = *lsf;
	ev->lsf_known = true;
	ev->lsf_supported = supported;
	ev->lsf_from_late_entry = from_late;
	decode_callsigns(lsf, ev->dst, ev->src);
}

static void dispatch_lsf(m17_rx_stream_t *rx, const uint8_t frame[M17_FRAME_BYTES])
{
	m17_lsf_t lsf;
	m17_rx_stream_event_t ev;
	// Decode the LSF itself first, then apply the Stream policy in set_lsf:
	// an encrypted/unsupported LSF is still shown (lsf_known, lsf_supported false)
	// while m17_stream_rx_set_lsf returns its specific policy error.
	int st = frame ? m17_lsf_frame_decode(frame, &lsf) : M17_ERR_SYNC;

	event_init(&ev, M17_RX_STREAM_STAGE_LSF);
	if (st == M17_OK) {
		int pst = m17_stream_rx_set_lsf(&rx->stream, &lsf);

		clear_lsf_state(rx);
		rx->lsf_cache = lsf;
		rx->lsf_cache_valid = true;
		rx->lsf_cache_supported = (pst == M17_OK);
		rx->lsf_cache_late = false;
		fill_lsf_fields(&ev, &lsf, pst == M17_OK, false);
		ev.lsf_direct = true;
		st = pst;
	} else {
		// A new transmission's LSF could not be decoded: fail closed and drop
		// any session/cache from before instead of reusing a stale LSF.
		m17_stream_rx_reset(&rx->stream);
		clear_lsf_state(rx);
	}
	ev.status = st;
	if (rx->cb != NULL) {
		rx->cb(&ev, rx->ctx);
	}
}

static __attribute__((noinline)) void dispatch_stream(m17_rx_stream_t *rx, const uint8_t frame[M17_FRAME_BYTES])
{
	m17_stream_event_t sev;
	m17_rx_stream_event_t ev;
	int st = m17_stream_rx_frame(&rx->stream, frame, &sev);
	if (st == M17_ERR_SEQUENCE) return;

	// Parallel late-entry collector gives callsigns on the EoS frame itself,
	// where the engine has already reset its own session state.
	if (sev.frame_decoded && sev.lich_cnt <= 5u && !rx->lsf_cache_valid) {
		int lst = m17_late_entry_push(&rx->late, sev.lich);

		if (lst == M17_OK && rx->late.ready) {
			rx->lsf_cache = rx->late.lsf;
			rx->lsf_cache_valid = true;
			rx->lsf_cache_supported = (m17_lsf_check_stream(&rx->lsf_cache, NULL) == M17_OK);
			rx->lsf_cache_late = true;
		}
	}

	event_init(&ev, M17_RX_STREAM_STAGE_FRAME);
	ev.status = st;
	ev.payload_valid = sev.payload_valid;
	ev.end_of_stream = sev.end_of_stream;
	ev.gap_detected = sev.gap_detected;
	ev.fn = sev.fn;
	ev.seq = sev.seq;
	ev.missed_frames = sev.missed_frames;
	ev.lich_cnt = sev.lich_cnt;
	ev.lich_errors_total = sev.lich_errors_total;
	if (sev.payload_valid) {
		memcpy(ev.payload, sev.payload, sizeof(ev.payload));
	}
	if (rx->stream.have_lsf) {
		fill_lsf_fields(&ev, &rx->stream.lsf, rx->stream.lsf_supported,
				rx->stream.lsf_from_late_entry);
	} else if (sev.lsf_known && rx->lsf_cache_valid) {
		fill_lsf_fields(&ev, &rx->lsf_cache, rx->lsf_cache_supported, rx->lsf_cache_late);
	}
	if (rx->cb != NULL) {
		rx->cb(&ev, rx->ctx);
	}
	if (sev.end_of_stream) {
		// The engine reset its session on FN bit 15; drop the rest with it.
		m17_stream_rx_reset(&rx->stream);
		clear_lsf_state(rx);
	}
}

static void dispatch_frame(m17_rx_stream_t *rx)
{
	uint8_t frame[M17_FRAME_BYTES];

	rx->frames_dispatched++;
	if (m17_frame_from_symbols(rx->frame_syms, frame) != M17_OK) {
		return;
	}
	if (rx->frame_type == M17_FRAME_LSF) {
		dispatch_lsf(rx, frame);
	} else {
		dispatch_stream(rx, frame);
	}
}

bool m17_rx_stream_init(m17_rx_stream_t *rx, m17_rx_stream_cb_t cb, void *ctx)
{
	if (rx == NULL) {
		return false;
	}
	memset(rx, 0, sizeof(*rx));
	rx->cb = cb;
	rx->ctx = ctx;
	m17_stream_rx_init(&rx->stream);
	m17_late_entry_init(&rx->late);
	return true;
}

void m17_rx_stream_reset(m17_rx_stream_t *rx)
{
	if (rx == NULL) {
		return;
	}
	m17_rx_stream_cb_t cb = rx->cb;
	void *ctx = rx->ctx;

	memset(rx, 0, sizeof(*rx));
	rx->cb = cb;
	rx->ctx = ctx;
	m17_stream_rx_init(&rx->stream);
	m17_late_entry_init(&rx->late);
}

static void drop_partial(m17_rx_stream_t *rx)
{
	rx->collecting = false;
	rx->sym_count = rx->fill = rx->dibit_reg = 0;
	m17_late_entry_init(&rx->late);
	m17_late_entry_init(&rx->stream.late);
}

void m17_rx_stream_gap(m17_rx_stream_t *rx)
{
	// A new setup sync supersedes the old admission even if transport
	// loss prevents validating the rest of the setup. Ordinary payload
	// loss keeps the existing LSF and frame-number checks.
	bool setup = rx->collecting && rx->frame_type == M17_FRAME_LSF;
	drop_partial(rx);
	if (setup) dispatch_lsf(rx, NULL);
}

size_t m17_rx_stream_push_dibits(m17_rx_stream_t *rx, const uint8_t *packed_dibits,
				 size_t n_symbols)
{
	size_t i;

	if (rx == NULL || (packed_dibits == NULL && n_symbols != 0u)) {
		return 0u;
	}
	for (i = 0u; i < n_symbols; i++) {
		uint8_t d = (uint8_t)((packed_dibits[i >> 2] >> (6u - 2u * (i & 3u))) & 3u);

		rx->symbols++;
		rx->dibit_reg = (uint16_t)(((rx->dibit_reg << 2) | d) & 0xFFFFu);
		if (!rx->collecting) {
			if (rx->sym_count < 8u) {
				rx->sym_count++;
			}
			if (rx->sym_count >= 8u) {
				int8_t syms[8];
				m17_frame_type_t type = M17_FRAME_BERT;
				unsigned errors = 0u;

				for (unsigned k = 0u; k < 8u; k++) {
					uint8_t sd = (uint8_t)((rx->dibit_reg >>
							       (2u * (7u - k))) & 3u);
					syms[k] = m17_dibit_to_symbol(sd);
				}
				if (m17_sync_from_symbols(syms, 0u, &type, &errors) == M17_OK) {
					if (type == M17_FRAME_LSF || type == M17_FRAME_STREAM) {
						for (unsigned k = 0u; k < 8u; k++) {
							rx->frame_syms[k] = syms[k];
						}
						rx->fill = 8u;
						rx->frame_type = (uint8_t)type;
						rx->collecting = true;
						rx->sync_matches++;
					} else {
						rx->unsupported_syncs++;
					}
				}
			}
			continue;
		}
		rx->frame_syms[rx->fill++] = m17_dibit_to_symbol(d);
		if (rx->fill >= M17_FRAME_SYMBOLS) {
			rx->fill = 0u;
			rx->sym_count = 0u; // no new sync can start inside this frame
			rx->collecting = false;
			dispatch_frame(rx);
		}
	}
	return i;
}

int m17_rx_stream_miss(m17_rx_stream_t *rx)
{
	m17_rx_stream_event_t ev;
	bool active;
	int st;

	if (rx == NULL) {
		return M17_ERR_ARG;
	}
	active = rx->stream.have_lsf || rx->stream.frames_received != 0u ||
		 rx->stream.late.have_mask != 0u;
	st = m17_stream_rx_lost(&rx->stream);
	event_init(&ev, M17_RX_STREAM_STAGE_MISS);
	ev.status = st;
	ev.end_of_stream = (st == M17_ERR_TIMEOUT);
	if (st == M17_ERR_TIMEOUT) {
		// Timeout: fail closed, discard the LSF, callsigns and late-entry cache.
		drop_partial(rx);
		m17_stream_rx_reset(&rx->stream);
		clear_lsf_state(rx);
	} else if (rx->lsf_cache_valid) {
		fill_lsf_fields(&ev, &rx->lsf_cache, rx->lsf_cache_supported, rx->lsf_cache_late);
	}
	if ((active || st != M17_OK) && rx->cb != NULL) {
		rx->cb(&ev, rx->ctx);
	}
	return st;
}
