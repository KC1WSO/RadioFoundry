// SPDX-License-Identifier: MIT
#pragma once
#include "baseband_rt4d.h"
#include "ysf_d107_rx.h"

// D107 owner is serialized on the radio task. Discard the record across a
// sequence hole before polling audio, even when a valid slot is due now.
static inline bool rt4d_ysf_drain(radio2_ysf_service_t *s, uint32_t now)
{
	_Static_assert(RT4D_D107_BYTES == 180, "D107 payload");
	if (!s->timed || !rt4d_d107_owned() || !mode_profile_allows_extended(s->cfg.profile))
		return false;
	for (unsigned i = 0; i < 2; i++) {
		uint32_t missing;
		const uint8_t *p = rt4d_d107_peek(&missing);
		if (!p) break;
		rt4d_ysf_record(s, missing ? NULL : p, RT4D_D107_BYTES, now);
		rt4d_d107_consume();
		if (s->sink_failed) return false;
	}
	rt4d_ysf_poll(s, now);
	return !s->sink_failed;
}

// Live input. Keep the FIFO head owned until the current fit finishes.
// The producer drops newest on overflow, so a retained record is immutable.
// Continue the fit at its original sample timestamp and service the modem
// in wall time even without a new record. Never play across a queue gap.
static inline bool rt4d_ysf_service(radio2_ysf_service_t *s, uint32_t now)
{
	if (!s || !s->timed || !s->mem || !rt4d_d107_owned() ||
	    !mode_profile_allows_extended(s->cfg.profile)) return false;
	rt4d_ysf_job_t *job = &s->mem->scan.job;
	rt4d_ysf_rx_t *r = &s->mem->samples;
	uint32_t missing;
	const uint8_t *p = rt4d_d107_peek(&missing);
	if (job->stage && !p) return false;
	bool gap = p && (missing || now - r->last_ms > 60u);
	// Never timestamp a modem download with the time before a costly fit.
	if (!gap) rt4d_ysf_poll(s, now);
	if (s->sink_failed) return false;
	if (p) {
		uint32_t sample_ms = job->stage && !gap ? r->last_ms : now;
		(void)rt4d_ysf_step(s, gap ? NULL : p, RT4D_D107_BYTES, sample_ms, job);
		if (!job->stage) rt4d_d107_consume();
		if (r->pending && !r->submitted) {
			r->due_ms = now + 30u;
			r->next_ms = r->due_ms + 100u;
		}
	}
	return !s->sink_failed;
}
