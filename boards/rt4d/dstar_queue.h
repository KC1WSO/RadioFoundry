// SPDX-License-Identifier: MIT
// Single radio-task consumer. The baseband FIFO retains the current record across polls.
#ifndef RT4D_DSTAR_QUEUE_H
#define RT4D_DSTAR_QUEUE_H
#include "baseband_rt4d.h"
#include "mode/radio2_dstar.h"
#include <string.h>

typedef struct {
	bool active;
	uint8_t ticks;
#if RT4D_MIXED_CHANNEL_RX
	bool defer;
#endif
} rt4d_dstar_queue_t;

#if RT4D_MIXED_CHANNEL_RX
// Trial decoding is confined to the idle service, without pack/AF changes.
// The loan is returned even for a bad PFCS or data-only header.
static inline bool rt4d_dstar_confirm(radio2_dstar_service_t *d, const dstar_d107_probe *probe)
{
	if (!d->ready || d->rx_active || d->codec_mem || !d->cfg.mem_acquire || !d->cfg.mem_release)
		return false;
	dstar_rx_voice_mem_t *mem = d->cfg.mem_acquire(d->cfg.ctx);
	if (!mem) return false;
	bool valid = false;
	if (dstar_rx_voice_init(&d->rx, mem, NULL, NULL, NULL)) {
		dstar_d107_resume(probe, &d->samples, &d->rx);
		(void)dstar_d107_push(&d->samples, &d->rx, NULL, 0);
		valid = d->samples.until_frame && d->rx.call_active && d->rx.header_valid;
	}
	memset(&d->rx, 0, sizeof(d->rx));
	dstar_d107_reset(&d->samples, NULL);
	d->cfg.mem_release(d->cfg.ctx);
	return valid;
}

// Resume the identical candidate under the normal service budget. The
// current FIFO record remains queued, including the unprocessed suffix.
static inline bool rt4d_dstar_adopt(rt4d_dstar_queue_t *q, radio2_dstar_service_t *d,
				    const dstar_d107_probe *probe, uint16_t offset)
{
	if (!offset || offset > RT4D_D107_BYTES || !radio2_dstar_sample_begin(d) || !rt4d_d107_takeover())
		return false;
	q->active = true;
	dstar_d107_resume(probe, &d->samples, &d->rx);
	d->sample_offset = offset;
	// This poll already spent its acquisition budget on the trial.
	q->defer = true;
	// Preserve the 20 ms HAL phase. The ring counts samples modulo 240.
	// Remove this record's prefix (the saved low nibble is still pending).
	// Prior whole 360-sample records leave either zero or one 10 ms tick.
	unsigned prefix = 2u*offset - (probe->ring.saved_low != 0);
	q->ticks = probe->ring.refill != prefix % 240u;
	return true;
}
#endif

// A completed 30 ms record supplies three 10 ms receive-only clock ticks.
// Do not mix microphone data into the decoder or consume another owner's D1 08.
static inline bool rt4d_dstar_clock(rt4d_dstar_queue_t *q, uint8_t *ulaw)
{
	if (!q->active || !q->ticks) return false;
	q->ticks--;
	memset(ulaw, 0xff, RT4D_AUDIO_SAMPLES);
	return true;
}

static inline bool rt4d_dstar_drain(rt4d_dstar_queue_t *q, radio2_dstar_service_t *svc)
{
	_Static_assert(RT4D_D107_BYTES == RADIO2_DSTAR_SAMPLE_BYTES, "D1 07 record size");
	if (!q->active || !svc->sample_input || !rt4d_d107_owned()) return false;
#if RT4D_MIXED_CHANNEL_RX
	if (q->defer) {
		q->defer = false;
		return true;
	}
#endif
	// 25 ms status poll. Limit to two completed records, including backlog recovery.
	for (unsigned i = 0; i < 64u && q->ticks <= 3u; ++i) {
		uint32_t missing;
		const uint8_t *record = rt4d_d107_peek(&missing);
		if (!record) break;
		if (missing && !radio2_dstar_sample_gap(svc, missing)) return false;
		bool done;
		if (!radio2_dstar_sample_step(svc, record, RT4D_D107_BYTES, &done)) return false;
		if (done) {
			rt4d_d107_consume();
			q->ticks += 3u;
		}
	}
	return true;
}
#endif
