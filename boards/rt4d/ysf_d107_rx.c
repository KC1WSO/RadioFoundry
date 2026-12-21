// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// Causal opt-in D107 receiver. One serial radio-task owner; no heap.
// Timing is fixed at 360 signed nibbles per 30 ms and 1200 per YSF frame.
#if defined(YSF_D107_RX) && YSF_D107_RX
#include "ysf_d107_rx.h"
#include "ysf/ysf_fich_soft.h"
#include <string.h>

static int sample(const uint8_t *p, int i)
{
	int v = (p[i/2] >> ((i&1) ? 0 : 4)) & 15;
	return v >= 8 ? v-16 : v;
}

static int gain(const uint8_t *p)
{
	int energy = 0;
	for (int i = 0; i < 360; i++) {
		int v = sample(p, i);
		energy += v*v;
	}
	return energy < 3600 ? 9 : 5;
}

static void put(uint8_t *dst, unsigned i, int v)
{
	if (i&1) dst[i/2] |= (uint8_t)(v&15);
	else dst[i/2] = (uint8_t)((v&15)<<4);
}

static void rt4d_ysf_prefix(rt4d_ysf_prefix_t *p, const uint8_t block[180], unsigned hit, int end)
{
	int g = gain(block);
	// The first two candidate prefixes need at most one following record.
	if (p->hits && p->hits <= 2 && p->count < 340) {
		unsigned k = p->hits-1;
		p->gain[k][1] = g;
		for (unsigned i = p->count; i < 340; i++)
			put(p->first[k], i, sample(block, i-p->count));
		p->count = 340;
	}
	if (hit == 1) p->hits = 0;
	int start = end - 68;
	if (hit && hit <= 3 && hit == p->hits+1u && end >= 0 && end < 360 &&
	    (start >= 0 || p->tail_gain)) {
		unsigned k = hit-1;
		uint8_t *dst = k < 2 ? p->first[k] : p->third;
		p->count = 360-start;
		if (k < 2 && p->count > 340) p->count = 340;
		p->split[k] = start < 0 ? -start : p->count;
		p->gain[k][0] = start < 0 ? p->tail_gain : g;
		p->gain[k][1] = g;
		for (int i = 0; i < p->count; i++) {
			int n = start+i;
			put(dst, i, n < 0 ? sample(p->tail, n+68) : sample(block, n));
		}
		p->hits = hit;
	} else if (hit) p->hits = 0;
	memcpy(p->tail, block+146, sizeof(p->tail));
	p->tail_gain = g;
}

// D107 can retain the shape of the YSF sync even when level slicing
// loses dibits. Compare second differences to suppress DC and ramps.
// At 12 kSa/s every other 4800-symbol/s center is halfway between samples.
static int ysf_sample(const rt4d_ysf_scan_t *a, const uint8_t *p, int i)
{
	return i < 0 ? sample(a->prefix.tail, i + 68) : sample(p, i);
}

static int ysf_shape(const rt4d_ysf_scan_t *a, const uint8_t *p, int i)
{
	// D471C9634D, mapping 00,01,10,11 to +1,+3,-1,-3. Second
	// differences divided by two, with squared norm 208.
	static const int8_t pattern[18] = {
		-3,-1,2,-4,5,-1,-4,5,-3,3,-2,-2,3,-3,5,-4,-1,5
	};
	int prev = 2 * ysf_sample(a, p, i);
	int mid = ysf_sample(a, p, i + 2) + ysf_sample(a, p, i + 3);
	int dot = 0, energy = 0;
	for (int j = 0; j < 18; j++) {
		int k = i + (j + 2) * 5 / 2;
		int v = ysf_sample(a, p, k);
		v += (j & 1) ? ysf_sample(a, p, k + 1) : v;
		int delta = v - 2*mid + prev;
		dot += delta * pattern[j];
		energy += delta * delta;
		prev = mid;
		mid = v;
	}
	// Normalized magnitude >= 5/6 initially and >= 3/4 for repeats.
	// |delta| <= 60 and 18 terms, so both products fit signed 32 bits.
	if (!energy || (a->ysf_hits ? 16*dot*dot < 9*208*energy : 36*dot*dot < 25*208*energy))
		return 0;
	return dot > 0 ? 1 : -1;
}

bool rt4d_ysf_repeat(rt4d_ysf_scan_t *a, const uint8_t *p)
{
	// Require three independent, same-polarity syncs exactly 100 ms
	// apart. Use the prefix tail for split syncs.
	unsigned hit = 0;
	int found = 0;
	int end = a->ysf_hits ? a->ysf_due : a->prefix.tail_gain ? 0 : 48;
	for (; end < 360; ++end) {
		int sign = ysf_shape(a, p, end - 48);
		if (a->ysf_hits && sign * a->ysf_hits <= 0) {
			a->ysf_hits = 0;
			// An opposite-polarity repeat passed the lower confirmation
			// threshold only. It cannot seed a new series here.
			continue;
		}
		if (!sign) continue;
		a->ysf_hits += sign;
		hit = (a->ysf_hits < 0 ? -a->ysf_hits : a->ysf_hits);
		found = end;
		if (hit == 3) {
			rt4d_ysf_prefix(&a->prefix, p, hit, found);
			a->ysf_hits = 0;
			return a->prefix.hits == 3;
		}
		end += 1200;
		break;
	}
	rt4d_ysf_prefix(&a->prefix, p, hit, found);
	a->ysf_due = end - 360;
	return false;
}

static void unpack(const rt4d_ysf_prefix_t *p, unsigned k, int8_t *out, unsigned n)
{
	const uint8_t *data = k == 2 ? p->third : p->first[k];
	for (unsigned i = 0; i < n; i++)
		out[i] = (int8_t)(sample(data, i)*p->gain[k][i >= p->split[k]]);
}

static const int8_t levels[] = {1,3,-1,-3};

static int reference(unsigned j)
{
	return levels[(YSF_FS_VALUE >> (38-2*j))&3];
}

static int16_t q8(float y)
{
	float q = y*256;
	return q > INT16_MAX ? INT16_MAX : q < INT16_MIN ? INT16_MIN :
	       (int16_t)(q < 0 ? q-0.5f : q+0.5f);
}

static int prefix(rt4d_ysf_rx_t *r, ysf_d107_work_t *w, ysf_fich_fields_t *h)
{
	float dot = 0, power = 0;
	for (unsigned j = 0; j < 20; j++) {
		float y = ysf_d107_eval(&r->acquisition, w->samples+j*5/2, j);
		dot += y*reference(j);
		power += y*y;
	}
	if (!power || dot*dot < 0.75f*0.75f*124*power) return YSF_ERR_SYNC;
	for (unsigned j = 20; j < 120; j++)
		w->symbols[j-20] = q8(ysf_d107_eval(&r->acquisition, w->samples+j*5/2, j)*124/dot);
	return ysf_fich_decode_soft_ws(w->symbols, h, &r->soft, w->target+20);
}

static float train(rt4d_ysf_rx_t *r, ysf_d107_work_t *w)
{
	float slope = 0, error = 0;
	// Exclude derivative endpoints outside this prefix.
	for (int j = 1; j < 119; j++) {
		const int8_t *p = w->samples+j*5/2;
		float y = ysf_d107_eval(&r->channel, p, j);
		float d = (ysf_d107_eval(&r->channel, p+1, j) -
		           ysf_d107_eval(&r->channel, p-1, j))*0.5f;
		error += d*(w->target[j]-y);
		slope += d*d;
	}
	float shift = slope > 0 ? error/slope : 0;
	return shift > 0.25f ? 0.25f : shift < -0.25f ? -0.25f : shift;
}

static unsigned payload(rt4d_ysf_rx_t *r, rt4d_ysf_work_t *w, const ysf_fich_fields_t *h,
                        float shift)
{
	unsigned mask = 0;
	const int16_t *vch[5];
	for (unsigned b = 0; b < 5; b++) {
		for (unsigned i = 0; i < 36; i++) {
			unsigned j = 156 + b*72 + i;
			const int8_t *p = r->samples+j*5/2;
			float y = ysf_d107_eval(&r->channel, p, j);
			float d = (ysf_d107_eval(&r->channel, p+1, j) -
			           ysf_d107_eval(&r->channel, p-1, j))*0.5f;
			unsigned k = 72 + b*144 + 2*i;
			w->payload[k] = y < 0;
			w->payload[k+1] = y < -2 || y > 2;
			r->vch[b][i] = q8(y+shift*d);
		}
		vch[b] = r->vch[b];
		int rc = ysf_vd1_voice_frame(h, w->payload, 720, b, r->frames[b]);
		if (rc == YSF_ERR_UNCORRECTABLE)
			rc = ysf_vd1_voice_soft(h, vch[b], 36, r->frames[b]);
		if (rc >= 0) mask |= 1u << b;
	}
	int extra = ysf_vd1_recover_group(h, vch, mask, r->frames, &w->drift);
	return mask | (extra < 0 ? 0u : (unsigned)extra);
}

bool rt4d_ysf_listen(radio2_ysf_service_t *s, uint32_t now)
{
	if (!s || s->timed || !radio2_ysf_timed_attach(s)) return false;
	memset(&s->mem->scan, 0, sizeof(s->mem->scan));
	memset(&s->mem->samples, 0, sizeof(s->mem->samples));
	s->mem->samples.last_ms = now;
	return true;
}

static bool start(radio2_ysf_service_t *s, const rt4d_ysf_prefix_t *p, uint32_t now)
{
	rt4d_ysf_rx_t *r = &s->mem->samples;
	memset(r, 0, sizeof(*r));
	unpack(p, 2, r->samples, p->count);
	r->count = p->count;
	r->last_ms = r->stream_ms = now;
	r->running = true;
	return true;
}

bool rt4d_ysf_adopt(radio2_ysf_service_t *s, const rt4d_ysf_prefix_t *prefix, uint32_t now)
{
	if (!prefix || prefix->hits != 3 || prefix->count < 69 ||
	    prefix->count > 428 || !rt4d_ysf_listen(s, now)) return false;
	s->mem->scan.prefix = *prefix;
	return start(s, prefix, now);
}

static void stop(radio2_ysf_service_t *s)
{
	rt4d_ysf_rx_t *r = &s->mem->samples;
	r->running = r->pending = false;
	memset(&s->mem->scan, 0, sizeof(s->mem->scan));
	radio2_ysf_timed_finish(s, false);
}

void rt4d_ysf_poll(radio2_ysf_service_t *s, uint32_t now)
{
	if (!s || !s->timed || !s->mem) return;
	rt4d_ysf_rx_t *r = &s->mem->samples;
	if (r->running && now-r->last_ms > 60) {
		r->gaps++;
		stop(s);
		return;
	}
	(void)radio2_ysf_timed_poll(s, now);
	if (s->sink_failed || !mode_profile_allows_extended(s->cfg.profile)) {
		stop(s);
		return;
	}
	if (r->pending && s->slots.cursor == 5) {
		r->pending = false;
		if (!radio2_ysf_timed_push(s, r->due_ms, r->mask, r->frames)) stop(s);
		else r->submitted++;
	}
}

static bool accept_prefix(radio2_ysf_service_t *s, ysf_fich_fields_t *h)
{
	rt4d_ysf_rx_t *r = &s->mem->samples;
	if (prefix(r, &s->work.fit, h) != YSF_OK) {
		r->bad++;
		if (++r->missed >= YSF_SYNC_LOSS_FRAMES) stop(s);
		return false;
	}
	r->valid++;
	r->missed = 0;
	if (h->dt != YSF_DT_VD_TYPE1 || h->fi == YSF_FI_TERMINATOR) {
		radio2_ysf_timed_finish(s, h->dt == YSF_DT_VD_TYPE1);
		r->running = r->pending = false;
		memset(&s->mem->scan, 0, sizeof(s->mem->scan));
		return false;
	}
	if (h->fi == YSF_FI_HEADER) {
		if (!radio2_ysf_timed_begin(s)) {
			stop(s);
			return false;
		}
	} else if (h->fi != YSF_FI_COMM || !s->call_active) {
		stop(s); // no inference of a missed header
		return false;
	}
	return true;
}

enum { INPUT, SYNC_FIT, PREFIX, TRAIN, PAYLOAD };

bool rt4d_ysf_step(radio2_ysf_service_t *s, const uint8_t *block, unsigned length,
                    uint32_t now, rt4d_ysf_job_t *job)
{
	if (!s || !s->timed || !s->mem || !job) return false;
	rt4d_ysf_rx_t *r = &s->mem->samples;
	rt4d_ysf_scan_t *a = &s->mem->scan;
	const rt4d_ysf_prefix_t *pre = &a->prefix;
	ysf_d107_work_t *w = &s->work.fit;
	bool good = false;
	if (!block || length != 180 || now-r->last_ms > 60 ||
	    (job->stage && (!r->running || now != r->last_ms))) {
		r->gaps++;
		stop(s);
		r->last_ms = now;
		*job = (rt4d_ysf_job_t){0};
		return false;
	}
	if (job->stage == INPUT) {
		if (!r->running) {
			r->last_ms = now; // retain input continuity while a clean call tail drains
			if (s->sink_call || s->sink_failed || !mode_profile_allows_extended(s->cfg.profile))
				return false;
			return rt4d_ysf_repeat(a, block) && start(s, pre, now);
		}
		r->stream_ms += 30;
		int32_t skew = (int32_t)(now-r->stream_ms);
		if (pre->hits != 3 || skew < -60 || skew > 60) {
			r->gaps++;
			stop(s);
			return false;
		}
		r->last_ms = now;
		int g = gain(block);
		unsigned j = 0;
		while (j < 360 && r->count < 1242) {
			r->samples[r->count++] = (int8_t)(sample(block, j)*g);
			j++;
		}
		job->offset = j;
		job->prime = r->prime < 2;
		if (!job->prime && r->count < 1242) return false;
		if (r->pending) {
			r->overrun++;
			stop(s);
			return false;
		}
		job->stage = PREFIX;
		if (!r->prime) {
			for (int k = 0; k < 2; k++)
				unpack(pre, k, w->samples+90*k, 90);
			memcpy(w->samples+180, r->samples, 90);
			for (unsigned i = 0; i < 60; i++) w->target[i] = reference(i%20);
			job->stage = SYNC_FIT;
		}
	}
	switch (job->stage) {
	case SYNC_FIT:
		if (ysf_d107_fit_step(&r->acquisition, w, true, &job->cursor))
			job->stage = PREFIX;
		return false;
	case PREFIX:
		if (job->prime) unpack(pre, r->prime++, w->samples, 340);
		else memcpy(w->samples, r->samples, 340);
		if (!accept_prefix(s, &job->fields)) break;
		for (unsigned j = 0; j < 20; j++) w->target[j] = reference(j);
		job->stage = TRAIN;
		return false;
	case TRAIN:
		if (!ysf_d107_fit_step(&r->channel, w, false, &job->cursor)) return false;
		if (!job->prime && job->fields.fi == YSF_FI_COMM) {
			job->stage = PAYLOAD;
			return false;
		}
		good = true;
		break;
	case PAYLOAD: {
		float shift = train(r, w);
		r->mask = (uint8_t)payload(r, &s->work, &job->fields, shift);
		if (!r->scheduled) {
			r->next_ms = now + 30;
			r->scheduled = true;
		}
		r->due_ms = r->next_ms;
		r->pending = true;
		good = true;
		break;
	}
	default:
		stop(s);
		break;
	}
	if (!job->prime && r->running) {
		if (r->scheduled) r->next_ms += 100;
		memcpy(r->samples, r->samples+1200, 42);
		r->count = 42;
		int g = gain(block);
		for (unsigned i = job->offset; i < 360; ++i)
			r->samples[r->count++] = (int8_t)(sample(block, i)*g);
	}
	job->stage = INPUT;
	return good;
}

bool rt4d_ysf_record(radio2_ysf_service_t *s, const uint8_t *block, unsigned length, uint32_t now)
{
	rt4d_ysf_job_t job = {0};
	bool ok;
	do {
		ok = rt4d_ysf_step(s, block, length, now, &job);
	} while (job.stage);
	return ok;
}
#endif
