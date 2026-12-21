// SPDX-License-Identifier: MIT
#include "radio2_tx_air.h"
#include <string.h>

static bool claim(void *ctx, uint8_t mode)
{
	radio2_tx_air_t *a = ctx;
	return a->claim(a->owner, mode);
}

static void release(void *ctx, bool abort)
{
	radio2_tx_air_t *a = ctx;
	a->head = a->used = 0;
	a->release(a->owner, abort);
}

static bool drained(void *ctx)
{
	return ((radio2_tx_air_t *)ctx)->done;
}

// A HAL chunk may cross header, payload and termination boundaries. Only
// the final chunk may be short. Never advance on queue refusal.
static bool pump(radio2_tx_air_t *a)
{
	unsigned limit = a->air->tx_chunk_syms;
	while (a->used && (a->used >= limit || a->last) && a->air->tx_space()) {
		air_tx_chunk_t c = {0};
		c.nsyms = a->used > limit ? limit : a->used;
		if (a->last && a->used == c.nsyms) c.flags = AIR_TX_LAST;
		unsigned bytes = (c.nsyms + 3u) / 4u;
		unsigned ahead = a->head / 4u;
		unsigned first = sizeof(a->data) - ahead;
		if (first > bytes) first = bytes;
		memcpy(c.syms, a->data + ahead, first);
		if (first < bytes) memcpy(c.syms + first, a->data, bytes - first);
		if (c.nsyms & 3u) c.syms[c.nsyms/4u] &= 0xffu << (8u - 2u*(c.nsyms & 3u));
		if (!a->air->tx_queue(&c)) return false;
		unsigned next = a->head + c.nsyms;
		if (next >= RADIO2_PENDING_SYMS) next -= RADIO2_PENDING_SYMS;
		a->head = next;
		a->used -= c.nsyms;
	}
	return true;
}

static bool append(void *ctx, radio2_tx_part_t part, const uint8_t *b, uint16_t bits)
{
	radio2_tx_air_t *a = ctx;
	bool binary = a->tx.cfg.mode == RADIO_MODE_DSTAR;
	unsigned n = binary ? bits : bits/2u;
	if (a->last || !n || (!binary && (bits & 1u)) || n > RADIO2_PENDING_SYMS - a->used)
		return false;
	unsigned at = (a->head + a->used) % RADIO2_PENDING_SYMS;
	for (unsigned i = 0; i < n; ++i) {
		unsigned sym;
		if (binary) sym = b[i] ? 1 : 3;
		else sym = (b[i/4] >> (6u-2u*(i%4))) & 3u;
		if (!(at & 3u)) a->data[at/4] = 0;
		a->data[at/4] |= sym << (6u-2u*(at%4));
		if (++at == RADIO2_PENDING_SYMS) at = 0;
	}
	a->used += n;
	a->last = part == R2_TX_END;
	return pump(a);
}

// YSF frames always carry a whole number of packed bytes. All regular
// provider chunks preserve that alignment; the last YSF chunk does too.
static bool append_ysf(void *ctx, radio2_tx_part_t part, const uint8_t *packed, uint16_t nbits)
{
	radio2_tx_air_t *a = ctx;
	unsigned nsyms = nbits / 2u;
	if (a->last || !nbits || (nbits & 7u) || ((a->head | a->used) & 3u) ||
	    nsyms > RADIO2_PENDING_SYMS - a->used)
		return false;
	unsigned at = (a->head + a->used) / 4u;
	if (at >= sizeof(a->data)) at -= sizeof(a->data);
	unsigned bytes = nbits / 8u;
	unsigned first = sizeof(a->data) - at;
	if (first > bytes) first = bytes;
	memcpy(a->data + at, packed, first);
	if (first < bytes) memcpy(a->data, packed + first, bytes - first);
	a->used += nsyms;
	a->last = part == R2_TX_END;
	return pump(a);
}

static bool profile_matches(const air_profile_t *p, uint8_t mode, bool outer)
{
	if (p->sym_rate != 4800 || p->timing != AIR_TIMING_CONTINUOUS || p->shaper) return false;
	switch (mode) {
	case RADIO_MODE_DSTAR:
		return p->levels == (outer ? 4 : 2) && p->shape == AIR_SHAPE_GAUSS &&
		       p->shape_param == 50 && p->dev_outer_hz == 1200;
	case RADIO_MODE_M17:
		return p->levels == 4 && p->shape == AIR_SHAPE_RRC &&
		       p->shape_param == 50 && p->dev_outer_hz == 2400;
	case RADIO_MODE_YSF:
		// The Type 1 framer emits the wide Dev bit.
		return p->levels == 4 && p->shape == AIR_SHAPE_RRC &&
		       p->shape_param == 20 && p->dev_outer_hz == 2700;
	default:
		return false;
	}
}

static inline void bind_callbacks(radio2_tx_config_t *cfg, radio2_tx_air_t *a, bool ysf_only)
{
	cfg->ctx = a;
	cfg->claim = claim;
	cfg->write = ysf_only ? append_ysf : append;
	cfg->drained = drained;
	cfg->release = release;
}

static __attribute__((always_inline)) inline bool prepare(bool bench, bool outer, bool ysf_only, radio2_tx_air_t *a, const hal_air_t *air, const air_profile_t *p,
			   const radio2_tx_config_t *c, uint32_t now)
{
	if (!a || a->tx.active || !air || !p || !c || (ysf_only && c->mode != RADIO_MODE_YSF) ||
	    !c->claim || !c->release ||
	    !air->fit || !air->tx_space || !air->tx_queue || !air->tx_chunk_syms ||
	    air->tx_chunk_syms > AIR_CHUNK_SYMS_MAX || (air->tx_chunk_syms & 3u) ||
	    !profile_matches(p, ysf_only ? RADIO_MODE_YSF : c->mode, outer)) return false;
	uint32_t fit = air->fit(p);
	if (!(fit & AIR_FIT_TX) || (!bench && (fit & (AIR_FIT_SHAPE_APPROX |
	    AIR_FIT_DEV_APPROX | AIR_FIT_RATE_DOUBLED | AIR_FIT_UNTESTED)))) return false;
	a->air = air;
	a->owner = c->ctx;
	a->claim = c->claim;
	a->release = c->release;
	a->head = a->used = 0;
	a->started = a->done = a->last = a->failed = false;
	// The packed modem FIFO cannot describe a fractional last byte.
	// Extend the alternating preamble backwards by one zero symbol.
	// Keep the sync, coded header, voice and exact end marker intact.
	if (outer) {
		_Static_assert((1u + DSTAR_BITSYNC_BITS + DSTAR_FRAMESYNC_BITS +
			DSTAR_HEADER_CODED_BITS + DSTAR_TERMINATION_BITS) % 4u == 0 &&
			DSTAR_FRAME_BITS % 4u == 0, "D-STAR FIFO alignment");
		a->data[0] = 3u << 6;
		a->used = 1;
	}
	if (ysf_only) {
		bind_callbacks(&a->tx.cfg, a, true);
		if (!radio2_tx_ysf_begin(&a->tx, &a->tx.cfg, now)) return false;
	} else {
		radio2_tx_config_t cfg = *c;
		bind_callbacks(&cfg, a, false);
		if (!radio2_tx_begin(&a->tx, &cfg, now)) return false;
	}
	// A HAL start with no preloaded chunk would send an empty carrier.
	// For a two-header YSF call even an immediate release must have
	// space for the padded voice frame and terminator without a credit.
	if (!a->head || (c->mode == RADIO_MODE_YSF &&
	    a->used + YSF_FRAME_BITS > RADIO2_PENDING_SYMS)) {
		radio2_tx_abort(&a->tx);
		return false;
	}
	return true;
}

bool radio2_tx_air_prepare(radio2_tx_air_t *a, const hal_air_t *air, const air_profile_t *p,
			   const radio2_tx_config_t *c, uint32_t now)
{
	return prepare(false, false, false, a, air, p, c, now);
}

bool radio2_tx_air_ysf_prepare(radio2_tx_air_t *a, const hal_air_t *air, const air_profile_t *p,
			       uint32_t now)
{
	return a && prepare(false, false, true, a, air, p, &a->tx.cfg, now);
}

#ifdef RADIO2_TX_AIR_BENCH
bool radio2_tx_air_bench_prepare(radio2_tx_air_t *a, const hal_air_t *air, const air_profile_t *p,
				 const radio2_tx_config_t *c, uint32_t now)
{
	return c && prepare(true, c->mode == RADIO_MODE_DSTAR, false, a, air, p, c, now);
}
#endif

bool radio2_tx_air_started(radio2_tx_air_t *a, uint32_t now)
{
	if (!a || !a->tx.active || a->started || a->failed) return false;
	a->started = true;
	a->tx.next_ms = now + 20u;
	return true;
}

void radio2_tx_air_event(radio2_tx_air_t *a, const air_event_t *ev)
{
	if (!a || !a->tx.active || !ev) return;
	if (ev->kind == AIR_EV_TX_DONE) {
		if (ev->arg || !a->last || a->used) a->failed = true;
		else a->done = true;
	} else if (ev->kind == AIR_EV_TX_UNDERRUN) a->failed = true;
	else if (!a->failed && ev->kind == AIR_EV_TX_SPACE && !pump(a)) a->failed = true;
}

static __attribute__((always_inline)) inline radio2_tx_result_t service(radio2_tx_air_t *a, uint32_t now,
								      bool input, const int16_t pcm[160],
								      bool last, bool ysf_only)
{
	if (!a || !a->tx.active) return R2_TX_IDLE;
	if (!a->started || a->failed || !pump(a)) {
		radio2_tx_abort(&a->tx);
		return R2_TX_FAILED;
	}
	if (!input) return radio2_tx_poll(&a->tx, now);
	return ysf_only ? radio2_tx_ysf_step(&a->tx, now, last) : radio2_tx_step(&a->tx, now, pcm, last);
}

radio2_tx_result_t radio2_tx_air_service(radio2_tx_air_t *a, uint32_t now,
					 bool input, const int16_t pcm[160], bool last)
{
	return service(a, now, input, pcm, last, false);
}

radio2_tx_result_t radio2_tx_air_ysf_service(radio2_tx_air_t *a, uint32_t now, bool input)
{
	return service(a, now, input, NULL, false, true);
}
