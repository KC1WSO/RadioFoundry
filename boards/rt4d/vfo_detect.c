// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// RT-4D VFO modulation auto-detect: host-testable DMR/P25/NXDN/YSF/M17/D-STAR sync detector.
#include "vfo_detect.h"

#include <stddef.h>
#include <string.h>

#include "dmr/fec/dmrFec.h"
#include "p25/p25.h"

// DMR 48-bit sync words in bitstream order, as used by core/dmr/sfr.c (ETSI TS 102 361-1 9.1.1):
// four voice and four data variants (BS/MS, slot 1/2). A 2-bit dibit code 00/01/10/11 is the
// +1/+3/-1/-3 FSK level, so packing 24 symbols into a 48-bit shift register compares directly.
static const uint64_t DMR_SYNC[] = {
	0x7F7D5DD57DFDULL, 0x755FD7DF75F7ULL, 0x5D577F7757FFULL, 0x7DFFD5F55D5FULL,
	0xD5D7F77FD757ULL, 0xDFF57D75DF5DULL, 0xF7FDD5DDFD55ULL, 0xD7557F5FF7F5ULL,
};
// P25 Phase 1 frame sync: 24 packed dibits (TIA-102.BAAA 8.3), 48-bit value.
#define P25_SYNC_PAT	0x5575F5FF77FFULL
// NXDN FSW: 10 packed dibits (nxdn_rx.c NXDN_SYNCS, id 0); top 20 bits of CD F5 90.
#define NXDN_SYNC_PAT	0x0000000CDF59ULL
// YSF frame sync: 40 bits / 20 C4FM dibits (Yaesu Amateur Radio Digital Standards v1.02, FS).
#define YSF_SYNC_PAT	0xD471C9634DULL
// M17 sync bursts (M17 spec, frame sync values are the packed dibits of the 8 symbols):
// LSF 0x55F7, BERT 0xDF55, Stream 0xFF5D, Packet 0x75FF. The LSF burst must follow an alternating
// outer-symbol preamble; 16 preamble symbols always end with +3,-3 pairs (packed 0x77777777).
#define M17_LSF_SYNC		0x55F7u
#define M17_PREAMBLE_PACKED	0x77777777ULL
#define DSTAR_FRAME_SYNC	0x7650u	// JARL 15-bit frame sync 111011001010000
#define DSTAR_FRAME_SYNC_INV	0x09AFu	// same 15-bit field with inverted GMSK polarity

#define VFO_REG_BITS		58u	// 24 sync symbols + 5 pre-sync slot-type symbols
#define VFO_SYNC_MASK		((1ULL << 48) - 1u)
#define VFO_DMR_SLOT_POST_SYMS	5u	// 10 slot-type bits after the 48-bit sync (5 dibits)

typedef struct {
	uint8_t mode;
	uint8_t nsyms;
	uint8_t max_errs;
	bool symbol_errors;
	uint64_t pat;
} sync_pat_t;

static const sync_pat_t P25_PAT = { RT4D_VFO_MODE_P25, RT4D_VFO_P25_SYNC_SYMS,
				    RT4D_VFO_P25_SYNC_ERRORS, true, P25_SYNC_PAT };
static const sync_pat_t NXDN_PAT = { RT4D_VFO_MODE_NXDN, RT4D_VFO_NXDN_SYNC_SYMS,
				     RT4D_VFO_NXDN_SYNC_ERRORS, true, NXDN_SYNC_PAT };
static const sync_pat_t YSF_PAT = { RT4D_VFO_MODE_YSF, RT4D_VFO_YSF_SYNC_SYMS,
				    RT4D_VFO_YSF_SYNC_ERRORS, false, YSF_SYNC_PAT };

static uint8_t pop32(uint32_t x)
{
	x -= (x >> 1) & 0x55555555u;
	x = (x & 0x33333333u) + ((x >> 2) & 0x33333333u);
	x = (x + (x >> 4)) & 0x0f0f0f0fu;
	return (uint8_t)((x * 0x01010101u) >> 24);
}

static uint8_t bit_errors(uint64_t a, uint64_t b)
{
	uint64_t x = a ^ b;
	return (uint8_t)(pop32((uint32_t)x) + pop32((uint32_t)(x >> 32)));
}

static uint8_t sym_errors(uint64_t a, uint64_t b)
{
	// The caller passes exactly the low bits of the sync window.
	uint64_t x = a ^ b;
	x = (x | (x >> 1)) & 0x5555555555555555ull;
	return bit_errors(x, 0);
}

static uint8_t sym_get(const uint8_t *p, uint16_t i)
{
	return (uint8_t)((p[i >> 2] >> (6u - 2u * (i & 3u))) & 3u);
}

static bool near_tol(uint32_t value, uint32_t want, uint32_t tol)
{
	return value >= want - tol && value <= want + tol;
}

static bool near_u32(uint32_t value, uint32_t want)
{
	return near_tol(value, want, RT4D_VFO_SYNC_SPACING_TOL);
}

static bool near_multiple(uint32_t value, uint32_t unit)
{
	uint32_t r = value % unit;

	return r <= RT4D_VFO_SYNC_SPACING_TOL || unit - r <= RT4D_VFO_SYNC_SPACING_TOL;
}

static bool spacing_ok(uint8_t mode, uint32_t delta, uint32_t rate_hz)
{
	switch (mode) {
	case RT4D_VFO_MODE_DMR:
		return near_u32(delta, RT4D_VFO_SYNC_SPACING_A) ||
		       near_u32(delta, RT4D_VFO_SYNC_SPACING_B);
	case RT4D_VFO_MODE_P25:
		// The first voice sync follows a header, not another LDU. Waiting
		// for two LDU syncs can miss the entire first voice unit.
		if (near_u32(delta, P25_HDU_SYMS)) return true;
		// One HF6853 30 ms chunk is 144 symbols; a dropped or duplicated chunk shifts the
		// apparent sync spacing by +/-144 (and +/-288) symbols.
		return near_u32(delta, RT4D_VFO_P25_SYNC_SPACING - 2u * RT4D_VFO_SYNC_SPACING_A) ||
		       near_u32(delta, RT4D_VFO_P25_SYNC_SPACING - RT4D_VFO_SYNC_SPACING_A) ||
		       near_u32(delta, RT4D_VFO_P25_SYNC_SPACING) ||
		       near_u32(delta, RT4D_VFO_P25_SYNC_SPACING + RT4D_VFO_SYNC_SPACING_A) ||
		       near_u32(delta, RT4D_VFO_P25_SYNC_SPACING + 2u * RT4D_VFO_SYNC_SPACING_A);
	case RT4D_VFO_MODE_NXDN: {
		// 30 ms chunks carry 144 symbols at 4800 sym/s (NXDN96) but 72 at 2400 sym/s (NXDN48).
		uint32_t chunk = rate_hz == 2400u ? 72u : RT4D_VFO_SYNC_SPACING_A;
		return near_u32(delta, RT4D_VFO_NXDN_SYNC_SPACING) ||
		       near_u32(delta, RT4D_VFO_NXDN_SYNC_SPACING - chunk) ||
		       near_u32(delta, RT4D_VFO_NXDN_SYNC_SPACING + chunk) ||
		       near_u32(delta, RT4D_VFO_NXDN_SYNC_SPACING - 2u * chunk) ||
		       near_u32(delta, RT4D_VFO_NXDN_SYNC_SPACING + 2u * chunk);
	}
	case RT4D_VFO_MODE_YSF:
		return near_u32(delta, RT4D_VFO_YSF_FRAME_SYMS);
	case RT4D_VFO_MODE_M17:
		return near_u32(delta, RT4D_VFO_M17_FRAME_SYMS);
	default:
		return false;
	}
}

static uint8_t confirm_hits(uint8_t mode)
{
	return mode == RT4D_VFO_MODE_NXDN ? RT4D_VFO_NXDN_CONFIRM_HITS : 2u;
}

void rt4d_vfo_detect_init_rate(rt4d_vfo_detect_t *d, uint32_t hold_ms, uint32_t rate_hz)
{
	if (d == NULL) {
		return;
	}
	memset(d, 0, sizeof(*d));
	d->hold_ms = hold_ms != 0u ? hold_ms : RT4D_VFO_HOLD_MS_DEFAULT;
	d->rate_hz = rate_hz == 2400u ? 2400u : 4800u;
	d->enabled = RT4D_VFO_DETECT_ALL_MODES;
}

void rt4d_vfo_detect_set_enabled(rt4d_vfo_detect_t *d, uint8_t enabled_mask)
{
	if (d != NULL) {
		d->enabled = (uint8_t)(enabled_mask & RT4D_VFO_DETECT_ALL_MODES);
	}
}

void rt4d_vfo_detect_init(rt4d_vfo_detect_t *d, uint32_t hold_ms)
{
	rt4d_vfo_detect_init_rate(d, hold_ms, 4800u);
}

void rt4d_vfo_detect_reset(rt4d_vfo_detect_t *d)
{
	if (d == NULL) {
		return;
	}
	memset(d, 0, offsetof(rt4d_vfo_detect_t, hold_ms));
	if (d->hold_ms == 0u) d->hold_ms = RT4D_VFO_HOLD_MS_DEFAULT;
	if (d->rate_hz != 2400u) d->rate_hz = 4800u;
}

static uint8_t m17_sync_errors(uint64_t reg, uint8_t *out)
{
	static const uint16_t syncs[4] = { 0x55F7u, 0xDF55u, 0xFF5Du, 0x75FFu };
	uint8_t best = 0xFFu;

	for (unsigned k = 0; k < 4u; k++) {
		uint8_t e = sym_errors(reg & 0xFFFFu, syncs[k]);
		if (e < best) {
			best = e;
		}
	}
	if (out != NULL) {
		*out = best;
	}
	return best;
}

static bool m17_lsf_preamble_ok(uint64_t reg)
{
	return ((reg >> 16) & 0xFFFFFFFFu) == M17_PREAMBLE_PACKED &&
	       sym_errors(reg & 0xFFFFu, M17_LSF_SYNC) <= RT4D_VFO_M17_SYNC_ERRORS;
}

// Normalize polarity before checking preamble phase. A standard 32-bit
// preamble ends in 10. An inverse sync after that same preamble is the
// termination pattern. Retain odd-length acquisition with 48 alternating
// bits of evidence, beyond the 32-bit termination prefix.
static bool dstar_signature(uint64_t g, bool *inverted)
{
	uint16_t sync = g & 0x7FFFu;
	if (sync != DSTAR_FRAME_SYNC && sync != DSTAR_FRAME_SYNC_INV) return false;
	*inverted = sync == DSTAR_FRAME_SYNC_INV;
	uint64_t preamble = (*inverted ? ~g : g) >> RT4D_VFO_DSTAR_SYNC_BITS;

	return (uint32_t)preamble == 0xAAAAAAAAu ||
	       (preamble & 0xFFFFFFFFFFFFULL) == 0x555555555555ULL;
}

// Published slow-data sync 0x55 2D 16 plus the JARL resync bit pattern 0xAA B4 68, and each with
// inverted polarity. Capture validation will select the on-air variant; requiring two words
// 2016 bits apart keeps a false match from refreshing the hold.
static bool dstar_resync_match(uint64_t g)
{
	static const uint32_t pats[4] = { 0x552D16u, 0xAAD2E9u, 0xAAB468u, 0x554B97u };
	uint32_t v = (uint32_t)(g & 0xFFFFFFu);

	for (unsigned k = 0; k < 4u; k++) {
		if (v == pats[k]) {
			return true;
		}
	}
	return false;
}

static bool mode_enabled(const rt4d_vfo_detect_t *d, uint8_t mode)
{
	return (d->enabled & RT4D_VFO_DETECT_MODE_BIT(mode)) != 0u;
}

// A full match cannot have fewer errors than its low-word subset.
// Reject impossible candidates using only unsigned 32-bit operations.
static inline bool within4(uint32_t x)
{
	x &= x-1u;
	x &= x-1u;
	x &= x-1u;
	return !(x & (x-1u));
}

static uint8_t match_mode(rt4d_vfo_detect_t *d, uint64_t reg)
{
	if (d->rate_hz == 4800u) {
		if (d->symbols >= RT4D_VFO_DMR_SYNC_SYMS) {
			// An M17 sync can only start after an exact alternating
			// preamble, continue on cadence, or refresh an existing lock.
			unsigned ci = RT4D_VFO_MODE_M17 - 1u;
			if (mode_enabled(d, RT4D_VFO_MODE_M17) &&
			    (d->mode == RT4D_VFO_MODE_M17 ||
			     (d->cand_valid[ci] && spacing_ok(RT4D_VFO_MODE_M17,
					d->sym_pos - d->cand_pos[ci], d->rate_hz)) ||
			     m17_lsf_preamble_ok(reg)) &&
			    m17_sync_errors(reg, NULL) <= RT4D_VFO_M17_SYNC_ERRORS)
				return RT4D_VFO_MODE_M17;

			// Every DMR and P25 sync dibit is outer. Count the 24
			// inner dibits before considering any individual pattern.
			uint32_t inner = (~(uint32_t)reg & 0x55555555u) |
					 ((~(uint32_t)(reg >> 32) & 0x5555u) << 1);
			if (within4(inner)) {
				if (mode_enabled(d, RT4D_VFO_MODE_DMR)) {
					for (unsigned k = 0; k < sizeof(DMR_SYNC)/sizeof(DMR_SYNC[0]); ++k) {
						if (within4((uint32_t)(reg ^ DMR_SYNC[k])) &&
						    bit_errors(reg & VFO_SYNC_MASK, DMR_SYNC[k]) <= RT4D_VFO_DMR_SYNC_ERRORS)
							return RT4D_VFO_MODE_DMR;
					}
				}
				if (mode_enabled(d, RT4D_VFO_MODE_P25) &&
				    sym_errors(reg & ((1ull << (2u * RT4D_VFO_P25_SYNC_SYMS)) - 1u), P25_SYNC_PAT) <= RT4D_VFO_P25_SYNC_ERRORS)
					return RT4D_VFO_MODE_P25;
			}
		}
	}
	if (d->symbols >= RT4D_VFO_NXDN_SYNC_SYMS && mode_enabled(d, RT4D_VFO_MODE_NXDN)) {
		// Collapse each nonzero XOR dibit to one mismatch. Clear two.
		uint32_t x = (uint32_t)reg ^ NXDN_SYNC_PAT;
		x = (x | (x >> 1)) & 0x55555u;
		x &= x-1u;
		if (!(x & (x-1u))) return RT4D_VFO_MODE_NXDN;
	}
	if (d->rate_hz == 4800u && d->symbols >= RT4D_VFO_YSF_SYNC_SYMS &&
	    mode_enabled(d, RT4D_VFO_MODE_YSF) && within4((uint32_t)(reg ^ YSF_SYNC_PAT)) &&
	    bit_errors(reg & 0xffffffffffULL, YSF_SYNC_PAT) <= RT4D_VFO_YSF_SYNC_ERRORS)
		return RT4D_VFO_MODE_YSF;
	return RT4D_VFO_MODE_NONE;
}

static uint8_t match_errors(const rt4d_vfo_detect_t *d, uint64_t reg, uint8_t mode)
{
	if (mode == RT4D_VFO_MODE_DMR) {
		uint8_t best = 0xFFu;
		for (unsigned k = 0; k < sizeof(DMR_SYNC) / sizeof(DMR_SYNC[0]); k++) {
			uint8_t e = bit_errors(reg & VFO_SYNC_MASK, DMR_SYNC[k]);
			if (e < best) {
				best = e;
			}
		}
		return best;
	}
	if (mode == RT4D_VFO_MODE_M17) {
		uint8_t best = 0xFFu;
		(void)m17_sync_errors(reg, &best);
		return best;
	}
	const sync_pat_t *p = mode == RT4D_VFO_MODE_P25 ? &P25_PAT :
			       mode == RT4D_VFO_MODE_YSF ? &YSF_PAT : &NXDN_PAT;
	uint64_t mask = (1ULL << (2u * p->nsyms)) - 1u;
	return p->symbol_errors ? sym_errors(reg & mask, p->pat) :
				  bit_errors(reg & mask, p->pat);
}

// Apply a validated sync hit (DMR arrives here after the slot-type polarity check).
static void apply_hit(rt4d_vfo_detect_t *d, uint8_t hit, uint8_t err, uint32_t sync_pos,
		      uint32_t now_ms, uint32_t *events)
{
	if (d->mode == hit) {
		if (hit == RT4D_VFO_MODE_M17 || hit == RT4D_VFO_MODE_YSF) {
			// Locked M17/YSF refreshes only on the frame cadence: bare payload
			// look-alikes must not extend the hold off-grid.
			unsigned ci = (unsigned)(hit - 1u);
			if (!d->cand_valid[ci]) {
				// A lost record destroys frame phase. The first hit
				// re-establishes the grid but cannot extend the hold.
				d->cand_valid[ci] = true;
				d->cand_pos[ci] = sync_pos;
				return;
			}
			uint32_t delta = sync_pos - d->cand_pos[ci];
			uint32_t frame = hit == RT4D_VFO_MODE_M17 ? RT4D_VFO_M17_FRAME_SYMS :
								     RT4D_VFO_YSF_FRAME_SYMS;
			if (!near_multiple(delta, frame)) {
				return;
			}
			d->cand_pos[ci] = sync_pos;
		}
		d->last_sync_ms = now_ms;
		d->sync_errors = err;
		*events |= RT4D_VFO_EV_SYNC;
		return;
	}
	if (d->mode != RT4D_VFO_MODE_NONE) {
		return;	// already locked to a different mode
	}
	unsigned ci = (unsigned)(hit - 1u);
	if (d->cand_valid[ci] && spacing_ok(hit, sync_pos - d->cand_pos[ci], d->rate_hz)) {
		d->cand_hits[ci]++;
		d->cand_pos[ci] = sync_pos;
		d->cand_errors[ci] = err;
		if (d->cand_hits[ci] >= confirm_hits(hit)) {
			d->mode = hit;
			d->sync_errors = err;
			d->last_sync_ms = now_ms;
			memset(d->cand_valid, 0, sizeof(d->cand_valid));
			if (hit == RT4D_VFO_MODE_M17 || hit == RT4D_VFO_MODE_YSF)
				d->cand_valid[ci] = true;
			memset(d->cand_hits, 0, sizeof(d->cand_hits));
			*events |= RT4D_VFO_EV_LOCK;
		}
	} else {
#if CONFIG_NXDN
		// The ten-symbol FSW also occurs approximately inside VCH. A
		// weaker off-grid hit before the next frame must not displace
		// an exact NXDN candidate. Keep all legal spacings above.
		if (hit == RT4D_VFO_MODE_NXDN && d->cand_valid[ci] && err &&
		    !d->cand_errors[ci] && sync_pos - d->cand_pos[ci] < RT4D_VFO_NXDN_SYNC_SPACING)
			return;
#endif
		d->cand_valid[ci] = true;
		d->cand_pos[ci] = sync_pos;
		d->cand_hits[ci] = 1u;
		d->cand_errors[ci] = err;
	}
}

uint32_t rt4d_vfo_detect_feed(rt4d_vfo_detect_t *d, const uint8_t *syms, uint16_t nsyms,
			      uint32_t now_ms, rt4d_vfo_event_t *ev)
{
	uint32_t events = 0;

	if (ev != NULL) {
		memset(ev, 0, sizeof(*ev));
	}
	if (d == NULL || syms == NULL) {
		return 0u;
	}
	for (uint16_t i = 0; i < nsyms; i++) {
		uint8_t s = sym_get(syms, i);
		// Each matcher masks its own width. Keep all 32 dibits for
		// header identifiers that straddle a sample block boundary.
		d->reg = (d->reg << 2) | s;
		// 2-level hard decision from the same 4FSK symbol: the dibit MSB is the sign (-1/+1).
		// Bit 1 is positive deviation (M17/YSF/C4FM use 0=positive, 1=negative; only polarity is
		// ambiguous, and dstar_signature checks both).
		uint8_t gbit = (uint8_t)(((s >> 1) & 1u) ^ 1u);
		d->gmsk_reg = (d->gmsk_reg << 1) | gbit;
		if (d->symbols < RT4D_VFO_DMR_SYNC_SYMS) {
			d->symbols++;
		}
		d->sym_pos++;
		if (d->symbols < RT4D_VFO_NXDN_SYNC_SYMS) {
			continue;
		}
		if (d->dmr_pending != 0u) {
			d->dmr_post_slot = (uint16_t)(((d->dmr_post_slot << 2) | s) & 0x3FFu);
			d->dmr_pending--;
			if (d->dmr_pending == 0u) {
				uint32_t cw = ((uint32_t)d->dmr_pre_slot << 10) | d->dmr_post_slot;
				uint8_t slot_data = 0;
				// Sign-inverted DMR maps a valid sync to another valid sync pattern but
				// flips alternating burst bits, so the slot-type Golay(20,8) word fails.
				if (dmrFecGolay2087Decode(cw, &slot_data) >= 0) {
					apply_hit(d, RT4D_VFO_MODE_DMR, d->dmr_pending_err,
						  d->dmr_sync_pos, now_ms, &events);
				}
			}
			continue;
		}
		if (d->rate_hz == 4800u) {
			if (d->mode == RT4D_VFO_MODE_DSTAR) {
				if (dstar_resync_match(d->gmsk_reg)) {
					unsigned ci = (unsigned)(RT4D_VFO_MODE_DSTAR - 1u);
					if (!d->cand_valid[ci]) {
						d->cand_valid[ci] = true;
						d->cand_pos[ci] = d->sym_pos;
					} else {
						uint32_t delta = d->sym_pos - d->cand_pos[ci];
						if (near_tol(delta, RT4D_VFO_DSTAR_RESYNC_BITS,
							     RT4D_VFO_DSTAR_RESYNC_TOL)) {
							d->last_sync_ms = now_ms;
							d->sync_errors = 0;
							events |= RT4D_VFO_EV_SYNC;
						}
						d->cand_pos[ci] = d->sym_pos;
					}
				}
				continue;
			}
			bool dstar_inv = false;
			if (d->mode == RT4D_VFO_MODE_NONE && mode_enabled(d, RT4D_VFO_MODE_DSTAR) &&
			    d->sym_pos >= 47u && dstar_signature(d->gmsk_reg, &dstar_inv)) {
				d->mode = RT4D_VFO_MODE_DSTAR;
				d->dstar_inverted = dstar_inv;
				d->sync_errors = 0;
				d->last_sync_ms = now_ms;
				memset(d->cand_valid, 0, sizeof(d->cand_valid));
				memset(d->cand_hits, 0, sizeof(d->cand_hits));
				events |= RT4D_VFO_EV_LOCK;
				continue;
			}
		}
		uint8_t hit = match_mode(d, d->reg);
		if (hit == RT4D_VFO_MODE_NONE) {
			continue;
		}
		uint8_t err = match_errors(d, d->reg, hit);
		if (hit == RT4D_VFO_MODE_DMR) {
			if (d->sym_pos < VFO_REG_BITS / 2u) {
				continue;	// need the pre-sync slot-type half in reg
			}
			d->dmr_pre_slot = (uint16_t)((d->reg >> 48) & 0x3FFu);
			d->dmr_post_slot = 0;
			d->dmr_pending = VFO_DMR_SLOT_POST_SYMS;
			d->dmr_pending_err = err;
			d->dmr_sync_pos = d->sym_pos;
			continue;
		}
		apply_hit(d, hit, err, d->sym_pos, now_ms, &events);
	}

	if (events != 0u && ev != NULL) {
		ev->events = events;
		ev->mode = d->mode;
		ev->sync_errors = d->sync_errors;
	}
	return events;
}

uint32_t rt4d_vfo_detect_tick(rt4d_vfo_detect_t *d, uint32_t now_ms, rt4d_vfo_event_t *ev)
{
	if (ev != NULL) {
		memset(ev, 0, sizeof(*ev));
	}
	if (d == NULL || d->mode == RT4D_VFO_MODE_NONE) {
		return 0u;
	}
	if (d->hold_ms == RT4D_VFO_HOLD_MS_INFINITE) {
		return 0u;
	}
	if ((uint32_t)(now_ms - d->last_sync_ms) < d->hold_ms) {
		return 0u;
	}
	uint8_t old = d->mode;
	memset(d, 0, offsetof(rt4d_vfo_detect_t, hold_ms));
	if (ev != NULL) {
		ev->events = RT4D_VFO_EV_REARM;
		ev->mode = old;
	}
	return RT4D_VFO_EV_REARM;
}

rt4d_vfo_mode_t rt4d_vfo_detect_mode(const rt4d_vfo_detect_t *d)
{
	return d == NULL ? RT4D_VFO_MODE_NONE : (rt4d_vfo_mode_t)d->mode;
}

bool rt4d_vfo_detect_locked(const rt4d_vfo_detect_t *d)
{
	return d != NULL && d->mode != RT4D_VFO_MODE_NONE;
}

bool rt4d_vfo_detect_dstar_inverted(const rt4d_vfo_detect_t *d)
{
	return d != NULL && d->mode == RT4D_VFO_MODE_DSTAR && d->dstar_inverted;
}
