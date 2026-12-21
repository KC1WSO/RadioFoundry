// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// RT-4D on-chip P25 Phase 2 diagnostic receiver (p25p2_diag.h): proof that sim mode 6's generated D1 07 call
// travels the real baseband parser -> sample queue -> air_softmodem -> framer -> p25p2_rx path on the radio.
#include "config.h"
#include "p25p2_diag.h"

#include <stddef.h>

#if defined(RT4D_K1_UPDATE) && CONFIG_AIR && CONFIG_P25_PHASE2 && CONFIG_P25_TRUNK

#include <string.h>

#include "air_rt4d.h"
#include "air/air_session.h"
#include "p25/p25p2_rx.h"
#include "sim_p25p2.h"

static air_session_t d_session;
static p25p2_rx_t d_rx;
static uint8_t d_frame[(P25P2_BURST_SYMS + 3u) / 4u];
static bool d_open;
static volatile bool d_active;
static volatile uint8_t d_why = P25P2_WHY_NO_SIGNAL;
static volatile uint8_t d_end_why;
static volatile uint16_t d_msgs, d_ends;
static volatile bool d_have_call, d_group;
static volatile uint32_t d_src, d_dst;

static void diag_start(const p25p2_call_t *c, void *ctx)
{
	(void)ctx;
	if (c->have_src) {
		d_src = c->src;
	}
	if (c->have_dst) {
		d_dst = c->dst;
		d_group = c->group;
	}
	d_have_call = true;
	d_active = true;
}

static void diag_update(const p25p2_call_t *c, void *ctx)
{
	diag_start(c, ctx);
}

static void diag_voice(const uint8_t frame[P25P2_VOICE_BYTES], uint8_t errs, void *ctx)
{
	(void)frame;
	(void)errs;
	(void)ctx;
}

static void diag_end(p25p2_why_t why, void *ctx)
{
	(void)ctx;
	d_ends++;
	d_end_why = (uint8_t)why;
	d_active = false;
}

static void diag_why(p25p2_why_t why, void *ctx)
{
	(void)ctx;
	d_why = (uint8_t)why;
}

static void diag_msg(const uint8_t *m, uint8_t len, void *ctx)
{
	(void)m;
	(void)len;
	(void)ctx;
	d_msgs++;
}

static const p25p2_sink_t diag_sink = { diag_start, diag_update, diag_voice, diag_end, diag_why, diag_msg };
static const air_session_ops_t diag_ops = { NULL, NULL };	// receive only

bool rt4d_p25p2_diag_start(void)
{
	p25p2_sys_t sys = { SIM_P25P2_SEED_WACN, SIM_P25P2_SEED_SYSID, SIM_P25P2_SEED_NAC };

	if (d_open) {
		return true;
	}
	d_active = false;
	d_why = P25P2_WHY_NO_SIGNAL;
	d_end_why = P25P2_WHY_NONE;
	d_msgs = d_ends = 0u;
	d_have_call = d_group = false;
	d_src = d_dst = 0u;
	memset(&d_session, 0, sizeof d_session);
	memset(&d_rx, 0, sizeof d_rx);
	p25p2_rx_init(&d_rx, &diag_sink, NULL);
	p25p2_rx_open(&d_rx, 0u, &sys);
	if (!air_session_open(&d_session, &rt4d_air, &p25p2_air_mode, &d_rx, d_frame, NULL, P25P2_BURST_SYMS,
			      &diag_ops, NULL)) {
		p25p2_rx_close(&d_rx);
		return false;
	}
	d_open = true;
	return true;
}

void rt4d_p25p2_diag_stop(void)
{
	if (!d_open) {
		return;
	}
	air_session_close(&d_session);
	p25p2_rx_close(&d_rx);
	d_open = false;
	d_active = false;
}

void rt4d_p25p2_diag_get(rt4d_p25p2_diag_stats_t *out)
{
	if (out == NULL) {
		return;
	}
	memset(out, 0, sizeof *out);
	out->open = d_open;
	out->active = d_active;
	out->bursts = d_rx.stats.bursts;
	out->isch = d_rx.stats.isch;
	out->pdus = d_rx.stats.pdus;
	out->rs_fail = d_rx.stats.rs_fail;
	out->crc_fail = d_rx.stats.crc_fail;
	out->duid_bad = d_rx.stats.duid_bad;
	out->ess = d_rx.stats.ess;
	out->ess_fail = d_rx.stats.ess_fail;
	out->seeds = d_rx.stats.seeds;
	out->calls = d_rx.stats.calls;
	out->voice = d_rx.stats.voice;
	out->voice_bad = d_rx.stats.voice_bad;
	out->voice_bits = d_rx.stats.voice_bits;
	out->msgs = d_msgs;
	out->ends = d_ends;
	out->why = d_open ? d_why : d_rx.why;
	out->end_why = d_end_why;
	out->have_call = d_have_call;
	out->group = d_group;
	out->src = d_src;
	out->dst = d_dst;
}

#else

bool rt4d_p25p2_diag_start(void) { return false; }
void rt4d_p25p2_diag_stop(void) {}
void rt4d_p25p2_diag_get(rt4d_p25p2_diag_stats_t *out)
{
	if (out != NULL) {
		out->open = out->active = false;
	}
}

#endif
