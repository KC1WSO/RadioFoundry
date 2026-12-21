// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// RT-4D normal DMR receive trigger-to-audio route state. See dmr_rx_route.h.
#include "dmr_rx_route.h"

#include <string.h>

static void note_stale(rt4d_dmr_rx_route_t *r)
{
	if (r->stale_reports < 255u) {
		r->stale_reports++;
	}
}

static rt4d_dmr_rx_route_action_t action_from_state(const rt4d_dmr_rx_route_t *r)
{
	rt4d_dmr_rx_route_action_t a;
	memset(&a, 0, sizeof(a));
	if (r != NULL) {
		a.digital_route = r->digital_route;
		a.speaker_hold = r->speaker_hold;
		a.call_active = r->call_active;
	}
	return a;
}

static bool identity_same(const rt4d_dmr_rx_route_t *r, const rt4d_bb_monitor_t *report)
{
	return r->call_type == report->call_type && r->rxcc == report->rxcc &&
	       r->dest == report->dest && r->src == report->src;
}

static bool identity_same_vals(uint8_t call_type, uint8_t rxcc, uint32_t dest, uint32_t src,
			       const rt4d_bb_monitor_t *report)
{
	return call_type == report->call_type && rxcc == report->rxcc &&
	       dest == report->dest && src == report->src;
}

static bool is_retired(const rt4d_dmr_rx_route_t *r, const rt4d_bb_monitor_t *report)
{
	for (uint8_t i = 0u; i < r->retired_count && i < RT4D_DMR_RX_RETIRED_MAX; i++) {
		if (identity_same_vals(r->retired_call_type[i], r->retired_rxcc[i],
				       r->retired_dest[i], r->retired_src[i], report)) {
			return true;
		}
	}
	return false;
}

static void remember_retired(rt4d_dmr_rx_route_t *r, uint8_t call_type, uint8_t rxcc,
			     uint32_t dest, uint32_t src)
{
	rt4d_bb_monitor_t tmp = { .call_type = call_type, .rxcc = rxcc, .dest = dest, .src = src };
	if (is_retired(r, &tmp)) {
		return;
	}
	uint8_t idx;
	if (r->retired_count < RT4D_DMR_RX_RETIRED_MAX) {
		idx = r->retired_count++;
	} else {
		for (uint8_t i = 1u; i < RT4D_DMR_RX_RETIRED_MAX; i++) {
			r->retired_call_type[i - 1u] = r->retired_call_type[i];
			r->retired_rxcc[i - 1u] = r->retired_rxcc[i];
			r->retired_dest[i - 1u] = r->retired_dest[i];
			r->retired_src[i - 1u] = r->retired_src[i];
		}
		idx = (uint8_t)(RT4D_DMR_RX_RETIRED_MAX - 1u);
	}
	r->retired_call_type[idx] = call_type;
	r->retired_rxcc[idx] = rxcc;
	r->retired_dest[idx] = dest;
	r->retired_src[idx] = src;
}

static void retire_current(rt4d_dmr_rx_route_t *r)
{
	if (r->call_active) {
		remember_retired(r, r->call_type, r->rxcc, r->dest, r->src);
	}
}

static void clear_route(rt4d_dmr_rx_route_t *r)
{
	retire_current(r);
	r->active = false;
	r->monitor_on = false;
	r->call_active = false;
	r->digital_route = false;
	r->speaker_hold = false;
}

static bool pending_first_report_expired(const rt4d_dmr_rx_route_t *r, uint32_t now_ms)
{
	return r != NULL && r->active && r->monitor_on && !r->call_active && r->reports == 0u &&
	       (uint32_t)(now_ms - r->last_report_ms) >= RT4D_DMR_RX_PENDING_TIMEOUT_MS;
}

static rt4d_dmr_rx_route_action_t expire_pending_first_report(rt4d_dmr_rx_route_t *r)
{
	clear_route(r);
	r->timeouts++;
	rt4d_dmr_rx_route_action_t a = action_from_state(r);
	a.timed_out = true;
	return a;
}

rt4d_dmr_rx_route_action_t rt4d_dmr_rx_route_reset(rt4d_dmr_rx_route_t *r)
{
	rt4d_dmr_rx_route_action_t a = action_from_state(r);
	if (r != NULL) {
		memset(r, 0, sizeof(*r));
	}
	return a;
}

void rt4d_dmr_rx_route_init(rt4d_dmr_rx_route_t *r)
{
	// Unlike reset(), init must not read a possibly uninitialized struct before clearing it.
	if (r != NULL) {
		memset(r, 0, sizeof(*r));
	}
}

rt4d_dmr_rx_route_action_t rt4d_dmr_rx_route_enter(rt4d_dmr_rx_route_t *r, uint32_t now_ms)
{
	rt4d_dmr_rx_route_action_t a;
	memset(&a, 0, sizeof(a));
	if (r == NULL) {
		return a;
	}
	/* Fresh route session resets call/report/fault counters, but keeps the bounded retired-call
	 * identity history so late/duplicate reports from prior call(s) cannot open or hijack a new route.
	 * If a call is still open on a repeated enter, retire it first so its late reports are stale too. */
	retire_current(r);
	uint8_t retired_count = r->retired_count;
	uint8_t rct[RT4D_DMR_RX_RETIRED_MAX], rcc[RT4D_DMR_RX_RETIRED_MAX];
	uint32_t rd[RT4D_DMR_RX_RETIRED_MAX], rs[RT4D_DMR_RX_RETIRED_MAX];
	if (retired_count > RT4D_DMR_RX_RETIRED_MAX) {
		retired_count = RT4D_DMR_RX_RETIRED_MAX;
	}
	for (uint8_t i = 0u; i < retired_count; i++) {
		rct[i] = r->retired_call_type[i];
		rcc[i] = r->retired_rxcc[i];
		rd[i] = r->retired_dest[i];
		rs[i] = r->retired_src[i];
	}
	memset(r, 0, sizeof(*r));
	r->retired_count = retired_count;
	for (uint8_t i = 0u; i < retired_count; i++) {
		r->retired_call_type[i] = rct[i];
		r->retired_rxcc[i] = rcc[i];
		r->retired_dest[i] = rd[i];
		r->retired_src[i] = rs[i];
	}
	r->active = true;
	r->monitor_on = true;
	r->digital_route = true;
	r->speaker_hold = true;
	r->last_report_ms = now_ms;
	a.digital_route = true;
	a.speaker_hold = true;
	return a;
}

rt4d_dmr_rx_route_action_t rt4d_dmr_rx_route_report(rt4d_dmr_rx_route_t *r,
						    const rt4d_bb_monitor_t *report, uint32_t now_ms)
{
	rt4d_dmr_rx_route_action_t a = action_from_state(r);
	if (r == NULL) {
		return a;
	}
	if (report == NULL) {
		return a;
	}
	if (!r->active || !r->monitor_on) {
		/* A late/duplicate report while inactive (after leave/timeout/abort or before enter) is ignored. */
		note_stale(r);
		return a;
	}
	if (pending_first_report_expired(r, now_ms)) {
		/* Report at/after 1500 ms boundary must not rescue a pending route even when drained before tick. */
		return expire_pending_first_report(r);
	}
	bool same = r->call_active && identity_same(r, report);
	if (!same && is_retired(r, report)) {
		/* A late report from a closed/superseded call must not hijack or refresh the current route. */
		note_stale(r);
		return a;
	}
	if (!same && r->call_active) {
		retire_current(r);
	}
	r->reports++;
	r->call_active = true;
	r->call_type = report->call_type;
	r->rxcc = report->rxcc;
	r->dest = report->dest;
	r->src = report->src;
	r->last_report_ms = now_ms;
	if (!same) {
		r->calls++;
	}
	a = action_from_state(r);
	a.call_started = !same;
	a.activity = true;
	return a;
}

rt4d_dmr_rx_route_action_t rt4d_dmr_rx_route_tick(rt4d_dmr_rx_route_t *r, uint32_t now_ms)
{
	rt4d_dmr_rx_route_action_t a;
	memset(&a, 0, sizeof(a));
	if (r == NULL || !r->active || !r->monitor_on) {
		return action_from_state(r);
	}
	// A valid report or active call never times out from report silence; only a route still waiting
	// for its first report is failed/recovered to avoid an indefinitely held speaker/audio route.
	if (r->call_active || r->reports != 0u) {
		return action_from_state(r);
	}
	if ((uint32_t)(now_ms - r->last_report_ms) < RT4D_DMR_RX_PENDING_TIMEOUT_MS) {
		return action_from_state(r);
	}
	a = expire_pending_first_report(r);
	return a;
}

rt4d_dmr_rx_route_action_t rt4d_dmr_rx_route_abort(rt4d_dmr_rx_route_t *r)
{
	rt4d_dmr_rx_route_action_t a;
	memset(&a, 0, sizeof(a));
	if (r == NULL) {
		return a;
	}
	bool was_active = r->active;
	clear_route(r);
	if (was_active) {
		r->aborts++;
	}
	a = action_from_state(r);
	a.aborted = was_active;
	return a;
}

rt4d_dmr_rx_route_action_t rt4d_dmr_rx_route_leave(rt4d_dmr_rx_route_t *r)
{
	rt4d_dmr_rx_route_action_t a;
	memset(&a, 0, sizeof(a));
	if (r == NULL) {
		return a;
	}
	clear_route(r);
	return a;
}

bool rt4d_dmr_rx_route_digital(const rt4d_dmr_rx_route_t *r)
{
	return r != NULL && r->active && r->digital_route;
}

bool rt4d_dmr_rx_route_speaker_hold(const rt4d_dmr_rx_route_t *r)
{
	return r != NULL && r->active && r->speaker_hold;
}

bool rt4d_dmr_rx_route_active(const rt4d_dmr_rx_route_t *r)
{
	return r != NULL && r->active;
}

bool rt4d_dmr_rx_route_busy(const rt4d_dmr_rx_route_t *r)
{
	return r != NULL && r->active;
}

rt4d_dmr_rx_route_pins_t rt4d_dmr_rx_route_pins(const rt4d_dmr_rx_route_t *r)
{
	rt4d_dmr_rx_route_pins_t p;
	memset(&p, 0, sizeof(p));
	if (r != NULL) {
		p.pb10_digital_af = rt4d_dmr_rx_route_digital(r);
		p.pf8_mic_select = false;	// entry only, native playback selects modem audio
		p.pa2_unmute_hold = rt4d_dmr_rx_route_speaker_hold(r);
	}
	return p;
}
