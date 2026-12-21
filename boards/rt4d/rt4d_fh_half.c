// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// RT-4D experimental long-range polite mode: dynamic half-channel negotiation (rt4d_fh_half.h).
#include "rt4d_fh_half.h"

#include <string.h>

// Small deterministic mixer and xorshift32: backoff jitter only (not a security primitive).
static uint32_t mix32(uint32_t x)
{
	x += 0x9E3779B9u;
	x = (x ^ (x >> 16)) * 0x85EBCA6Bu;
	x = (x ^ (x >> 13)) * 0xC2B2AE35u;
	return x ^ (x >> 16);
}

static uint32_t xorshift32(uint32_t *state)
{
	uint32_t x = *state;
	x ^= x << 13;
	x ^= x >> 17;
	x ^= x << 5;
	*state = x;
	return x;
}

static uint32_t base_rng(uint32_t seed, uint32_t node_id)
{
	uint32_t st = mix32(seed ^ mix32(node_id ^ 0x5A5A5A5Au));
	return st != 0u ? st : 0x6D2B79F5u;
}

// Wrap-safe "deadline reached" check for absolute millisecond timestamps.
static bool reached(uint32_t now_ms, uint32_t deadline_ms)
{
	return (int32_t)(now_ms - deadline_ms) >= 0;
}

static uint8_t select_half(const rt4d_half_t *ep, uint8_t clear_mask)
{
	uint8_t pref = ep->cfg.preferred == RT4D_HALF_B ? RT4D_HALF_B : RT4D_HALF_A;
	uint8_t other = (uint8_t)(pref ^ 1u);
	if ((clear_mask & (uint8_t)(1u << pref)) != 0u) {
		return pref;
	}
	if ((clear_mask & (uint8_t)(1u << other)) != 0u) {
		return other;
	}
	return RT4D_HALF_NONE;
}

static void fail_endpoint(rt4d_half_t *ep)
{
	ep->state = RT4D_HALF_STATE_FAILED;
	ep->half = RT4D_HALF_NONE;
	ep->request_until = 0u;
	ep->lease_until = 0u;
	ep->last_refresh = 0u;
	ep->backoff_until = 0u;
}

static void start_backoff(rt4d_half_t *ep, uint32_t now_ms)
{
	ep->state = RT4D_HALF_STATE_BACKOFF;
	ep->half = RT4D_HALF_NONE;
	ep->request_until = 0u;
	ep->lease_until = 0u;
	ep->last_refresh = 0u;
	ep->backoff_until = now_ms + rt4d_half_next_backoff(ep);
}

// Abort the current claimed/active half (busy, NACK or lost conflict): switch to the other half when it is clear
// in both masks and a retry remains, else enter BACKOFF or FAILED. Sets *ev_out to the resulting poll event.
static uint8_t lose_current(rt4d_half_t *ep, uint32_t now_ms, uint8_t local_clear, uint8_t remote_clear,
			    uint8_t *ev_out)
{
	uint8_t eff = (uint8_t)(local_clear & remote_clear & RT4D_HALF_CLEAR_BOTH);
	uint8_t other = (uint8_t)(ep->half ^ 1u);

	ep->request_until = 0u;
	ep->lease_until = 0u;
	ep->last_refresh = 0u;

	if (ep->retries_used >= ep->cfg.max_retries) {
		fail_endpoint(ep);
		*ev_out = RT4D_HALF_EV_FAILED;
		return RT4D_HALF_NONE;
	}
	if (ep->half < RT4D_HALF_COUNT && (eff & (uint8_t)(1u << other)) != 0u) {
		ep->retries_used++;
		ep->state = RT4D_HALF_STATE_REQUESTING;
		ep->half = other;
		ep->backoff_until = 0u;
		ep->request_until = now_ms + ep->cfg.timeout_ms;
		*ev_out = RT4D_HALF_EV_CLAIM;
		return other;
	}
	start_backoff(ep, now_ms);
	*ev_out = RT4D_HALF_EV_BACKOFF;
	return RT4D_HALF_NONE;
}

void rt4d_half_init(rt4d_half_t *ep, const rt4d_half_cfg_t *cfg)
{
	if (ep == NULL) {
		return;
	}
	memset(ep, 0, sizeof(*ep));
	if (cfg != NULL) {
		ep->cfg = *cfg;
	}
	if (ep->cfg.preferred != RT4D_HALF_B) {
		ep->cfg.preferred = RT4D_HALF_A;
	}
	if (ep->cfg.timeout_ms == 0u) {
		ep->cfg.timeout_ms = 1u;
	}
	if (ep->cfg.ttl_ms == 0u) {
		ep->cfg.ttl_ms = 1u;
	}
	if (ep->cfg.refresh_ms != 0u && ep->cfg.refresh_ms > ep->cfg.ttl_ms) {
		ep->cfg.refresh_ms = ep->cfg.ttl_ms;
	}
	if (ep->cfg.backoff_max_ms < ep->cfg.backoff_min_ms) {
		ep->cfg.backoff_max_ms = ep->cfg.backoff_min_ms;
	}
	ep->state = RT4D_HALF_STATE_IDLE;
	ep->half = RT4D_HALF_NONE;
	ep->retries_used = 0u;
	ep->rng = base_rng(ep->cfg.seed, ep->cfg.node_id);
}

uint8_t rt4d_half_begin(rt4d_half_t *ep, uint32_t now_ms, uint8_t local_clear, uint8_t remote_clear)
{
	if (ep == NULL) {
		return RT4D_HALF_NONE;
	}
	ep->state = RT4D_HALF_STATE_IDLE;
	ep->half = RT4D_HALF_NONE;
	ep->retries_used = 0u;
	ep->request_until = 0u;
	ep->lease_until = 0u;
	ep->last_refresh = 0u;
	ep->backoff_until = 0u;
	ep->rng = base_rng(ep->cfg.seed, ep->cfg.node_id);

	uint8_t eff = (uint8_t)(local_clear & remote_clear & RT4D_HALF_CLEAR_BOTH);
	uint8_t cand = select_half(ep, eff);
	if (cand != RT4D_HALF_NONE) {
		ep->state = RT4D_HALF_STATE_REQUESTING;
		ep->half = cand;
		ep->request_until = now_ms + ep->cfg.timeout_ms;
		return cand;
	}
	if (ep->cfg.max_retries == 0u) {
		fail_endpoint(ep);
		return RT4D_HALF_NONE;
	}
	start_backoff(ep, now_ms);
	return RT4D_HALF_NONE;
}

uint8_t rt4d_half_poll(rt4d_half_t *ep, uint32_t now_ms, uint8_t local_clear, uint8_t remote_clear)
{
	if (ep == NULL) {
		return RT4D_HALF_EV_NONE;
	}
	uint8_t eff = (uint8_t)(local_clear & remote_clear & RT4D_HALF_CLEAR_BOTH);
	uint8_t ev = RT4D_HALF_EV_NONE;

	switch (ep->state) {
	case RT4D_HALF_STATE_REQUESTING:
		if (ep->half >= RT4D_HALF_COUNT) {
			fail_endpoint(ep);
			return RT4D_HALF_EV_FAILED;
		}
		if ((eff & (uint8_t)(1u << ep->half)) == 0u) {
			lose_current(ep, now_ms, local_clear, remote_clear, &ev);
			return ev;
		}
		if (reached(now_ms, ep->request_until)) {
			if (ep->retries_used >= ep->cfg.max_retries) {
				fail_endpoint(ep);
				return RT4D_HALF_EV_FAILED;
			}
			start_backoff(ep, now_ms);
			return RT4D_HALF_EV_BACKOFF;
		}
		return RT4D_HALF_EV_NONE;

	case RT4D_HALF_STATE_ACTIVE:
		if (reached(now_ms, ep->lease_until)) {
			ep->state = RT4D_HALF_STATE_IDLE;
			ep->half = RT4D_HALF_NONE;
			ep->request_until = 0u;
			ep->lease_until = 0u;
			ep->last_refresh = 0u;
			ep->backoff_until = 0u;
			return RT4D_HALF_EV_EXPIRED;
		}
		if (ep->half >= RT4D_HALF_COUNT || (eff & (uint8_t)(1u << ep->half)) == 0u) {
			lose_current(ep, now_ms, local_clear, remote_clear, &ev);
			return ev;
		}
		if (ep->cfg.refresh_ms != 0u && reached(now_ms, ep->last_refresh + ep->cfg.refresh_ms)) {
			ep->last_refresh = now_ms;
			ep->lease_until = now_ms + ep->cfg.ttl_ms;
			return RT4D_HALF_EV_REFRESH;
		}
		return RT4D_HALF_EV_NONE;

	case RT4D_HALF_STATE_BACKOFF:
		if (!reached(now_ms, ep->backoff_until)) {
			return RT4D_HALF_EV_NONE;
		}
		if (ep->retries_used >= ep->cfg.max_retries) {
			fail_endpoint(ep);
			return RT4D_HALF_EV_FAILED;
		}
		ep->retries_used++;
		uint8_t cand = select_half(ep, eff);
		if (cand != RT4D_HALF_NONE) {
			ep->state = RT4D_HALF_STATE_REQUESTING;
			ep->half = cand;
			ep->backoff_until = 0u;
			ep->request_until = now_ms + ep->cfg.timeout_ms;
			return RT4D_HALF_EV_CLAIM;
		}
		if (ep->retries_used >= ep->cfg.max_retries) {
			fail_endpoint(ep);
			return RT4D_HALF_EV_FAILED;
		}
		start_backoff(ep, now_ms);
		return RT4D_HALF_EV_BACKOFF;

	default:
		return RT4D_HALF_EV_NONE;
	}
}

bool rt4d_half_on_ack(rt4d_half_t *ep, uint32_t now_ms, uint8_t half)
{
	if (ep == NULL || ep->state != RT4D_HALF_STATE_REQUESTING || half != ep->half) {
		return false;
	}
	ep->state = RT4D_HALF_STATE_ACTIVE;
	ep->request_until = 0u;
	ep->backoff_until = 0u;
	ep->last_refresh = now_ms;
	ep->lease_until = now_ms + ep->cfg.ttl_ms;
	ep->retries_used = 0u;
	return true;
}

uint8_t rt4d_half_on_nack(rt4d_half_t *ep, uint32_t now_ms, uint8_t half,
			  uint8_t local_clear, uint8_t remote_clear)
{
	if (ep == NULL) {
		return RT4D_HALF_NONE;
	}
	if (ep->state != RT4D_HALF_STATE_REQUESTING && ep->state != RT4D_HALF_STATE_ACTIVE) {
		return RT4D_HALF_NONE;
	}
	if (half != ep->half) {
		return ep->half;	// stale NACK for a half this endpoint is no longer claiming
	}
	uint8_t ev = RT4D_HALF_EV_NONE;
	return lose_current(ep, now_ms, local_clear, remote_clear, &ev);
}

bool rt4d_half_conflict_wins(uint32_t local_id, uint32_t peer_id)
{
	return local_id < peer_id;
}

uint8_t rt4d_half_on_conflict(rt4d_half_t *ep, uint32_t now_ms, uint32_t peer_id,
			      uint8_t local_clear, uint8_t remote_clear)
{
	if (ep == NULL) {
		return RT4D_HALF_NONE;
	}
	if (ep->state != RT4D_HALF_STATE_REQUESTING && ep->state != RT4D_HALF_STATE_ACTIVE) {
		return RT4D_HALF_NONE;
	}
	if (rt4d_half_conflict_wins(ep->cfg.node_id, peer_id)) {
		return ep->half;
	}
	uint8_t ev = RT4D_HALF_EV_NONE;
	return lose_current(ep, now_ms, local_clear, remote_clear, &ev);
}

bool rt4d_half_release(rt4d_half_t *ep)
{
	if (ep == NULL || ep->state == RT4D_HALF_STATE_IDLE) {
		return false;
	}
	ep->state = RT4D_HALF_STATE_IDLE;
	ep->half = RT4D_HALF_NONE;
	ep->retries_used = 0u;
	ep->request_until = 0u;
	ep->lease_until = 0u;
	ep->last_refresh = 0u;
	ep->backoff_until = 0u;
	return true;
}

uint32_t rt4d_half_next_backoff(rt4d_half_t *ep)
{
	if (ep == NULL) {
		return 0u;
	}
	uint32_t lo = ep->cfg.backoff_min_ms;
	uint32_t hi = ep->cfg.backoff_max_ms;
	if (hi < lo) {
		hi = lo;
	}
	uint32_t span = hi - lo;
	if (span == 0u) {
		return lo;
	}
	uint32_t r = xorshift32(&ep->rng);
	return lo + (uint32_t)(((uint64_t)r * ((uint64_t)span + 1u)) >> 32);
}
