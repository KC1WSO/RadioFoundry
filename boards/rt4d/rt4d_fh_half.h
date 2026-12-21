// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// RT-4D experimental long-range polite mode: dynamic half-channel negotiation (host-testable, no board calls).
//
// One link endpoint negotiates one of two 6.25 kHz halves inside a 12.5 kHz channel:
//   half A (RT4D_HALF_A, bit 0) = lower 6.25 kHz, half B (RT4D_HALF_B, bit 1) = upper 6.25 kHz.
//
// Clear masks: local_clear / remote_clear use bit 0 = half A clear, bit 1 = half B clear; a half is usable only
// when BOTH the local and remote masks mark it clear. A half marked busy is never claimed or kept:
//   - begin() picks the preferred half if clear, otherwise the other half if clear, otherwise enters BACKOFF
//     (or FAILED when max_retries is 0) and returns RT4D_HALF_NONE without transmitting.
//   - REQUESTING means the caller should transmit CLAIM/REQUEST for ep->half and wait for on_ack().
//   - on_ack() confirms occupancy and enters ACTIVE; poll() extends the lease at each refresh interval and
//     expires it to IDLE (EV_EXPIRED) when lease_until is reached without refresh.
//   - on_nack() (receiver busy) and a half that becomes busy in the clear masks abort the current claim/lease; the
//     endpoint switches to the other half if it is clear and a retry remains, else enters BACKOFF/FAILED.
//   - on_conflict() resolves duplicate claims deterministically: the lower node_id wins and keeps its state; the
//     loser switches to the other half if clear, else enters BACKOFF with seeded bounded jitter, or FAILED when
//     no retry remains. Equal node_ids cannot be ordered, so both endpoints treat the tie as a loss (yield).
//   - Retry limit: the initial acquisition is free; each switch to the other half or acquisition attempt made at a
//     backoff deadline consumes one of cfg.max_retries retries. ACK timeouts schedule a backoff first (the retry
//     is consumed when that deadline is serviced); conflict/NACK/busy losses switch immediately when the other
//     half is clear, otherwise they schedule a backoff. Exhaustion enters FAILED (terminal until begin() or
//     release()).
//   - Release: release() drops any pending claim, lease, backoff or FAILED state back to IDLE immediately.
//
// Backoff jitter is drawn from an xorshift32 seeded by mix32(seed ^ mix32(node_id ^ 0x5A5A5A5A)); mixing node_id
// means two endpoints with the same seed but different node_ids get different deadlines. The PRNG is schedule
// diversity only, not a security primitive. All deadline checks use wrap-safe signed millisecond differences.
// This is a local politeness convention only: it does not grant spectrum rights or interoperate with stock radios.
#ifndef RFOUNDRY_RT4D_FH_HALF_H
#define RFOUNDRY_RT4D_FH_HALF_H

#include <stdbool.h>
#include <stdint.h>

#define RT4D_HALF_A 0u		// lower 6.25 kHz half
#define RT4D_HALF_B 1u		// upper 6.25 kHz half
#define RT4D_HALF_COUNT 2u
#define RT4D_HALF_NONE 0xFFu

#define RT4D_HALF_CLEAR_A 0x01u		// bit 0: half A clear
#define RT4D_HALF_CLEAR_B 0x02u		// bit 1: half B clear
#define RT4D_HALF_CLEAR_BOTH 0x03u

// poll() event flags.
#define RT4D_HALF_EV_NONE 0x00u
#define RT4D_HALF_EV_CLAIM 0x01u	// a new claim is pending: state REQUESTING, transmit CLAIM for ep->half
#define RT4D_HALF_EV_REFRESH 0x02u	// active lease extended: send refresh
#define RT4D_HALF_EV_EXPIRED 0x04u	// active lease expired: state IDLE, half freed
#define RT4D_HALF_EV_BACKOFF 0x08u	// backoff wait scheduled/restarted: do not transmit
#define RT4D_HALF_EV_FAILED 0x10u	// retry limit exhausted: state FAILED

typedef enum {
	RT4D_HALF_STATE_IDLE = 0,	// no claim, lease or timer
	RT4D_HALF_STATE_REQUESTING = 1,	// CLAIM sent for ep->half; awaiting ACK until request_until
	RT4D_HALF_STATE_ACTIVE = 2,	// ACK-confirmed occupancy of ep->half until lease_until
	RT4D_HALF_STATE_BACKOFF = 3,	// waiting until backoff_until before the next retry attempt
	RT4D_HALF_STATE_FAILED = 4	// retry limit reached; terminal until begin() or release()
} rt4d_half_state_t;

typedef struct {
	uint32_t node_id;		// unique local node/link ID; lower ID wins a conflict, equal IDs yield
	uint32_t seed;			// shared/backoff PRNG seed
	uint32_t backoff_min_ms;	// seeded backoff delay is in [backoff_min_ms, backoff_max_ms]
	uint32_t backoff_max_ms;	// clamped up to backoff_min_ms if smaller
	uint32_t timeout_ms;		// ACK timeout for a pending claim (0 clamped to 1)
	uint32_t ttl_ms;		// active lease lifetime from ACK or refresh (0 clamped to 1)
	uint32_t refresh_ms;		// auto-refresh interval; 0 disables; clamped to [1, ttl_ms] when nonzero
	uint8_t preferred;		// RT4D_HALF_A or RT4D_HALF_B; anything else clamps to A
	uint8_t max_retries;		// retries allowed after the initial acquisition (0 = single try)
} rt4d_half_cfg_t;

typedef struct {
	rt4d_half_cfg_t cfg;		// normalized configuration
	uint8_t state;			// rt4d_half_state_t
	uint8_t half;			// chosen/active half (A/B) or RT4D_HALF_NONE
	uint8_t retries_used;		// retries consumed in the current acquisition (reset by begin/ACK)
	uint32_t rng;			// xorshift32 state for backoff jitter
	uint32_t request_until;		// REQUESTING: absolute ms ACK deadline
	uint32_t lease_until;		// ACTIVE: absolute ms lease expiry
	uint32_t last_refresh;		// ACTIVE: absolute ms of ACK/refresh that set lease_until
	uint32_t backoff_until;		// BACKOFF: absolute ms of the next retry attempt
} rt4d_half_t;

// Initialise an endpoint to IDLE and normalize cfg (clamps listed above; NULL cfg uses zero defaults).
void rt4d_half_init(rt4d_half_t *ep, const rt4d_half_cfg_t *cfg);

// Start a fresh acquisition at now_ms: resets state, deadlines, retry count and the backoff PRNG. Returns the
// half to CLAIM (state REQUESTING), or RT4D_HALF_NONE when neither half is clear in both masks (state BACKOFF with
// retries remaining, else FAILED immediately when max_retries is 0).
uint8_t rt4d_half_begin(rt4d_half_t *ep, uint32_t now_ms, uint8_t local_clear, uint8_t remote_clear);

// Advance timers/state at now_ms with the current clear masks; returns RT4D_HALF_EV_* flags.
//   REQUESTING: half no longer clear -> switch/backoff/fail (EV_CLAIM/EV_BACKOFF/EV_FAILED); else at
//               request_until -> BACKOFF (EV_BACKOFF) or FAILED (EV_FAILED) when no retry remains.
//   ACTIVE:     lease_until reached -> IDLE (EV_EXPIRED); else half no longer clear -> switch/backoff/fail;
//               else refresh due while clear -> extend lease (EV_REFRESH).
//   BACKOFF:    at backoff_until -> consume one retry and CLAIM a clear preferred/other half (EV_CLAIM), schedule
//               another backoff if both are busy (EV_BACKOFF), or FAIL when the retry limit is reached (EV_FAILED).
// IDLE and FAILED produce no events.
uint8_t rt4d_half_poll(rt4d_half_t *ep, uint32_t now_ms, uint8_t local_clear, uint8_t remote_clear);

// Accept an ACK for half while REQUESTING that half: enter ACTIVE until now_ms + ttl_ms and reset retries_used.
// Returns false for a stale, wrong-half or out-of-state ACK without changing state.
bool rt4d_half_on_ack(rt4d_half_t *ep, uint32_t now_ms, uint8_t half);

// Receiver busy/NACK for half: if it matches a pending claim or active lease, abort it and switch to the other
// half when that half is clear in both masks and a retry remains, else enter BACKOFF or FAILED. A NACK for the
// other (non-current) half is stale and ignored. Returns the resulting claimed/active half or RT4D_HALF_NONE.
uint8_t rt4d_half_on_nack(rt4d_half_t *ep, uint32_t now_ms, uint8_t half, uint8_t local_clear, uint8_t remote_clear);

// Duplicate-claim conflict against peer_id while REQUESTING or ACTIVE. Lower node_id wins and keeps its state;
// on a loss (including equal IDs) the loser switches to the other half if clear and a retry remains, else enters
// BACKOFF or FAILED. Returns the resulting claimed/active half or RT4D_HALF_NONE; no-op outside REQUESTING/ACTIVE.
uint8_t rt4d_half_on_conflict(rt4d_half_t *ep, uint32_t now_ms, uint32_t peer_id,
			      uint8_t local_clear, uint8_t remote_clear);

// True when the local node wins a conflict: strictly lower ID wins, equal IDs yield (false).
bool rt4d_half_conflict_wins(uint32_t local_id, uint32_t peer_id);

// Explicitly drop any state to IDLE and clear all deadlines/counters. Returns false when already IDLE (or NULL).
bool rt4d_half_release(rt4d_half_t *ep);

// Draw the next seeded backoff delay in [backoff_min_ms, backoff_max_ms] and advance the PRNG. When the range is
// degenerate (min == max) returns that value without advancing the PRNG.
uint32_t rt4d_half_next_backoff(rt4d_half_t *ep);

#endif
