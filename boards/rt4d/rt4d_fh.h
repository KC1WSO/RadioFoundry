// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// RT-4D experimental narrow-NXDN FH schedule (design prototype, host-testable, no board calls).
//
// The hop set is two contiguous 25 kHz blocks, each holding four NXDN48 6.25 kHz slots (8 slots total across
// 50 kHz). Level 1 is the active block; level 2 is a procedural permutation of its four slots for each cycle.
// The permutation is a deterministic Fisher-Yates shuffle driven by a small PRNG seeded from
// (shared seed, block, cycle), so both ends compute the same order without a table. A block switch is requested
// for the next cycle and only takes effect at a cycle boundary after an ACK; an unacknowledged request expires at
// that boundary (the radio stays on the current block).
//
// This is a schedule prototype only: it does not sense, transmit, or validate regulatory channel use.
#ifndef RFOUNDRY_RT4D_FH_H
#define RFOUNDRY_RT4D_FH_H

#include <stdbool.h>
#include <stdint.h>

#define RT4D_FH_SLOTS_PER_BLOCK 4u
#define RT4D_FH_BLOCKS 2u
#define RT4D_FH_SLOTS (RT4D_FH_SLOTS_PER_BLOCK * RT4D_FH_BLOCKS)	// 8 slots = 50 kHz
#define RT4D_FH_SLOT_SPACING_HZ 6250u
#define RT4D_FH_BLOCK_SPACING_HZ (RT4D_FH_SLOTS_PER_BLOCK * RT4D_FH_SLOT_SPACING_HZ)	// 25 kHz
#define RT4D_FH_PENDING_NONE 0xFFu

// Advance flags returned by rt4d_fh_advance().
#define RT4D_FH_ADV_CYCLE 0x01u		// hop wrapped: a new 4-slot cycle began
#define RT4D_FH_ADV_SWITCHED 0x02u	// the ACK'd pending block switch took effect at this boundary

typedef struct {
	uint32_t first_hz;		// centre of global slot 0 (lowest 6.25 kHz slot)
	uint32_t seed;			// shared schedule seed
	uint8_t block;			// active block, 0 or 1
	uint32_t cycle;			// current schedule cycle counter
	uint8_t hop;			// position in the current 4-hop cycle, 0..3
	uint8_t order[RT4D_FH_SLOTS_PER_BLOCK];	// procedural permutation of slots inside block
	uint8_t pending_block;		// RT4D_FH_PENDING_NONE or requested block
	uint32_t pending_cycle;		// cycle boundary at which the request must switch
	bool pending_acked;		// SWITCH_ACK received before the boundary
} rt4d_fh_t;

// Procedural permutation of one block's four slots for (seed, block, cycle). out holds slot indexes 0..3.
void rt4d_fh_permutation(uint32_t seed, uint8_t block, uint32_t cycle,
			 uint8_t out[RT4D_FH_SLOTS_PER_BLOCK]);

// Reset to cycle 0, hop 0 on the given block (0 or 1; anything else is clamped to 0) and derive its order.
void rt4d_fh_start(rt4d_fh_t *fh, uint32_t first_hz, uint32_t seed, uint8_t block);

// Centre frequency of slot_in_block (0..3) in block (0..1), using the 6.25 kHz raster.
uint32_t rt4d_fh_slot_hz(const rt4d_fh_t *fh, uint8_t block, uint8_t slot_in_block);

// Centre frequency of the current dwell (active block, current hop in the cycle's order).
uint32_t rt4d_fh_current_hz(const rt4d_fh_t *fh);

// Advance to the next hop. On wrapping the 4-hop cycle, increments cycle, recomputes the order, and applies an
// ACK'd pending block switch (or expires an unacknowledged request). Returns RT4D_FH_ADV_* flags (0 on a plain hop).
uint8_t rt4d_fh_advance(rt4d_fh_t *fh);

// Request a switch to block (0/1) at the next cycle boundary. Fails for an invalid block, the active block, or when
// a request is already pending. The request starts unacknowledged.
bool rt4d_fh_request_block(rt4d_fh_t *fh, uint8_t block);

// Confirm the pending block request (SWITCH_ACK). Returns false when nothing is pending.
bool rt4d_fh_ack_block(rt4d_fh_t *fh);

// Deny/drop the pending block request; the current block continues.
bool rt4d_fh_cancel_block(rt4d_fh_t *fh);

#endif
