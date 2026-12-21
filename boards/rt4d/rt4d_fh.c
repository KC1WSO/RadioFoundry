// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// RT-4D experimental narrow-NXDN FH schedule (rt4d_fh.h).
#include "rt4d_fh.h"

#include <string.h>

// Small deterministic mixer and xorshift32: schedule diversity only (not a security primitive).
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

void rt4d_fh_permutation(uint32_t seed, uint8_t block, uint32_t cycle,
			 uint8_t out[RT4D_FH_SLOTS_PER_BLOCK])
{
	uint8_t tmp[RT4D_FH_SLOTS_PER_BLOCK];
	for (uint8_t i = 0; i < RT4D_FH_SLOTS_PER_BLOCK; i++) {
		tmp[i] = i;
	}
	uint32_t st = mix32(seed ^ mix32(((uint32_t)block << 24) ^ cycle ^ 0xA5A5A5A5u));
	if (st == 0u) {
		st = 0x6D2B79F5u;
	}
	for (uint8_t i = (uint8_t)(RT4D_FH_SLOTS_PER_BLOCK - 1u); i > 0u; i--) {
		uint8_t j = (uint8_t)(xorshift32(&st) % (uint32_t)(i + 1u));
		uint8_t t = tmp[i];
		tmp[i] = tmp[j];
		tmp[j] = t;
	}
	memcpy(out, tmp, sizeof(tmp));
}

static void load_cycle(rt4d_fh_t *fh)
{
	rt4d_fh_permutation(fh->seed, fh->block, fh->cycle, fh->order);
}

void rt4d_fh_start(rt4d_fh_t *fh, uint32_t first_hz, uint32_t seed, uint8_t block)
{
	memset(fh, 0, sizeof(*fh));
	fh->first_hz = first_hz;
	fh->seed = seed;
	fh->block = block < RT4D_FH_BLOCKS ? block : 0u;
	fh->pending_block = RT4D_FH_PENDING_NONE;
	load_cycle(fh);
}

uint32_t rt4d_fh_slot_hz(const rt4d_fh_t *fh, uint8_t block, uint8_t slot_in_block)
{
	uint32_t global = (uint32_t)block * RT4D_FH_SLOTS_PER_BLOCK + slot_in_block;
	return fh->first_hz + global * RT4D_FH_SLOT_SPACING_HZ;
}

uint32_t rt4d_fh_current_hz(const rt4d_fh_t *fh)
{
	return rt4d_fh_slot_hz(fh, fh->block, fh->order[fh->hop]);
}

uint8_t rt4d_fh_advance(rt4d_fh_t *fh)
{
	fh->hop++;
	if (fh->hop < RT4D_FH_SLOTS_PER_BLOCK) {
		return 0u;
	}
	fh->hop = 0u;
	fh->cycle++;
	uint8_t ev = RT4D_FH_ADV_CYCLE;
	if (fh->pending_block != RT4D_FH_PENDING_NONE && fh->cycle >= fh->pending_cycle) {
		if (fh->pending_acked) {
			fh->block = fh->pending_block;
			ev |= RT4D_FH_ADV_SWITCHED;
		}
		// A request that reaches its boundary unacknowledged expires; the active block is unchanged.
		fh->pending_block = RT4D_FH_PENDING_NONE;
		fh->pending_acked = false;
		fh->pending_cycle = 0u;
	}
	load_cycle(fh);
	return ev;
}

bool rt4d_fh_request_block(rt4d_fh_t *fh, uint8_t block)
{
	if (block >= RT4D_FH_BLOCKS || block == fh->block || fh->pending_block != RT4D_FH_PENDING_NONE) {
		return false;
	}
	fh->pending_block = block;
	fh->pending_cycle = fh->cycle + 1u;
	fh->pending_acked = false;
	return true;
}

bool rt4d_fh_ack_block(rt4d_fh_t *fh)
{
	if (fh->pending_block == RT4D_FH_PENDING_NONE) {
		return false;
	}
	fh->pending_acked = true;
	return true;
}

bool rt4d_fh_cancel_block(rt4d_fh_t *fh)
{
	if (fh->pending_block == RT4D_FH_PENDING_NONE) {
		return false;
	}
	fh->pending_block = RT4D_FH_PENDING_NONE;
	fh->pending_acked = false;
	fh->pending_cycle = 0u;
	return true;
}
