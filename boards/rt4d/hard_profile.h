// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
#pragma once
#include <stddef.h>
#include "hal_air.h"
static inline bool hard_profile(const air_profile_t *p)
{
	return p != NULL && p->levels == 4 && p->timing == AIR_TIMING_CONTINUOUS &&
	       (p->sym_rate == 4800u || p->sym_rate == 2400u);
}
