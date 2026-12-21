// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
#include "mode_profile.h"

bool mode_profile_allows_analog(uint8_t profile)
{
	(void)profile;
	return true;
}

bool mode_profile_valid(uint8_t profile)
{
	return profile < MODE_PROFILE_COUNT;
}

uint8_t mode_profile_normalize(uint8_t profile)
{
	return profile < MODE_PROFILE_COUNT ? profile : MODE_PROFILE_AUTO;
}

bool mode_profile_allows_baseline(uint8_t profile)
{
	// Invalid stored profiles behave like AUTO and allow this mode.
	return profile != MODE_PROFILE_RADIO2;
}

bool mode_profile_allows_extended(uint8_t profile)
{
	// Invalid stored profiles behave like AUTO and allow this mode.
	return profile != MODE_PROFILE_RADIO1;
}

bool mode_profile_allows_pack(uint8_t profile, uint8_t pack_id)
{
	if (pack_id < MODE_PACK_ID_M17 || pack_id > MODE_PACK_ID_DSTAR) {
		return false;
	}
	return mode_profile_allows_extended(profile);
}

bool mode_profile_allows_overlay(uint8_t profile, uint8_t pack_id)
{
	profile = mode_profile_normalize(profile);
	(void)profile;	// Configure and Diagnostics are available in both Radio 1 and Radio 2
	return pack_id == MODE_PACK_ID_CONFIG || pack_id == MODE_PACK_ID_DIAG;
}
