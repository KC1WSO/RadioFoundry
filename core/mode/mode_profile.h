// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// Radio mode profile selection for RT-4D multi-mode support:
//   AUTO (default): detect/switch between all modes (Radio 1 + Radio 2)
//   RADIO1: resident baseline only (FM, DMR, P25 Phase 1, NXDN)
//   RADIO2: FM/AM and optional extended modes (M17, YSF, D-STAR)
// Configure/Diagnostics overlays are allowed in every profile, including Radio 1 and Radio 2.
// Host-testable, no RTOS/flash/UI dependencies. See docs/spec/rt4d-multimode-profiles.md.
#ifndef RFOUNDRY_MODE_PROFILE_H
#define RFOUNDRY_MODE_PROFILE_H

#include <stdbool.h>
#include <stdint.h>

#include "mode_pack.h"

// Stored values. 0 = AUTO keeps older settings records (zero-filled) on the previous
// detect-all behavior; the valid range also fits the UI's mode dialog row order.
#define MODE_PROFILE_AUTO	0u
#define MODE_PROFILE_RADIO1	1u
#define MODE_PROFILE_RADIO2	2u
#define MODE_PROFILE_COUNT	3u

// True only for one of the stored profile values.
bool mode_profile_valid(uint8_t profile);
// Invalid stored values fall back to AUTO.
uint8_t mode_profile_normalize(uint8_t profile);
// Analog FM/AM is shared by every profile, including Radio 2 and error fallback.
bool mode_profile_allows_analog(uint8_t profile);
// Radio 1 digital modes: DMR, P25 Phase 1, NXDN. Does NOT gate FM/AM.
bool mode_profile_allows_baseline(uint8_t profile);
// Extended optional modes: M17, YSF, D-STAR (Radio mode 2 packs/detectors).
bool mode_profile_allows_extended(uint8_t profile);
// True when this profile allows the given extended radio pack ID (M17/YSF/D-STAR only).
bool mode_profile_allows_pack(uint8_t profile, uint8_t pack_id);
// True when this profile allows a compressed Configure/Diagnostics overlay (CONFIG/DIAG IDs). Both Radio 1 and
// Radio 2 have the Configure and Diagnostics entries; invalid profiles normalize to AUTO like analog modes.
bool mode_profile_allows_overlay(uint8_t profile, uint8_t pack_id);

#endif /* RFOUNDRY_MODE_PROFILE_H */
