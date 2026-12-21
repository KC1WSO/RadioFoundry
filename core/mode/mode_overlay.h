// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// Fail-closed board binding contract for compressed Configure/Diagnostics overlays (RFMP IDs 4/5).
// Host-testable; no RTOS or flash writes. A zero-initialized service or one whose board config is not
// explicitly bound always reports RESIDENT, so the UI opens its resident Configure/Diagnostics screen.
#ifndef RFOUNDRY_MODE_OVERLAY_H
#define RFOUNDRY_MODE_OVERLAY_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "hal_flash.h"
#include "mode_loader.h"
#include "mode_pack.h"

// Results match the UI's UI_OVERLAY_* values (core/ui/ui_svc.h) so a board overlay_open hook can return them.
typedef enum {
	MODE_OVERLAY_RESIDENT = 0,	// unbound/unavailable/refused: open the resident screen
	MODE_OVERLAY_PACK,		// overlay is active and owns presentation
	MODE_OVERLAY_BUSY,		// call/TX active: retry when idle, keep current state
	MODE_OVERLAY_FAILED,		// validation/load/ABI bind failed: resident state restored
} mode_overlay_result_t;

#define MODE_OVERLAY_SLOT_COUNT		2u
#define MODE_OVERLAY_WINDOW_ALIGN	4u
// Only the two compressed overlay IDs may be installed through this contract.
#define MODE_OVERLAY_INSTALLED_MASK	(MODE_PACK_BIT(MODE_PACK_ID_CONFIG) | MODE_PACK_BIT(MODE_PACK_ID_DIAG))

// One explicitly reserved read-only flash slot holding a complete RFMP pack. length is the exact
// image length (header + payload), not the capacity of the surrounding partition. This service
// never probes, erases or writes storage.
typedef struct {
	const hal_flash_t *flash;
	uint32_t address;
	uint32_t length;
} mode_overlay_slot_t;

// Caller-owned RAM execution window for expansion and ABI activation. base must be aligned to
// MODE_OVERLAY_WINDOW_ALIGN; max_pack bounds expanded bytes (<= size). The board owns both the
// window's placement and its exclusion against other users (radio pack loader, storage jobs).
typedef struct {
	uint8_t *base;
	uint32_t size;
	uint32_t max_pack;
} mode_overlay_window_t;

// Board-provided contract. bound must be set true only after a slot, fixed execution window and
// overlay ABI version are audited. All callbacks are required: an unknown busy state or missing
// activation/fallback path must not permit a swap.
typedef struct {
	bool bound;
	uint32_t installed;		// MODE_PACK_BIT(MODE_PACK_ID_CONFIG/DIAG)
	uint8_t profile;		// stored mode_profile.h value; overlay admission still checked
	uint16_t api_version;		// RFMP api_version and overlay ABI version accepted by the board
	mode_overlay_slot_t slots[MODE_OVERLAY_SLOT_COUNT];	// [0] CONFIG, [1] DIAG
	mode_overlay_window_t window;
	bool (*busy)(void *ctx);
	bool (*stop_radio)(void *ctx);
	void (*start_radio)(uint8_t mode, void *ctx);
	void (*fallback_radio)(void *ctx);
	// Bind the expanded window to the overlay ABI: validate entry points/relocations and publish
	// only on success. Returning false leaves the window unpublished and restores the fallback.
	bool (*activate_window)(uint8_t mode, uint8_t *window, size_t len, void *ctx);
	void *ctx;
} mode_overlay_config_t;

typedef struct {
	mode_overlay_config_t cfg;
	mode_loader_t loader;
	bool ready;
} mode_overlay_t;

// Validate an explicit board binding without reading flash. Rejects unbound configs, invalid
// slots/window bounds, unsupported installed bits, overlapping slots on one flash and missing
// callbacks. On failure the service is reset to the unbound (resident) state.
bool mode_overlay_init(mode_overlay_t *o, const mode_overlay_config_t *cfg);
// Update the profile used for admission on the next open; an active overlay is untouched.
void mode_overlay_set_profile(mode_overlay_t *o, uint8_t profile);
// Open Configure/Diagnostics. Returns PACK only after validation, bounded expansion and successful
// ABI activation/start; BUSY preserves the active state; FAILED restores the board's fallback.
mode_overlay_result_t mode_overlay_open(mode_overlay_t *o, uint8_t id);
// Leave an active overlay and restore the fallback (no-op when none is active).
mode_pack_error_t mode_overlay_close(mode_overlay_t *o);
// Active overlay ID, or MODE_PACK_ID_NONE when none is loaded or the service is unbound.
uint8_t mode_overlay_active(const mode_overlay_t *o);

#endif /* RFOUNDRY_MODE_OVERLAY_H */
