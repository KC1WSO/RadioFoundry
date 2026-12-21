// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// Host-testable optional mode/overlay pack load/swap state machine for RT-4D multi-mode profiles.
#ifndef RFOUNDRY_MODE_LOADER_H
#define RFOUNDRY_MODE_LOADER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "mode_pack.h"

typedef struct {
	// Stop/release the current radio engine and flash/audio path before swapping.
	// False defers without changing the active state (including unload).
	bool (*stop_radio)(void *ctx);
	// Expand the validated pack into the shared execution window and verify it; false = abort/fail.
	bool (*apply_pack)(uint8_t mode, const uint8_t *pack, size_t len, const mode_pack_header_t *hdr, void *ctx);
	// Start the loaded mode engine (or Radio baseline when mode is MODE_PACK_ID_NONE). For a
	// Configure/Diagnostics overlay ID (MODE_PACK_ID_CONFIG/MODE_PACK_ID_DIAG), present that overlay.
	void (*start_radio)(uint8_t mode, void *ctx);
	// Restore the Radio baseline (or resident UI for an overlay) after a failed load/apply.
	void (*fallback_radio)(void *ctx);
	void *ctx;
	// Bind an expanded window to the engine ABI. Must check entry points/relocations;
	// returning false leaves it unpublished. Required for persistent-source loading.
	bool (*activate_window)(uint8_t mode, uint8_t *window, size_t len, void *ctx);
} mode_loader_ops_t;

typedef struct {
	uint8_t active_mode;	// MODE_PACK_ID_NONE = Radio baseline
	bool active_loaded;	// true when active_mode is a pack that was loaded successfully
	uint16_t api_version;
	uint32_t max_uncompressed;
	uint32_t loads_ok;
	uint32_t load_failures;
	uint32_t fallbacks;
	uint32_t defers;
	mode_loader_ops_t ops;
} mode_loader_t;

void mode_loader_init(mode_loader_t *l, const mode_loader_ops_t *ops, uint16_t api_version,
		      uint32_t max_uncompressed);
// Load a pack or Configure/Diagnostics overlay when idle. busy=true (active call/TX) defers
// without callbacks or changes. Re-loading the already active ID is a no-op; invalid packs
// fall back to Radio baseline (or resident UI for an overlay). Policy/profile gating belongs
// to the caller (mode_pack_*_action, mode_profile_allows_*).
mode_pack_error_t mode_loader_load(mode_loader_t *l, uint8_t mode, const uint8_t *pack, size_t len, bool busy);
// Read/expand from a persistent source after stopping the engine, then bind and start it.
// Caller owns the window and serializes storage writers, radio state, pack/overlay slots and
// this loader: a radio pack and a Config/Diag overlay must not overwrite each other's window.
mode_pack_error_t mode_loader_load_source(mode_loader_t *l, uint8_t mode,
					 const mode_pack_source_t *source, uint8_t *window,
					 uint32_t capacity, bool busy);
// Idle-only teardown; stop_radio may refuse. For a busy-aware result, load ID_NONE.
void mode_loader_unload(mode_loader_t *l);

#endif /* RFOUNDRY_MODE_LOADER_H */
