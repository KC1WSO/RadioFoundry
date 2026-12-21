// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
#include "mode_loader.h"

#include <string.h>

void mode_loader_init(mode_loader_t *l, const mode_loader_ops_t *ops, uint16_t api_version,
		      uint32_t max_uncompressed)
{
	if (l == NULL) {
		return;
	}
	memset(l, 0, sizeof(*l));
	if (ops != NULL) {
		l->ops = *ops;
	}
	l->api_version = api_version;
	l->max_uncompressed = max_uncompressed;
}

static bool fallback(mode_loader_t *l)
{
	if (l->active_loaded && l->ops.stop_radio != NULL && !l->ops.stop_radio(l->ops.ctx)) {
		l->defers++;
		return false;
	}
	l->active_mode = MODE_PACK_ID_NONE;
	l->active_loaded = false;
	l->fallbacks++;
	if (l->ops.fallback_radio != NULL) {
		l->ops.fallback_radio(l->ops.ctx);
	}
	return true;
}

mode_pack_error_t mode_loader_load(mode_loader_t *l, uint8_t mode, const uint8_t *pack, size_t len, bool busy)
{
	if (l == NULL) {
		return MODE_PACK_ERR_MODE;
	}
	if (busy) {
		l->defers++;
		return MODE_PACK_ERR_BUSY;
	}
	if (mode == MODE_PACK_ID_NONE) {
		if (l->ops.stop_radio != NULL && !l->ops.stop_radio(l->ops.ctx)) {
			l->defers++;
			return MODE_PACK_ERR_BUSY;
		}
		l->active_mode = MODE_PACK_ID_NONE;
		l->active_loaded = false;
		if (l->ops.fallback_radio != NULL) {
			l->ops.fallback_radio(l->ops.ctx);
		}
		return MODE_PACK_OK;
	}
	if (l->active_loaded && l->active_mode == mode) {
		return MODE_PACK_OK;	// already loaded: no stop/restart
	}
	mode_pack_header_t hdr;
	mode_pack_error_t err = mode_pack_validate(pack, len, mode, l->api_version, l->max_uncompressed, &hdr);
	if (err != MODE_PACK_OK) {
		l->load_failures++;
		if (!fallback(l)) {
			return MODE_PACK_ERR_BUSY;
		}
		return err;
	}
	if (l->ops.stop_radio != NULL && !l->ops.stop_radio(l->ops.ctx)) {
		l->defers++;
		return MODE_PACK_ERR_BUSY;
	}
	l->active_loaded = false;
	if (l->ops.apply_pack == NULL || !l->ops.apply_pack(mode, pack, len, &hdr, l->ops.ctx)) {
		l->load_failures++;
		(void)fallback(l);
		return MODE_PACK_ERR_CRC;
	}
	l->active_mode = mode;
	l->active_loaded = true;
	l->loads_ok++;
	if (l->ops.start_radio != NULL) {
		l->ops.start_radio(mode, l->ops.ctx);
	}
	return MODE_PACK_OK;
}

void mode_loader_unload(mode_loader_t *l)
{
	if (l == NULL) {
		return;
	}
	(void)mode_loader_load(l, MODE_PACK_ID_NONE, NULL, 0, false);
}

mode_pack_error_t mode_loader_load_source(mode_loader_t *l, uint8_t mode,
					 const mode_pack_source_t *source, uint8_t *window,
					 uint32_t capacity, bool busy)
{
	if (l == NULL) {
		return MODE_PACK_ERR_MODE;
	}
	if (busy) {
		l->defers++;
		return MODE_PACK_ERR_BUSY;
	}
	if (mode == MODE_PACK_ID_NONE) {
		return mode_loader_load(l, mode, NULL, 0, false);
	}
	if (l->active_loaded && l->active_mode == mode) {
		return MODE_PACK_OK;
	}
	// Refusing to stop must not destroy the currently active engine.
	if (l->ops.stop_radio != NULL && !l->ops.stop_radio(l->ops.ctx)) {
		l->defers++;
		return MODE_PACK_ERR_BUSY;
	}
	l->active_loaded = false;
	l->active_mode = MODE_PACK_ID_NONE;
	if (l->max_uncompressed != 0u && capacity > l->max_uncompressed) {
		capacity = l->max_uncompressed;
	}
	size_t used = 0;
	mode_pack_error_t err = mode_pack_expand_source(source, mode, l->api_version,
							window, capacity, &used);
	if (err == MODE_PACK_OK &&
	    (l->ops.activate_window == NULL || !l->ops.activate_window(mode, window, used, l->ops.ctx))) {
		err = MODE_PACK_ERR_API;
	}
	if (err != MODE_PACK_OK) {
		l->load_failures++;
		(void)fallback(l);
		return err;
	}
	l->active_mode = mode;
	l->active_loaded = true;
	l->loads_ok++;
	if (l->ops.start_radio != NULL) {
		l->ops.start_radio(mode, l->ops.ctx);
	}
	return MODE_PACK_OK;
}
