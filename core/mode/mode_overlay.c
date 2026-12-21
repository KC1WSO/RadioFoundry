// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// Fail-closed board binding for compressed Configure/Diagnostics overlays (RFMP IDs 4/5).
#include "mode_overlay.h"

#include <string.h>

#include "mode_profile.h"
#include "mode_storage.h"

static int slot_index(uint8_t id)
{
	if (id == MODE_PACK_ID_CONFIG) {
		return 0;
	}
	if (id == MODE_PACK_ID_DIAG) {
		return 1;
	}
	return -1;
}

static bool window_valid(const mode_overlay_window_t *w)
{
	return w->base != NULL && w->size != 0u && w->max_pack != 0u && w->max_pack <= w->size &&
	       ((uintptr_t)w->base % MODE_OVERLAY_WINDOW_ALIGN) == 0u;
}

static bool slot_valid(const mode_overlay_slot_t *s)
{
	mode_storage_t probe;
	return s->flash != NULL &&
	       mode_storage_open(&probe, s->flash, s->address, s->length);
}

static bool slots_overlap(const mode_overlay_slot_t *a, const mode_overlay_slot_t *b)
{
	if (a->flash != b->flash) {
		return false;
	}
	uint64_t a0 = a->address, a1 = a0 + a->length;
	uint64_t b0 = b->address, b1 = b0 + b->length;
	return a0 < b1 && b0 < a1;
}

bool mode_overlay_init(mode_overlay_t *o, const mode_overlay_config_t *cfg)
{
	if (o == NULL) {
		return false;
	}
	memset(o, 0, sizeof(*o));
	if (cfg == NULL || !cfg->bound || cfg->api_version == 0u ||
	    (cfg->installed & ~MODE_OVERLAY_INSTALLED_MASK) != 0u || !window_valid(&cfg->window) ||
	    cfg->busy == NULL || cfg->stop_radio == NULL || cfg->start_radio == NULL ||
	    cfg->fallback_radio == NULL || cfg->activate_window == NULL) {
		return false;
	}
	bool config_installed = (cfg->installed & MODE_PACK_BIT(MODE_PACK_ID_CONFIG)) != 0u;
	bool diag_installed = (cfg->installed & MODE_PACK_BIT(MODE_PACK_ID_DIAG)) != 0u;
	if (config_installed && !slot_valid(&cfg->slots[0])) {
		return false;
	}
	if (diag_installed && !slot_valid(&cfg->slots[1])) {
		return false;
	}
	if (config_installed && diag_installed && slots_overlap(&cfg->slots[0], &cfg->slots[1])) {
		return false;
	}
	o->cfg = *cfg;
	mode_loader_ops_t ops = {
		.stop_radio = cfg->stop_radio,
		.start_radio = cfg->start_radio,
		.fallback_radio = cfg->fallback_radio,
		.activate_window = cfg->activate_window,
		.ctx = cfg->ctx,
	};
	mode_loader_init(&o->loader, &ops, cfg->api_version, cfg->window.max_pack);
	o->ready = true;
	return true;
}

void mode_overlay_set_profile(mode_overlay_t *o, uint8_t profile)
{
	if (o != NULL) {
		o->cfg.profile = profile;
	}
}

mode_overlay_result_t mode_overlay_open(mode_overlay_t *o, uint8_t id)
{
	if (o == NULL || !o->ready || !o->cfg.bound) {
		return MODE_OVERLAY_RESIDENT;
	}
	int idx = slot_index(id);
	if (idx < 0 || !mode_profile_allows_overlay(o->cfg.profile, id)) {
		return MODE_OVERLAY_RESIDENT;
	}
	if ((o->cfg.installed & MODE_PACK_BIT(id)) == 0u) {
		return MODE_OVERLAY_RESIDENT;
	}
	bool busy = o->cfg.busy(o->cfg.ctx);
	mode_pack_action_t action = mode_pack_overlay_action(o->cfg.installed, id, busy);
	if (action == MODE_PACK_ACT_DEFER) {
		return MODE_OVERLAY_BUSY;
	}
	if (action != MODE_PACK_ACT_LOAD) {
		return MODE_OVERLAY_RESIDENT;
	}
	const mode_overlay_slot_t *slot_cfg = &o->cfg.slots[idx];
	mode_storage_t slot;
	if (!mode_storage_open(&slot, slot_cfg->flash, slot_cfg->address, slot_cfg->length)) {
		return MODE_OVERLAY_RESIDENT;
	}
	mode_pack_error_t err = mode_loader_load_source(&o->loader, id, &slot.source, o->cfg.window.base,
							o->cfg.window.size, busy);
	if (err == MODE_PACK_OK) {
		return MODE_OVERLAY_PACK;
	}
	return err == MODE_PACK_ERR_BUSY ? MODE_OVERLAY_BUSY : MODE_OVERLAY_FAILED;
}

mode_pack_error_t mode_overlay_close(mode_overlay_t *o)
{
	if (o == NULL || !o->ready) {
		return MODE_PACK_ERR_MODE;
	}
	if (o->loader.active_mode == MODE_PACK_ID_NONE && !o->loader.active_loaded) {
		return MODE_PACK_OK;
	}
	return mode_loader_load(&o->loader, MODE_PACK_ID_NONE, NULL, 0, false);
}

uint8_t mode_overlay_active(const mode_overlay_t *o)
{
	return o != NULL && o->ready && o->loader.active_loaded ? o->loader.active_mode : MODE_PACK_ID_NONE;
}
