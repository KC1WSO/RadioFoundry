// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
#include "mode_control.h"

#include <string.h>

static bool init_dstar(mode_control_t *mc)
{
	const mode_control_config_t *cfg = &mc->cfg;
	radio2_dstar_config_t dc = {
		.flash = cfg->slot_length >= MODE_PACK_HEADER_SIZE ? cfg->flash : NULL,
		.slot_address = cfg->slot_address,
		.slot_length = cfg->slot_length >= MODE_PACK_HEADER_SIZE ? cfg->slot_length : 0u,
		.installed = cfg->installed,
		.enabled = cfg->enabled,
		.policy = cfg->policy,
		.profile = mc->profile,
		.busy = cfg->busy,
		.ctx = cfg->ctx,
		.audio = cfg->audio,
		.codec_mem = NULL,
		.pcm_cb = cfg->pcm_cb,
		.pcm_ctx = cfg->pcm_ctx,
		.ram_pack = cfg->ram_pack,
		.ram_pack_len = cfg->ram_pack_len,
		.mem_acquire = cfg->mem_acquire,
		.mem_release = cfg->mem_release,
	};
	return radio2_dstar_init(&mc->dstar, &dc);
}

static bool mc_busy(const mode_control_t *mc)
{
	if (mc->cfg.busy != NULL && mc->cfg.busy(mc->cfg.ctx)) {
		return true;
	}
	return mode_control_active_call(mc) ||
	       (mc->active_mode == MODE_PACK_ID_DSTAR && mc->dstar.rx.q_count);
}

static void restore_fm(mode_control_t *mc)
{
	if (mc->cfg.restore_fm != NULL) {
		mc->cfg.restore_fm(mc->cfg.ctx);
	}
	mc->restores_fm++;
}

static mode_control_result_t release_now(mode_control_t *mc, bool restore)
{
	if (mc->active_mode == MODE_PACK_ID_NONE) {
		mc->pending_unload = false;
		return MODE_CONTROL_OK;
	}
#if YSF_MODEM_SINK
	if (mc->active_mode == MODE_PACK_ID_YSF) {
		(void)radio2_ysf_close(&mc->ysf);
		mc->ready = init_dstar(mc);
	}
#endif
	if (mc->active_mode == MODE_PACK_ID_DSTAR) {
		mode_pack_error_t err = radio2_dstar_close(&mc->dstar);
		if (err == MODE_PACK_ERR_BUSY) {
			mc->release_busy_defers++;
			mc->pending_unload = true;
			return MODE_CONTROL_BUSY;
		}
	}
	mc->active_mode = MODE_PACK_ID_NONE;
	mc->pending_unload = false;
	mc->releases_ok++;
	if (restore) {
		restore_fm(mc);
	}
	return MODE_CONTROL_OK;
}

bool mode_control_init(mode_control_t *mc, const mode_control_config_t *cfg)
{
	if (mc == NULL) {
		return false;
	}
	memset(mc, 0, sizeof(*mc));
	if (cfg == NULL) {
		return false;
	}
	mc->cfg = *cfg;
	mc->profile = mode_profile_normalize(cfg->profile);
	mc->cfg.profile = mc->profile;
	mc->active_mode = MODE_PACK_ID_NONE;
	if (!init_dstar(mc)) {
		mc->ready = false;
		return false;
	}
	mc->ready = true;
	return true;
}

void mode_control_set_profile(mode_control_t *mc, uint8_t profile)
{
	if (mc == NULL || !mc->ready) {
		return;
	}
	profile = mode_profile_normalize(profile);
	if (profile == mc->profile) {
		return;
	}
	mc->profile = profile;
	mc->cfg.profile = profile;
#if YSF_MODEM_SINK
	if (mc->active_mode == MODE_PACK_ID_YSF) {
		radio2_ysf_set_profile(&mc->ysf, profile);
	} else
#endif
	{
		radio2_dstar_set_profile(&mc->dstar, profile);
	}
	if (mc->active_mode != MODE_PACK_ID_NONE &&
	    !mode_profile_allows_pack(profile, mc->active_mode)) {
		if (mc_busy(mc)) {
			mc->pending_unload = true;
			mc->release_busy_defers++;
			return;	// keep the old active engine/audio until the call/TX ends
		}
		mc->profile_releases++;
		(void)release_now(mc, true);
	}
}

#if YSF_MODEM_SINK
_Static_assert(sizeof(radio2_ysf_service_t) <= sizeof(radio2_dstar_service_t),
	       "YSF must fit the idle D-STAR service slot");

static mode_control_result_t enter_ysf(mode_control_t *mc)
{
	if (!mode_profile_allows_pack(mc->profile, MODE_PACK_ID_YSF)) {
		mc->enters_refused++;
		return MODE_CONTROL_UNAVAILABLE;
	}
	if (mc->active_mode == MODE_PACK_ID_YSF) {
		return MODE_CONTROL_OK;
	}
	if (mc_busy(mc) || release_now(mc, false) != MODE_CONTROL_OK) {
		mc->enters_busy++;
		return MODE_CONTROL_BUSY;
	}
	const mode_control_config_t *cfg = &mc->cfg;
	radio2_ysf_config_t yc = {
		.installed = cfg->installed, .enabled = cfg->enabled,
		.policy = cfg->policy, .profile = mc->profile,
		.busy = cfg->busy, .ctx = cfg->ctx,
		.audio = cfg->ysf_clock ? cfg->ysf_clock : cfg->audio,
		.ram_pack = cfg->ysf_pack, .ram_pack_len = cfg->ysf_pack_len,
		.mem_acquire = cfg->ysf_acquire, .mem_release = cfg->mem_release,
		.frame_sink = cfg->ysf_frame_sink,
	};
	radio2_ysf_result_t r = radio2_ysf_init(&mc->ysf, &yc) ?
		radio2_ysf_open(&mc->ysf) : RADIO2_YSF_UNAVAILABLE;
	if (r == RADIO2_YSF_OK) {
		mc->active_mode = MODE_PACK_ID_YSF;
		mc->enters_ok++;
		return MODE_CONTROL_OK;
	}
	mc->ready = init_dstar(mc);
	if (r == RADIO2_YSF_BUSY) {
		mc->enters_busy++;
		return MODE_CONTROL_BUSY;
	}
	mc->enters_refused++;
	restore_fm(mc);
	return r == RADIO2_YSF_FAILED ? MODE_CONTROL_FAILED : MODE_CONTROL_UNAVAILABLE;
}
#endif

mode_control_result_t mode_control_enter(mode_control_t *mc, uint8_t radio_mode)
{
	if (mc == NULL || !mc->ready) {
		return MODE_CONTROL_UNAVAILABLE;
	}
#if YSF_MODEM_SINK
	if (radio_mode == RADIO_MODE_YSF) {
		return enter_ysf(mc);
	}
	if (radio_mode == RADIO_MODE_DSTAR && mc->active_mode == MODE_PACK_ID_YSF &&
	    (mc_busy(mc) || release_now(mc, false) != MODE_CONTROL_OK)) {
		return MODE_CONTROL_BUSY;
	}
#endif
	if (radio_mode != RADIO_MODE_DSTAR) {
		// No decoder is bound for this mode.
		mc->enters_refused++;
		if (mc->active_mode != MODE_PACK_ID_NONE) {
			if (mc_busy(mc)) {
				mc->pending_unload = true;
				return MODE_CONTROL_BUSY;
			}
			(void)release_now(mc, true);
		} else if (!mc_busy(mc)) {
			restore_fm(mc);
		}
		return MODE_CONTROL_UNAVAILABLE;
	}
	if (!mode_profile_allows_pack(mc->profile, MODE_PACK_ID_DSTAR)) {
		mc->enters_refused++;
		if (mc->active_mode == MODE_PACK_ID_DSTAR) {
			if (mc_busy(mc)) {
				mc->pending_unload = true;
				return MODE_CONTROL_BUSY;
			}
			(void)release_now(mc, true);
		} else if (!mc_busy(mc)) {
			restore_fm(mc);
		}
		return MODE_CONTROL_UNAVAILABLE;
	}
	if (mc->active_mode == MODE_PACK_ID_DSTAR && mc->dstar.loader.active_loaded) {
		return MODE_CONTROL_OK;
	}
	if (mc_busy(mc)) {
		mc->enters_busy++;
		return MODE_CONTROL_BUSY;
	}
	// A previous extended engine (if any) is stopped by the loader before expansion; the
	// loader also stops audio/decoder on invalid pack or activation failure.
	radio2_dstar_result_t r = radio2_dstar_open(&mc->dstar);
	if (r == RADIO2_DSTAR_OK) {
		mc->active_mode = MODE_PACK_ID_DSTAR;
		mc->pending_unload = false;
		mc->enters_ok++;
		return MODE_CONTROL_OK;
	}
	if (r == RADIO2_DSTAR_BUSY) {
		mc->enters_busy++;
		return MODE_CONTROL_BUSY;
	}
	mc->enters_refused++;
	restore_fm(mc);
	return r == RADIO2_DSTAR_FAILED ? MODE_CONTROL_FAILED : MODE_CONTROL_UNAVAILABLE;
}

void mode_control_hard_gap(mode_control_t *mc)
{
	uint8_t active = mode_control_active_mode(mc);
#if YSF_MODEM_SINK
	if (active == MODE_PACK_ID_YSF) radio2_ysf_hard_gap(&mc->ysf);
#endif
	if (active != MODE_PACK_ID_DSTAR || !mc->dstar.rx_active) return;
	radio2_dstar_service_t *d = &mc->dstar;
#if CONFIG_DSTAR_D107
	if (d->sample_input) return;
#endif
	// Keep the decoder predictor and already admitted complete words.
	// A new call requires a fresh header through the ordinary CRC gate.
	dstar_stream_rx_reset_call(&d->rx.stream);
	d->rx.header_valid = d->rx.call_active = d->rx.priming = false;
	d->playing = false;
	d->rx_hint = (radio2_rx_hint_t){0};
}

size_t mode_control_feed(mode_control_t *mc, uint8_t radio_mode, const uint8_t *dibits,
			 size_t n_symbols)
{
#if YSF_MODEM_SINK
	if (mc != NULL && mc->ready && mc->active_mode == MODE_PACK_ID_YSF &&
	    radio_mode == RADIO_MODE_YSF && dibits != NULL && n_symbols != 0u) {
		mc->feeds++;
		return radio2_ysf_push_dibits(&mc->ysf, dibits, n_symbols);
	}
#endif
	if (mc == NULL || !mc->ready || mc->active_mode != MODE_PACK_ID_DSTAR ||
	    radio_mode != RADIO_MODE_DSTAR || dibits == NULL || n_symbols == 0u) {
		return 0u;
	}
	mc->feeds++;
	return radio2_dstar_push_dibits(&mc->dstar, dibits, n_symbols);
}

mode_control_result_t mode_control_release(mode_control_t *mc, bool restore)
{
	if (mc == NULL || !mc->ready) {
		return MODE_CONTROL_UNAVAILABLE;
	}
	if (mc->active_mode == MODE_PACK_ID_NONE) {
		mc->pending_unload = false;
		return MODE_CONTROL_OK;
	}
	if (mc_busy(mc)) {
		mc->release_busy_defers++;
		mc->pending_unload = true;
		return MODE_CONTROL_BUSY;
	}
	return release_now(mc, restore);
}

mode_control_result_t mode_control_abort(mode_control_t *mc, bool restore)
{
	if (mc == NULL || !mc->ready) {
		return MODE_CONTROL_UNAVAILABLE;
	}
	if (mc->active_mode == MODE_PACK_ID_NONE) {
		mc->pending_unload = false;
		return MODE_CONTROL_OK;
	}
	// Explicit VFO retune/leave: do not let a stale/truncated D-STAR active call pin the
	// engine, audio callback or lent MBE2400 workspace forever. Normal mode_control_release()
	// and profile-change busy deferral remain unchanged.
	return release_now(mc, restore);
}

void mode_control_tick(mode_control_t *mc)
{
	if (mc == NULL || !mc->ready || mc->active_mode == MODE_PACK_ID_NONE) {
		return;
	}
	if (mc_busy(mc)) {
		return;
	}
	bool forbidden = !mode_profile_allows_pack(mc->profile, mc->active_mode);
	if (mc->pending_unload || forbidden) {
		if (forbidden) {
			mc->profile_releases++;
		}
		(void)release_now(mc, true);
	}
}

bool mode_control_active_call(const mode_control_t *mc)
{
#if YSF_MODEM_SINK
	if (mc != NULL && mc->ready && mc->active_mode == MODE_PACK_ID_YSF) {
		return mc->ysf.rx_active && (mc->ysf.call_active || mc->ysf.call_ended_pending);
	}
#endif
	return mc != NULL && mc->ready && mc->active_mode == MODE_PACK_ID_DSTAR &&
	       mc->dstar.rx_active && mc->dstar.rx.call_active;
}

uint8_t mode_control_active_mode(const mode_control_t *mc)
{
	return mc != NULL && mc->ready ? mc->active_mode : MODE_PACK_ID_NONE;
}
