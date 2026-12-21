// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
#include "dmr_diag.h"

#include <string.h>

static void clear_result(rt4d_dmr_diag_result_t *res)
{
	if (res != NULL) {
		memset(res, 0, sizeof(*res));
	}
}

static void dmr_diag_fail_cleanup(const rt4d_dmr_diag_cfg_t *cfg, const rt4d_dmr_diag_ops_t *ops, void *ctx)
{
	if (ops->stop_tx != NULL) {
		ops->stop_tx(ctx);
	}
	if (ops->set_active != NULL) {
		ops->set_active(false, false, ctx);
	}
	// Best-effort clear so a failed configure never leaves an active key/partial DMR state behind.
	(void)(ops->key_clear != NULL && ops->key_clear(ctx));
	if (ops->audio_digital != NULL) {
		ops->audio_digital(false, ctx);
	}
	if (ops->audio_rx_analog != NULL) {
		ops->audio_rx_analog(ctx);
	}
	if (ops->af_mute != NULL) {
		ops->af_mute(true, ctx);
	}
	if (!cfg->keep_baseband && ops->power_off != NULL) {
		ops->power_off(ctx);
	}
}

static void dmr_diag_success(const rt4d_dmr_diag_ops_t *ops, void *ctx)
{
	if (ops->set_active != NULL) {
		ops->set_active(true, true, ctx);
	}
	if (ops->audio_digital != NULL) {
		ops->audio_digital(true, ctx);
	}
	if (ops->af_mute != NULL) {
		ops->af_mute(false, ctx);
	}
}

bool rt4d_dmr_diag_configure(const rt4d_dmr_diag_cfg_t *cfg, const rt4d_dmr_diag_ops_t *ops,
			     void *ctx, rt4d_dmr_diag_result_t *res)
{
	if (cfg == NULL || ops == NULL || res == NULL) {
		return false;
	}
	clear_result(res);
	res->warm = cfg->already_active;

	// Cold first entry performs the bounded stock enter handshake; warm repeat/already-active skips
	// it and only re-applies key/channel/setup fields (matching dmr_channel's was_dmr rule).
	if (res->warm) {
		res->enter = true;
	} else {
		res->enter = ops->enter != NULL && ops->enter(ctx);
		if (!res->enter) {
			dmr_diag_fail_cleanup(cfg, ops, ctx);
			return false;
		}
	}

	res->key = ops->key_clear != NULL && ops->key_clear(ctx);
	if (!res->key) {
		dmr_diag_fail_cleanup(cfg, ops, ctx);
		return false;
	}

	if (cfg->variant == 0u) {
		rt4d_dmr_channel_v52_t ch = {
			.slot = cfg->slot,
			.rx_cc = (uint8_t)(cfg->cc & 0x0Fu),
			.tx_cc = (uint8_t)(cfg->cc & 0x0Fu),
			.chdcdm = 0u,
			.rx_hz = cfg->hz,
			.tx_hz = cfg->hz,
			.call_type = cfg->call_type,
			.call_id = cfg->call_id,
			.rx_group_list = 0u,
			.power = 0u,
			.polite = 0u,
			.voice_encryption = 0u,
		};
		res->freq = ops->send_freq != NULL && ops->send_freq(cfg->hz, ctx);
		if (res->freq) {
			res->channel = ops->send_channel_v52 != NULL && ops->send_channel_v52(&ch, ctx);
		}
		if (res->channel) {
			res->own_id = ops->send_own_id != NULL && ops->send_own_id(cfg->own_id, ctx);
		}
		if (res->own_id) {
			res->monitor = ops->monitor != NULL && ops->monitor(true, true, ctx);
		}
		// ch=1/f=1 are local frame-write results only, never proof of chip acceptance or call state.
		res->success = res->freq && res->channel && res->own_id && res->monitor;
	} else {
		rt4d_dmr_channel_t ch = {
			.power = 0u,
			.cc = (uint8_t)(cfg->cc & 0x0Fu),
			.slot = (uint8_t)(cfg->slot == 2u ? 1u : 0u),
			.tx_hz = cfg->hz,
			.rx_hz = cfg->hz,
			.bw = 1u,
			.has_offset = false,
			.offset_hz = 0u,
			.flag17 = 0u,
			.tg_low = (uint8_t)cfg->call_id,
		};
		res->channel = ops->send_channel_rea != NULL && ops->send_channel_rea(&ch, ctx);
		if (res->channel) {
			res->monitor = ops->monitor != NULL && ops->monitor(true, true, ctx);
		}
		res->success = res->channel && res->monitor;
	}

	if (!res->success) {
		dmr_diag_fail_cleanup(cfg, ops, ctx);
		return false;
	}
	dmr_diag_success(ops, ctx);
	return true;
}
