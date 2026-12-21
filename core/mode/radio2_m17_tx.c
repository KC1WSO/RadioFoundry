// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
#include "radio2_m17_tx.h"

bool radio2_m17_tx_prepare(radio2_m17_tx_t *tx, const radio2_m17_tx_config_t *cfg, uint32_t now)
{
	if (!tx || !cfg) return false;
	const radio2_tx_config_t framer = {
		.ctx = cfg->ctx, .claim = cfg->claim, .release = cfg->release, .mode = RADIO_MODE_M17,
		.profile = cfg->mode_profile, .rx_only = cfg->rx_only, .lsf = cfg->link,
		.codec2_ctx = &tx->codec, .codec2_begin = m17_codec2_begin,
		.codec2_encode = m17_codec2_encode_3200, .codec2_end = m17_codec2_end,
	};
	return radio2_pcm_tx_prepare(&tx->pcm, cfg->audio, cfg->air, cfg->profile, &framer, now);
}
