// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
#include "radio2_ysf_tx.h"

bool radio2_ysf_tx_prepare(radio2_ysf_tx_t *tx, const radio2_ysf_tx_config_t *cfg, uint32_t now)
{
	if (!tx || tx->transport.tx.active || !cfg || !cfg->vd1_voice_verified ||
	    (cfg->voice_current && !cfg->voice_current())) return false;
	radio2_tx_config_t *framing = &tx->transport.tx.cfg;
	framing->ctx = cfg->ctx;
	framing->mode = RADIO_MODE_YSF;
	framing->profile = cfg->mode_profile;
	framing->rx_only = cfg->rx_only;
	framing->claim = cfg->claim;
	framing->release = cfg->release;
	framing->calls = cfg->calls;
	framing->modem = cfg->modem;
	framing->silence72 = cfg->silence72;
	framing->ysf_header_lead = true;
	tx->voice_current = cfg->voice_current;
	tx->ending = false;
	return radio2_tx_air_ysf_prepare(&tx->transport, cfg->air, cfg->profile, now);
}

bool radio2_ysf_tx_started(radio2_ysf_tx_t *tx, uint32_t now)
{
	if (!tx || !radio2_tx_air_started(&tx->transport, now)) return false;
	// Preflight can outlast the microphone queue. Never transmit words
	// recorded before START. Require an empty boundary in bounded time.
	uint8_t stale[9];
	for (unsigned i = 0; i < 8; ++i) {
		if (tx->voice_current && !tx->voice_current()) break;
		if (!tx->transport.tx.cfg.modem->rec_frame(stale)) {
			if (!tx->voice_current || tx->voice_current()) return true;
			break;
		}
	}
	radio2_ysf_tx_abort(tx);
	return false;
}

void radio2_ysf_tx_event(radio2_ysf_tx_t *tx, const air_event_t *event)
{
	radio2_tx_air_event(&tx->transport, event);
}

radio2_tx_result_t radio2_ysf_tx_service(radio2_ysf_tx_t *tx, uint32_t now)
{
	if (tx->transport.tx.active && tx->voice_current && !tx->voice_current()) {
		radio2_ysf_tx_abort(tx);
		return R2_TX_FAILED;
	}
	if (tx->transport.tx.active && !tx->transport.started && !tx->transport.failed) return R2_TX_WAIT;
	radio2_tx_result_t result = radio2_tx_air_ysf_service(&tx->transport, now, !tx->ending);
	// rec_frame can discover invalid protection and revoke the live route
	// while reporting that no word was available. Do not wait for timeout.
	if (result == R2_TX_WAIT && tx->voice_current && !tx->voice_current()) {
		radio2_ysf_tx_abort(tx);
		return R2_TX_FAILED;
	}
	if (result == R2_TX_WAIT && tx->ending)
		return radio2_tx_ysf_end(&tx->transport.tx, now);
	return result;
}

void radio2_ysf_tx_end(radio2_ysf_tx_t *tx)
{
	if (!tx->transport.tx.active) return;
	if (!tx->transport.started) {
		radio2_ysf_tx_abort(tx);
		return;
	}
	tx->ending = true;
}

void radio2_ysf_tx_abort(radio2_ysf_tx_t *tx)
{
	radio2_tx_abort(&tx->transport.tx);
}
