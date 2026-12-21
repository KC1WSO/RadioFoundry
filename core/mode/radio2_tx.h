// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
#pragma once

#include "hal_radio.h"
#include "hal_dmr_modem.h"
#include "dstar/dstar.h"
#include "m17/m17.h"
#include "mbe/mbe2400.h"
#include "ysf/ysf.h"

// Caller-owned, one per radio, serialized on the radio task. A provider
// admits only supported routes and stops RX before lending its workspace.
// write must copy synchronously and serialize at the protocol bit rate.
// D-STAR uses one byte per bit. YSF and M17 use packed MSB-first bytes.
// Queue the header plus up to 8 D-STAR voice frames and a trailer.
// No keying, frequency change or fallback to analog TX in this service.
typedef enum { R2_TX_HEADER, R2_TX_VOICE, R2_TX_END } radio2_tx_part_t;
typedef enum { R2_TX_IDLE, R2_TX_WAIT, R2_TX_ACCEPTED, R2_TX_DRAIN, R2_TX_FAILED } radio2_tx_result_t;
typedef struct {
	void *ctx;
	bool (*claim)(void *ctx, uint8_t mode); // false leaves RX intact
	bool (*write)(void *ctx, radio2_tx_part_t part, const uint8_t *bytes, uint16_t bits);
	bool (*drained)(void *ctx);
	void (*release)(void *ctx, bool abort); // discard on abort, stop TX, then restore RX
	uint8_t mode, profile;
	bool rx_only;
	union {
		struct { dstar_header header; mbe2400_enc_mem_t encoder; };
		struct {
			ysf_callsigns_t calls;
			const hal_voice_modem_t *modem;
			const uint8_t *silence72;
			bool ysf_header_lead; // two headers allow five live inputs before the first voice frame
		};
		struct {
			m17_lsf_t lsf;
			void *codec2_ctx;
			bool (*codec2_begin)(void *);
			bool (*codec2_encode)(void *, const int16_t pcm[160], uint8_t out[8]);
			void (*codec2_end)(void *);
		};
	};
} radio2_tx_config_t;

typedef struct {
	radio2_tx_config_t cfg;
	uint32_t next_ms;
	uint16_t seq;
	uint8_t count, lich;
	bool active, draining, codec_open, ysf_sent_cc;
	uint8_t frame[DSTAR_HEADER_OPENING_BITS];
	uint8_t payload[M17_STREAM_PAYLOAD_BYTES];
} radio2_tx_t;

// Zero-initialize once. Borrowed codec/silence storage lives through release.
// Each accepted step consumes 20 ms at 8 kHz. Modem YSF takes NULL PCM,
// as does the last D-STAR or M17 step after capture stops.
// Retry WAIT with the same block, never catch up by bursting stale audio.
// Set last on the last block. Poll during drain and between inputs for
// timeouts. Abort immediately on retune, revoked permission or route loss.
bool radio2_tx_begin(radio2_tx_t *tx, const radio2_tx_config_t *cfg, uint32_t now);
radio2_tx_result_t radio2_tx_step(radio2_tx_t *tx, uint32_t now, const int16_t pcm[160], bool last);
radio2_tx_result_t radio2_tx_poll(radio2_tx_t *tx, uint32_t now);
void radio2_tx_abort(radio2_tx_t *tx);
// Terminate an active YSF call without pulling another modem word.
radio2_tx_result_t radio2_tx_ysf_end(radio2_tx_t *tx, uint32_t now);

// Dedicated YSF entry points avoid retaining the other transmit codecs.
bool radio2_tx_ysf_begin(radio2_tx_t *tx, const radio2_tx_config_t *cfg, uint32_t now);
radio2_tx_result_t radio2_tx_ysf_step(radio2_tx_t *tx, uint32_t now, bool last);
