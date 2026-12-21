// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// RT-4D AT32 SMS/TNC bridge glue: stock HF6853 0x07 SMS upload -> envelope/router callbacks, plus pure
// outbound SMS payload builders for rt4d_dmr_send_sms_v52. Host-testable; no RTOS, no allocation, no board calls.
#ifndef RFOUNDRY_RT4D_SMS_BRIDGE_H
#define RFOUNDRY_RT4D_SMS_BRIDGE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "baseband_rt4d.h"
#include "rt4d_sms.h"

// Compact bridge result: the router event plus NULL/empty handling. TNC_BAD is reported as INVALID.
typedef enum {
	RT4D_SMS_BRIDGE_NONE = 0,	// nothing routed (missing bridge/upload or empty payload)
	RT4D_SMS_BRIDGE_CLEAR_TEXT,	// plain SMS text passed to text_out
	RT4D_SMS_BRIDGE_SEALED_TEXT,	// decrypted sealed text passed to text_out
	RT4D_SMS_BRIDGE_TNC_PARTIAL,	// TNC fragment accepted, more fragments needed
	RT4D_SMS_BRIDGE_TNC_FRAME,	// complete KISS frame passed to tnc_frame
	RT4D_SMS_BRIDGE_BAD_KEY,	// sealed payload failed auth / key missing / key index mismatch
	RT4D_SMS_BRIDGE_INVALID,	// malformed upload, envelope or TNC fragment
} rt4d_sms_bridge_ev_t;

// Callbacks are optional (NULL fields are skipped). text_out receives clear or decrypted text (an
// unambiguous all-zero-high-byte UTF-16LE payload is decoded to its low bytes; other bytes pass raw);
// tnc_frame receives one complete reassembled KISS frame. Both pointers are only valid for the duration
// of the call.
typedef struct {
	void (*text_out)(void *ctx, const uint8_t *text, size_t len);
	void (*tnc_frame)(void *ctx, const uint8_t *frame, size_t len);
} rt4d_sms_bridge_callbacks_t;

// Bridge state: just the caller-owned two-fragment router (~262 B reassembly buffer + small RX state).
typedef struct {
	rt4d_sms_router_t router;
} rt4d_sms_bridge_t;

void rt4d_sms_bridge_init(rt4d_sms_bridge_t *bridge);

// Route one module->host 0x07 SMS upload. key_index is the expected codeplug key index for sealed payloads
// (0 skips the key-index check); key may be NULL for clear traffic. text_out is invoked for clear/sealed text
// and tnc_frame for a completed KISS frame. Returns the bridge event above.
rt4d_sms_bridge_ev_t rt4d_sms_bridge_receive(rt4d_sms_bridge_t *bridge, const rt4d_bb_sms_t *upload,
					     const uint8_t key[32], uint8_t key_index,
					     const rt4d_sms_bridge_callbacks_t *callbacks, void *ctx);

// Outbound SMS payload builders (pure; output is <= RT4D_SMS_MAX bytes, ready for rt4d_dmr_send_sms_v52).
// Return the SMS payload length or 0 on invalid input / overflow.

// Clear raw text: unmodified bytes with no envelope (standard-SMS interoperable).
size_t rt4d_sms_bridge_build_clear_text(uint8_t *out, size_t cap, const uint8_t *text,
					uint16_t text_len);
// Envelope + sealed text blob (nonce must be unique per key).
size_t rt4d_sms_bridge_build_sealed_text(uint8_t *out, size_t cap, const uint8_t key[32],
					 uint8_t key_index, const uint8_t nonce[8],
					 const uint8_t *text, uint16_t text_len);
// One clear TNC SMS fragment (envelope + TLV fragment carrying a KISS frame slice).
size_t rt4d_sms_bridge_build_tnc(uint8_t *out, size_t cap, uint8_t seq, const uint8_t *kiss,
				 uint16_t len, uint8_t index, uint8_t count);
// One sealed TNC SMS fragment (envelope + sealed TLV fragment).
size_t rt4d_sms_bridge_build_sealed_tnc(uint8_t *out, size_t cap, const uint8_t key[32],
					uint8_t key_index, const uint8_t nonce[8], uint8_t seq,
					const uint8_t *kiss, uint16_t len, uint8_t index, uint8_t count);

#endif
