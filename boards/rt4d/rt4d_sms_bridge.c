// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// RT-4D AT32 SMS/TNC bridge glue (host-testable): upload -> router callbacks and outbound payload builders.
#include "rt4d_sms_bridge.h"

#include <string.h>

void rt4d_sms_bridge_init(rt4d_sms_bridge_t *bridge)
{
	if (bridge == NULL) {
		return;
	}
	rt4d_sms_router_init(&bridge->router);
}

// Stock manual 0x07 text is UTF-16LE with an ASCII/Latin-1 low byte. Only convert an
// unambiguous all-zero-high-byte even payload; all other raw bytes pass through unchanged
// as clear/binary text.
static bool sms_text_is_utf16le(const uint8_t *in, size_t len)
{
	if (in == NULL || len < 2u || (len & 1u) != 0u) {
		return false;
	}
	for (size_t i = 1u; i < len; i += 2u) {
		if (in[i] != 0u) {
			return false;
		}
	}
	return true;
}

static size_t sms_text_decode_utf16le(const uint8_t *in, size_t len, uint8_t *out, size_t cap)
{
	size_t n = 0u;

	if (out == NULL || cap == 0u) {
		return 0u;
	}
	for (size_t i = 0u; i + 1u < len && n < cap; i += 2u) {
		uint8_t c = in[i];
		if (c == 0u) {
			break;	// NUL code unit terminates the text
		}
		out[n++] = c;
	}
	return n;
}

static bool sealed_key_ok(rt4d_sms_kind_t kind, const uint8_t *msg, uint16_t len, const uint8_t key[32],
			  uint8_t key_index)
{
	if (kind != RT4D_SMS_KIND_SEALED_TEXT && kind != RT4D_SMS_KIND_SEALED_TNC) {
		return true;
	}
	if (key == NULL || len < RT4D_SMS_HDR_BYTES + 2u) {
		return false;
	}
	/* Sealed blob: [version, key_index, algorithm, nonce...]; inspect() already checked the minimum length. */
	return key_index == 0u || msg[RT4D_SMS_HDR_BYTES + 1u] == key_index;
}

__attribute__((noinline)) rt4d_sms_bridge_ev_t rt4d_sms_bridge_receive(rt4d_sms_bridge_t *bridge, const rt4d_bb_sms_t *upload,
					     const uint8_t key[32], uint8_t key_index,
					     const rt4d_sms_bridge_callbacks_t *callbacks, void *ctx)
{
	uint8_t text[RT4D_SMS_SEALED_TEXT_MAX];
	const uint8_t *frame = NULL;
	size_t text_len = 0, frame_len = 0;
	rt4d_sms_ev_t ev;

	if (bridge == NULL || upload == NULL || upload->len == 0u) {
		return RT4D_SMS_BRIDGE_NONE;
	}
	if (upload->len > RT4D_BB_SMS_MAX) {
		return RT4D_SMS_BRIDGE_INVALID;
	}
	rt4d_sms_kind_t kind = rt4d_sms_inspect(upload->data, upload->len);
	if (!sealed_key_ok(kind, upload->data, upload->len, key, key_index)) {
		return RT4D_SMS_BRIDGE_BAD_KEY;
	}
	ev = rt4d_sms_route(&bridge->router, upload->data, upload->len, key, text, sizeof(text), &text_len,
			    &frame, &frame_len);
	switch (ev) {
	case RT4D_SMS_EV_CLEAR_TEXT:
		if (callbacks != NULL && callbacks->text_out != NULL) {
			if (sms_text_is_utf16le(upload->data, upload->len)) {
				size_t dn = sms_text_decode_utf16le(upload->data, upload->len, text, sizeof(text));
				callbacks->text_out(ctx, text, dn);
			} else {
				callbacks->text_out(ctx, upload->data, upload->len);
			}
		}
		return RT4D_SMS_BRIDGE_CLEAR_TEXT;
	case RT4D_SMS_EV_SEALED_TEXT:
		if (callbacks != NULL && callbacks->text_out != NULL) {
			if (sms_text_is_utf16le(text, text_len)) {
				text_len = sms_text_decode_utf16le(text, text_len, text, sizeof(text));
			}
			callbacks->text_out(ctx, text, text_len);
		}
		return RT4D_SMS_BRIDGE_SEALED_TEXT;
	case RT4D_SMS_EV_TNC_PARTIAL:
		return RT4D_SMS_BRIDGE_TNC_PARTIAL;
	case RT4D_SMS_EV_TNC_FRAME:
		if (callbacks != NULL && callbacks->tnc_frame != NULL) {
			callbacks->tnc_frame(ctx, frame, frame_len);
		}
		return RT4D_SMS_BRIDGE_TNC_FRAME;
	case RT4D_SMS_EV_BAD_KEY:
		return RT4D_SMS_BRIDGE_BAD_KEY;
	case RT4D_SMS_EV_INVALID:
	case RT4D_SMS_EV_TNC_BAD:
		return RT4D_SMS_BRIDGE_INVALID;
	case RT4D_SMS_EV_NONE:
	default:
		return RT4D_SMS_BRIDGE_NONE;
	}
}

size_t rt4d_sms_bridge_build_clear_text(uint8_t *out, size_t cap, const uint8_t *text, uint16_t text_len)
{
	if (out == NULL || text == NULL || text_len == 0u || text_len > RT4D_SMS_MAX || cap < (size_t)text_len) {
		return 0u;
	}
	memcpy(out, text, text_len);
	return (size_t)text_len;
}

size_t rt4d_sms_bridge_build_sealed_text(uint8_t *out, size_t cap, const uint8_t key[32],
					 uint8_t key_index, const uint8_t nonce[8], const uint8_t *text,
					 uint16_t text_len)
{
	return rt4d_sms_seal_text(out, cap, key, key_index, nonce, text, text_len);
}

size_t rt4d_sms_bridge_build_tnc(uint8_t *out, size_t cap, uint8_t seq, const uint8_t *kiss, uint16_t len,
				 uint8_t index, uint8_t count)
{
	return rt4d_sms_tnc_build(out, cap, seq, kiss, len, index, count);
}

size_t rt4d_sms_bridge_build_sealed_tnc(uint8_t *out, size_t cap, const uint8_t key[32], uint8_t key_index,
					const uint8_t nonce[8], uint8_t seq, const uint8_t *kiss, uint16_t len,
					uint8_t index, uint8_t count)
{
	return rt4d_sms_seal_tnc(out, cap, key, key_index, nonce, seq, kiss, len, index, count);
}
