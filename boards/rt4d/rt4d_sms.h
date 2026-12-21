// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// RT-4D AT32-side SMS envelope: text vs sealed text vs KISS/TNC data over the stock HF6853 SMS pipe
// (docs/spec/rt4d-completion-plan.txt F2). Pure host-testable codec; no RTOS or board calls.
#ifndef RFOUNDRY_RT4D_SMS_H
#define RFOUNDRY_RT4D_SMS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "rt4d_tlv.h"

// Conservative per-SMS payload limit (the HF6853 manual's Msg field; our long-SMS buffer is 145).
#define RT4D_SMS_MAX		145u
// Envelope header: 'R' 'F' 'S' 0x01 + one type byte. Clear text never starts with this binary magic.
#define RT4D_SMS_MAGIC_LEN	4u
#define RT4D_SMS_HDR_BYTES	5u

// Envelope type (byte 4 after the magic)
#define RT4D_SMS_T_SEALED_TEXT	1u	// dmr_data_crypto sealed text blob
#define RT4D_SMS_T_TNC		2u	// one clear TLV fragment carrying a KISS frame
#define RT4D_SMS_T_SEALED_TNC	3u	// dmr_data_crypto sealed TLV fragment

typedef enum {
	RT4D_SMS_KIND_CLEAR = 0,	// no envelope: normal SMS text for the display/inbox
	RT4D_SMS_KIND_SEALED_TEXT,	// envelope + sealed text blob
	RT4D_SMS_KIND_TNC,		// envelope + clear TLV fragment
	RT4D_SMS_KIND_SEALED_TNC,	// envelope + sealed TLV fragment
	RT4D_SMS_KIND_INVALID,		// envelope magic/type but malformed length
} rt4d_sms_kind_t;

// Classify an SMS payload received from the module.
rt4d_sms_kind_t rt4d_sms_inspect(const uint8_t *msg, uint16_t len);
// True when the payload starts with the RF envelope magic (any type/length).
bool rt4d_sms_is_envelope(const uint8_t *msg, uint16_t len);

// Maximum clear text bytes one sealed-text SMS can carry (RT4D_SMS_MAX - header - crypto overhead).
#define RT4D_SMS_SEALED_TEXT_MAX	(RT4D_SMS_MAX - RT4D_SMS_HDR_BYTES - 19u)

// Build an envelope + sealed text SMS. Returns the SMS payload length, 0 on invalid/overflow.
// text is the UTF-8/plain text bytes the far end will show; nonce must be unique per key.
size_t rt4d_sms_seal_text(uint8_t *out, size_t cap, const uint8_t key[32], uint8_t key_index,
			  const uint8_t nonce[8], const uint8_t *text, uint16_t text_len);

// Open a sealed-text SMS: verify/decrypt into text_out. False for malformed, wrong key or bad tag.
bool rt4d_sms_open_text(const uint8_t *msg, uint16_t len, const uint8_t key[32],
			uint8_t *text_out, size_t cap, size_t *text_len);

// Maximum KISS bytes one TNC SMS fragment can carry (TLV header+CRC plus the envelope).
#define RT4D_SMS_TNC_FRAG_MAX	(RT4D_SMS_MAX - RT4D_SMS_HDR_BYTES - RT4D_TLV_OVERHEAD)
#define RT4D_SMS_TNC_MAX	((uint16_t)RT4D_SMS_TNC_FRAG_MAX * RT4D_TLV_FRAG_MAX)

// Fragment count for a KISS frame of len bytes; 0 when len is 0 or needs more than RT4D_TLV_FRAG_MAX fragments.
uint8_t rt4d_sms_tnc_count(uint16_t len);

// Build one clear TNC SMS fragment (envelope + TLV fragment of type RT4D_TLV_KISS_FRAME).
size_t rt4d_sms_tnc_build(uint8_t *out, size_t cap, uint8_t seq, const uint8_t *kiss,
			  uint16_t len, uint8_t index, uint8_t count);

// Parse a clear TNC SMS into its TLV fragment (validates the envelope and TLV CRC).
bool rt4d_sms_tnc_parse(const uint8_t *msg, uint16_t len, rt4d_tlv_frag_t *frag);

// ~Same for a sealed TNC fragment: plaintext is the TLV fragment bytes (sealed blob inside the envelope).
size_t rt4d_sms_seal_tnc(uint8_t *out, size_t cap, const uint8_t key[32], uint8_t key_index,
			 const uint8_t nonce[8], uint8_t seq, const uint8_t *kiss, uint16_t len,
			 uint8_t index, uint8_t count);
bool rt4d_sms_open_tnc(const uint8_t *msg, uint16_t len, const uint8_t key[32],
		       uint8_t *tlv_out, size_t cap, size_t *tlv_len);

// Router: one call per received SMS, with a TNC reassembly state. Text goes to the display/inbox; complete TNC
// frames are returned for the KISS TNC. The router buffer is caller-owned (one per radio).
typedef enum {
	RT4D_SMS_EV_NONE = 0,		// nothing to route
	RT4D_SMS_EV_CLEAR_TEXT,		// msg is plain SMS text: display it directly
	RT4D_SMS_EV_SEALED_TEXT,	// text_out/text_len holds the decrypted text
	RT4D_SMS_EV_BAD_KEY,		// sealed payload failed authentication / key missing
	RT4D_SMS_EV_TNC_PARTIAL,	// TNC fragment accepted, more fragments needed
	RT4D_SMS_EV_TNC_FRAME,		// complete KISS frame at *tnc_frame, length *tnc_len
	RT4D_SMS_EV_TNC_BAD,		// malformed/oversize TNC fragment
	RT4D_SMS_EV_INVALID,		// malformed envelope
} rt4d_sms_ev_t;

// The router keeps at most two SMS fragments (~262 B) for a KISS frame: the finished RT-4D image has under 1 KB of
// spare RAM, so a full 16-fragment (2 KB) reassembly buffer would not fit. Larger KISS frames can go through
// rt4d_sms_route's caller or an external scratch buffer.
#define RT4D_SMS_TNC_ROUTER_FRAGS	2u
#define RT4D_SMS_TNC_ROUTER_BUF	(RT4D_SMS_TNC_FRAG_MAX * RT4D_SMS_TNC_ROUTER_FRAGS)

typedef struct {
	uint8_t tnc_buf[RT4D_SMS_TNC_ROUTER_BUF];
	rt4d_tlv_rx_t tnc_rx;
	bool tnc_inited;
} rt4d_sms_router_t;

void rt4d_sms_router_init(rt4d_sms_router_t *r);
rt4d_sms_ev_t rt4d_sms_route(rt4d_sms_router_t *r, const uint8_t *msg, uint16_t len,
			     const uint8_t key[32], uint8_t *text_out, size_t text_cap, size_t *text_len,
			     const uint8_t **tnc_frame, size_t *tnc_len);

#endif
