// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// RT-4D AT32-side SMS envelope codec (host-testable).
#include "rt4d_sms.h"

#include <string.h>

#include "dmr_data_crypto.h"

static const uint8_t sms_magic[RT4D_SMS_MAGIC_LEN] = { 'R', 'F', 'S', 0x01u };

bool rt4d_sms_is_envelope(const uint8_t *msg, uint16_t len)
{
	return msg != NULL && len >= RT4D_SMS_MAGIC_LEN &&
	       memcmp(msg, sms_magic, RT4D_SMS_MAGIC_LEN) == 0;
}

rt4d_sms_kind_t rt4d_sms_inspect(const uint8_t *msg, uint16_t len)
{
	if (msg == NULL || len == 0u) {
		return RT4D_SMS_KIND_INVALID;
	}
	if (len < RT4D_SMS_MAGIC_LEN || memcmp(msg, sms_magic, RT4D_SMS_MAGIC_LEN) != 0) {
		return RT4D_SMS_KIND_CLEAR;
	}
	if (len < RT4D_SMS_HDR_BYTES) {
		return RT4D_SMS_KIND_INVALID;
	}
	switch (msg[4]) {
	case RT4D_SMS_T_SEALED_TEXT:
		return len >= RT4D_SMS_HDR_BYTES + RT4D_DATA_OVERHEAD ? RT4D_SMS_KIND_SEALED_TEXT :
		       RT4D_SMS_KIND_INVALID;
	case RT4D_SMS_T_TNC:
		return len >= RT4D_SMS_HDR_BYTES + RT4D_TLV_OVERHEAD ? RT4D_SMS_KIND_TNC :
		       RT4D_SMS_KIND_INVALID;
	case RT4D_SMS_T_SEALED_TNC:
		return len >= RT4D_SMS_HDR_BYTES + RT4D_DATA_OVERHEAD + RT4D_TLV_OVERHEAD ?
		       RT4D_SMS_KIND_SEALED_TNC : RT4D_SMS_KIND_INVALID;
	default:
		return RT4D_SMS_KIND_INVALID;
	}
}

size_t rt4d_sms_seal_text(uint8_t *out, size_t cap, const uint8_t key[32], uint8_t key_index,
			  const uint8_t nonce[8], const uint8_t *text, uint16_t text_len)
{
	if (out == NULL || key == NULL || nonce == NULL || (text == NULL && text_len != 0u) ||
	    text_len > RT4D_SMS_SEALED_TEXT_MAX) {
		return 0u;
	}
	size_t need = RT4D_SMS_HDR_BYTES + (size_t)text_len + 19u;
	if (cap < need || need > RT4D_SMS_MAX) {
		return 0u;
	}
	memcpy(out, sms_magic, RT4D_SMS_MAGIC_LEN);
	out[4] = RT4D_SMS_T_SEALED_TEXT;
	size_t n = rt4d_data_seal(out + RT4D_SMS_HDR_BYTES, cap - RT4D_SMS_HDR_BYTES,
				  key, key_index, nonce, text, text_len);
	return n != 0u && RT4D_SMS_HDR_BYTES + n <= RT4D_SMS_MAX ? RT4D_SMS_HDR_BYTES + n : 0u;
}

bool rt4d_sms_open_text(const uint8_t *msg, uint16_t len, const uint8_t key[32],
			uint8_t *text_out, size_t cap, size_t *text_len)
{
	if (rt4d_sms_inspect(msg, len) != RT4D_SMS_KIND_SEALED_TEXT || key == NULL ||
	    text_out == NULL) {
		return false;
	}
	return rt4d_data_open(text_out, cap, key, msg + RT4D_SMS_HDR_BYTES,
			      (size_t)len - RT4D_SMS_HDR_BYTES, text_len);
}

uint8_t rt4d_sms_tnc_count(uint16_t len)
{
	if (len == 0u || len > RT4D_SMS_TNC_MAX) {
		return 0u;
	}
	return (uint8_t)((len + RT4D_SMS_TNC_FRAG_MAX - 1u) / RT4D_SMS_TNC_FRAG_MAX);
}

static size_t build_tnc_payload(uint8_t *out, size_t cap, uint8_t seq, const uint8_t *kiss,
				uint16_t len, uint8_t index, uint8_t count)
{
	uint8_t tlv[RT4D_SMS_MAX];
	uint8_t chunk = (len + count - 1u) / count;	// equal slices keep rt4d_tlv_rx_ingest's exact layout
	uint16_t off = (uint16_t)(index * chunk);
	if (out == NULL || kiss == NULL || count == 0u || count > RT4D_TLV_FRAG_MAX || index >= count ||
	    off >= len) {
		return 0u;
	}
	uint16_t plen = (uint16_t)(len - off);
	if (plen > chunk) {
		plen = chunk;
	}
	if (plen == 0u || plen > RT4D_SMS_TNC_FRAG_MAX) {
		return 0u;
	}
	size_t n = rt4d_tlv_build_fragment(tlv, sizeof(tlv), RT4D_TLV_KISS_FRAME, seq,
					  kiss + off, plen, len, index, count);
	if (n == 0u || RT4D_SMS_HDR_BYTES + n > cap || RT4D_SMS_HDR_BYTES + n > RT4D_SMS_MAX) {
		return 0u;
	}
	memcpy(out, sms_magic, RT4D_SMS_MAGIC_LEN);
	out[4] = RT4D_SMS_T_TNC;
	memcpy(out + RT4D_SMS_HDR_BYTES, tlv, n);
	return RT4D_SMS_HDR_BYTES + n;
}

size_t rt4d_sms_tnc_build(uint8_t *out, size_t cap, uint8_t seq, const uint8_t *kiss,
			  uint16_t len, uint8_t index, uint8_t count)
{
	if (count == 0u || count != rt4d_sms_tnc_count(len)) {
		return 0u;
	}
	return build_tnc_payload(out, cap, seq, kiss, len, index, count);
}

bool rt4d_sms_tnc_parse(const uint8_t *msg, uint16_t len, rt4d_tlv_frag_t *frag)
{
	if (rt4d_sms_inspect(msg, len) != RT4D_SMS_KIND_TNC || frag == NULL) {
		return false;
	}
	return rt4d_tlv_parse(msg + RT4D_SMS_HDR_BYTES, (size_t)len - RT4D_SMS_HDR_BYTES, frag);
}

size_t rt4d_sms_seal_tnc(uint8_t *out, size_t cap, const uint8_t key[32], uint8_t key_index,
			 const uint8_t nonce[8], uint8_t seq, const uint8_t *kiss, uint16_t len,
			 uint8_t index, uint8_t count)
{
	uint8_t tlv[RT4D_SMS_MAX];
	uint8_t chunk;
	uint16_t off, plen;
	size_t n;

	if (count == 0u || count > RT4D_TLV_FRAG_MAX || count != rt4d_sms_tnc_count(len) ||
	    kiss == NULL || key == NULL || nonce == NULL || out == NULL) {
		return 0u;
	}
	chunk = (uint8_t)((len + count - 1u) / count);
	off = (uint16_t)(index * chunk);
	if (index >= count || off >= len) {
		return 0u;
	}
	plen = (uint16_t)(len - off);
	if (plen > chunk) {
		plen = chunk;
	}
	n = rt4d_tlv_build_fragment(tlv, sizeof(tlv), RT4D_TLV_KISS_FRAME, seq, kiss + off, plen, len,
				    index, count);
	if (n == 0u || RT4D_SMS_HDR_BYTES + n + 19u > cap || RT4D_SMS_HDR_BYTES + n + 19u > RT4D_SMS_MAX) {
		return 0u;
	}
	memcpy(out, sms_magic, RT4D_SMS_MAGIC_LEN);
	out[4] = RT4D_SMS_T_SEALED_TNC;
	size_t sn = rt4d_data_seal(out + RT4D_SMS_HDR_BYTES, cap - RT4D_SMS_HDR_BYTES, key, key_index,
				   nonce, tlv, (size_t)n);
	return sn != 0u ? RT4D_SMS_HDR_BYTES + sn : 0u;
}

bool rt4d_sms_open_tnc(const uint8_t *msg, uint16_t len, const uint8_t key[32],
		       uint8_t *tlv_out, size_t cap, size_t *tlv_len)
{
	if (rt4d_sms_inspect(msg, len) != RT4D_SMS_KIND_SEALED_TNC || key == NULL || tlv_out == NULL) {
		return false;
	}
	return rt4d_data_open(tlv_out, cap, key, msg + RT4D_SMS_HDR_BYTES,
			      (size_t)len - RT4D_SMS_HDR_BYTES, tlv_len);
}

void rt4d_sms_router_init(rt4d_sms_router_t *r)
{
	if (r == NULL) {
		return;
	}
	memset(r, 0, sizeof(*r));
	rt4d_tlv_rx_init(&r->tnc_rx, r->tnc_buf, sizeof(r->tnc_buf));
	r->tnc_inited = true;
}

static rt4d_sms_ev_t tnc_ingest(rt4d_sms_router_t *r, const uint8_t *tlv, size_t tlen,
				const uint8_t **tnc_frame, size_t *tnc_len)
{
	rt4d_tlv_frag_t f;

	if (r == NULL || !r->tnc_inited || !rt4d_tlv_parse(tlv, tlen, &f) ||
	    f.type != RT4D_TLV_KISS_FRAME) {
		return RT4D_SMS_EV_TNC_BAD;
	}
	int got = rt4d_tlv_rx_ingest(&r->tnc_rx, tlv, tlen);
	if (got < 0) {
		return RT4D_SMS_EV_TNC_BAD;
	}
	if (got == 1) {
		if (tnc_frame != NULL) {
			*tnc_frame = r->tnc_buf;
		}
		if (tnc_len != NULL) {
			*tnc_len = r->tnc_rx.total_len;
		}
		rt4d_tlv_rx_init(&r->tnc_rx, r->tnc_buf, sizeof(r->tnc_buf));	// ready for the next frame
		return RT4D_SMS_EV_TNC_FRAME;
	}
	return RT4D_SMS_EV_TNC_PARTIAL;
}

__attribute__((noinline)) rt4d_sms_ev_t rt4d_sms_route(rt4d_sms_router_t *r, const uint8_t *msg, uint16_t len,
			     const uint8_t key[32], uint8_t *text_out, size_t text_cap, size_t *text_len,
			     const uint8_t **tnc_frame, size_t *tnc_len)
{
	rt4d_sms_kind_t kind = rt4d_sms_inspect(msg, len);

	if (text_len != NULL) {
		*text_len = 0u;
	}
	if (tnc_frame != NULL) {
		*tnc_frame = NULL;
	}
	if (tnc_len != NULL) {
		*tnc_len = 0u;
	}
	if (kind == RT4D_SMS_KIND_CLEAR) {
		return RT4D_SMS_EV_CLEAR_TEXT;
	}
	if (kind == RT4D_SMS_KIND_SEALED_TEXT) {
		if (key == NULL || text_out == NULL ||
		    !rt4d_sms_open_text(msg, len, key, text_out, text_cap, text_len)) {
			return RT4D_SMS_EV_BAD_KEY;
		}
		return RT4D_SMS_EV_SEALED_TEXT;
	}
	if (kind == RT4D_SMS_KIND_TNC) {
		return tnc_ingest(r, msg + RT4D_SMS_HDR_BYTES, (size_t)len - RT4D_SMS_HDR_BYTES,
				  tnc_frame, tnc_len);
	}
	if (kind == RT4D_SMS_KIND_SEALED_TNC) {
		uint8_t tlv[RT4D_SMS_MAX];
		size_t tlen = 0;
		if (key == NULL || !rt4d_sms_open_tnc(msg, len, key, tlv, sizeof(tlv), &tlen)) {
			return RT4D_SMS_EV_BAD_KEY;
		}
		return tnc_ingest(r, tlv, tlen, tnc_frame, tnc_len);
	}
	return RT4D_SMS_EV_INVALID;
}
