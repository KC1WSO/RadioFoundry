// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
//
// Test-only RT-4D synthetic TX encoder/framer capture into a RAM ring. See tx_sink.h.
// All called functions are pure protocol/encoder code; no board UART, baseband,
// radio, RF, PA, PTT, tx(), call-start or 0x06 symbol is referenced here.
#if defined(RT4D_TX_SINK_TEST) && RT4D_TX_SINK_TEST

#include "tx_sink.h"

#include <string.h>

#include "dmr/ambe/ambeFec.h"
#include "dstar/dstar.h"
#include "m17/m17.h"
#include "nxdn/nxdn.h"
#include "p25/p25.h"
#include "ysf/ysf.h"

static uint8_t s_ring[RT4D_TX_SINK_RING_BYTES];
static uint32_t s_head, s_tail, s_used;
static rt4d_tx_sink_entry_t s_meta[RT4D_TX_SINK_MAX_CAPTURES];
static uint8_t s_meta_head, s_meta_tail, s_count;
static uint32_t s_seq, s_dropped;
// Single-caller test build scratch; avoids putting the 1024-byte frame buffer on a task stack.
static uint8_t s_work[RT4D_TX_SINK_MAX_FRAME];

static uint32_t crc32_ieee(const uint8_t *data, uint16_t len)
{
	uint32_t crc = 0xFFFFFFFFu;

	for (uint16_t i = 0u; i < len; i++) {
		crc ^= data[i];
		for (unsigned b = 0u; b < 8u; b++) {
			crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
		}
	}
	return crc ^ 0xFFFFFFFFu;
}

static uint8_t pattern_bit(uint32_t seed, uint32_t tag, uint32_t n)
{
	uint32_t v = seed * 2654435761u + tag * 40503u + n * 17u + 0x5A17u;

	return (uint8_t)((v >> 7) & 1u);
}

static void pattern_bits(uint8_t *out, size_t nbits, uint32_t seed, uint32_t tag)
{
	for (size_t i = 0u; i < nbits; i++) {
		out[i] = pattern_bit(seed, tag, (uint32_t)i);
	}
}

static void pattern_bytes(uint8_t *out, size_t nbytes, uint32_t seed, uint32_t tag)
{
	for (size_t i = 0u; i < nbytes; i++) {
		uint32_t v = seed * 2246822519u + tag * 3266489917u + (uint32_t)i * 374761393u + 0x9E3779B9u;

		out[i] = (uint8_t)(v >> 16);
	}
}

static uint16_t capture_dmr(uint8_t *out, uint16_t cap, uint32_t seed)
{
	uint8_t frames[3][AMBE_FRAME_BYTES];
	uint8_t bits[AMBE_PARAM_BITS];

	if (cap < AMBE_BURST_BYTES) {
		return 0u;
	}
	for (unsigned f = 0u; f < 3u; f++) {
		pattern_bits(bits, AMBE_PARAM_BITS, seed, 10u + f);
		ambeFecEncode(bits, frames[f]);
	}
	ambeBurstJoin(frames, out);
	return AMBE_BURST_BYTES;
}

static uint16_t capture_p25(uint8_t *out, uint16_t cap, uint32_t seed)
{
	p25_call_tx_t tx;
	p25_lc_t lc;
	uint8_t imbe[P25_IMBE_BYTES];
	uint16_t first, n, off = 0u;

	memset(&lc, 0, sizeof(lc));
	lc.lcf = P25_LCF_GROUP;
	lc.tgid = 0x1234u;
	lc.src = 0x123456u;
	p25_call_tx_begin(&tx, P25_NAC_DEFAULT, &lc, P25_SS_TALKAROUND);
	n = p25_call_tx_ready(&tx, &first);
	if (first != 0u || n != P25_HDU_SYMS || cap < (uint16_t)((P25_HDU_SYMS + P25_LDU_SYMS) / 4u)) {
		p25_call_tx_clear(&tx);
		return 0u;
	}
	memcpy(out + off, tx.unit, P25_HDU_SYMS / 4u);
	off = (uint16_t)(off + P25_HDU_SYMS / 4u);
	p25_call_tx_sent(&tx, n);
	if (!p25_call_tx_wants_voice(&tx)) {
		p25_call_tx_clear(&tx);
		return 0u;
	}
	for (unsigned f = 0u; f < P25_VOICE_FRAMES; f++) {
		pattern_bytes(imbe, sizeof(imbe), seed, 30u + f);
		p25_call_tx_voice(&tx, imbe);
	}
	n = p25_call_tx_ready(&tx, &first);
	if (first != 0u || n != P25_LDU_SYMS) {
		p25_call_tx_clear(&tx);
		return 0u;
	}
	memcpy(out + off, tx.unit, P25_LDU_SYMS / 4u);
	off = (uint16_t)(off + P25_LDU_SYMS / 4u);
	p25_call_tx_clear(&tx);
	return off;
}

static uint16_t capture_nxdn(uint8_t *out, uint16_t cap, uint32_t seed)
{
	nxdn_call_tx_t tx;
	nxdn_vcall_t v;
	uint8_t ehr[NXDN_EHR_BYTES];
	uint16_t first, n, off = 0u;

	if (cap < 102u) {
		return 0u;
	}
	memset(&v, 0, sizeof(v));
	v.msg = NXDN_MSG_VCALL;
	v.call_type = NXDN_CALL_GROUP;
	v.voice_opt = NXDN_VOICE_4800_EHR;
	v.src = 0x1234u;
	v.dst = 0x5678u;
	v.cipher = NXDN_CIPHER_NONE;
	nxdn_call_tx_begin(&tx, &v, 1u, NXDN_DIR_INBOUND, false);
	n = nxdn_call_tx_ready(&tx, &first);
	if (first != 0u || n != NXDN_PREAMBLE_SYMS) {
		return 0u;
	}
	memcpy(out + off, nxdn_call_tx_syms(&tx), NXDN_PREAMBLE_SYMS / 4u);
	off = (uint16_t)(off + NXDN_PREAMBLE_SYMS / 4u);
	nxdn_call_tx_sent(&tx, n);
	n = nxdn_call_tx_ready(&tx, &first);
	if (first != 0u || n != NXDN_FRAME_SYMS) {
		return 0u;
	}
	memcpy(out + off, nxdn_call_tx_syms(&tx), NXDN_FRAME_BYTES);
	off = (uint16_t)(off + NXDN_FRAME_BYTES);
	nxdn_call_tx_sent(&tx, n);
	for (unsigned f = 0u; f < NXDN_VOICE_FRAMES; f++) {
		pattern_bytes(ehr, sizeof(ehr), seed, 40u + f);
		if (!nxdn_call_tx_voice(&tx, ehr)) {
			return 0u;
		}
	}
	n = nxdn_call_tx_ready(&tx, &first);
	if (first != 0u || n != NXDN_FRAME_SYMS) {
		return 0u;
	}
	memcpy(out + off, nxdn_call_tx_syms(&tx), NXDN_FRAME_BYTES);
	off = (uint16_t)(off + NXDN_FRAME_BYTES);
	return off;
}

static uint16_t capture_ysf(uint8_t *out, uint16_t cap, uint32_t seed)
{
	ysf_fich_fields_t fields;
	uint8_t dch[YSF_DCH200_DATA_BITS];
	uint8_t voice[YSF_MAX_VOICE_BLOCKS][YSF_HALFRATE_VOICE_BITS];
	uint8_t frame[YSF_FRAME_BITS];

	if (cap < YSF_FRAME_BITS) {
		return 0u;
	}
	memset(&fields, 0, sizeof(fields));
	fields.fi = YSF_FI_HEADER;
	fields.cs = YSF_CS_ASSIGN_123;
	fields.bt = 1u;
	fields.ft = 1u;
	fields.sql = 1u;
	pattern_bits(dch, sizeof(dch), seed, 50u);
	for (unsigned b = 0u; b < YSF_MAX_VOICE_BLOCKS; b++) {
		pattern_bits(voice[b], sizeof(voice[b]), seed, 51u + b);
	}
	if (ysf_frame_build_cc_type2(frame, &fields, dch, voice) != YSF_OK) {
		return 0u;
	}
	memcpy(out, frame, YSF_FRAME_BITS);
	return YSF_FRAME_BITS;
}

static uint16_t capture_m17(uint8_t *out, uint16_t cap, uint32_t seed)
{
	m17_lsf_t lsf;
	m17_type_t ty;
	uint8_t payload[M17_STREAM_PAYLOAD_BYTES];
	m17_tx_config_t cfg;
	size_t need = 0u, got = 0u;

	memset(&lsf, 0, sizeof(lsf));
	if (m17_address_encode("N0CALL", lsf.dst) != M17_OK ||
	    m17_address_encode("W1AW", lsf.src) != M17_OK) {
		return 0u;
	}
	memset(&ty, 0, sizeof(ty));
	ty.stream_mode = true;
	ty.data_type = M17_DATA_VOICE;
	ty.enc_type = M17_ENC_NONE;
	ty.meta_type = M17_META_TEXT;
	lsf.type = m17_type_encode(&ty);
	memcpy(lsf.meta, "RT4D TX SINK", 12u);
	pattern_bytes(payload, sizeof(payload), seed, 60u);
	memset(&cfg, 0, sizeof(cfg));
	cfg.lsf = &lsf;
	cfg.payloads = payload;
	cfg.frame_count = 1u;
	cfg.start_seq = 0u;
	cfg.end_of_stream = true;
	cfg.preamble_symbols = M17_TX_DEFAULT_PREAMBLE_SYMBOLS;
	if (m17_tx_byte_count(&cfg, &need) != M17_OK || need > cap ||
	    m17_tx_build_bytes(&cfg, out, cap, &got) != M17_OK || got != need) {
		return 0u;
	}
	return (uint16_t)got;
}

static uint16_t capture_dstar(uint8_t *out, uint16_t cap, uint32_t seed)
{
	dstar_header h;
	dstar_tx_frame frame;
	size_t nbits = 0u;

	if (cap < 1024u) {
		return 0u;
	}
	dstar_header_init(&h);
	h.flags[0] = DSTAR_FLAG1_REPEATER;
	memcpy(h.rpt2, "K5TIT B", 7u);
	memcpy(h.rpt1, "K5TIT A", 7u);
	memcpy(h.ur, "CQCQCQ", 6u);
	memcpy(h.my, "W1ABC", 5u);
	memset(&frame, 0, sizeof(frame));
	pattern_bits(frame.voice, sizeof(frame.voice), seed, 70u);
	pattern_bytes(frame.data, sizeof(frame.data), seed, 71u);
	if (dstar_tx_build_transmission(&h, &frame, 1u, NULL, out, cap, &nbits) != DSTAR_OK ||
	    nbits == 0u || nbits > cap) {
		return 0u;
	}
	return (uint16_t)nbits;
}

bool rt4d_tx_sink_capture_mode(uint8_t mode, uint32_t seed)
{
	uint8_t bits = 0u;
	uint16_t len;

	switch (mode) {
	case RT4D_TX_SINK_MODE_DMR:
		len = capture_dmr(s_work, sizeof(s_work), seed);
		break;
	case RT4D_TX_SINK_MODE_P25:
		len = capture_p25(s_work, sizeof(s_work), seed);
		break;
	case RT4D_TX_SINK_MODE_NXDN:
		len = capture_nxdn(s_work, sizeof(s_work), seed);
		break;
	case RT4D_TX_SINK_MODE_YSF:
		bits = 1u;
		len = capture_ysf(s_work, sizeof(s_work), seed);
		break;
	case RT4D_TX_SINK_MODE_M17:
		len = capture_m17(s_work, sizeof(s_work), seed);
		break;
	case RT4D_TX_SINK_MODE_DSTAR:
		bits = 1u;
		len = capture_dstar(s_work, sizeof(s_work), seed);
		break;
	default:
		// FM and unknown modes fail closed: no FM encoder in this test-only path.
		s_dropped++;
		return false;
	}
	if (len == 0u || len > RT4D_TX_SINK_MAX_FRAME ||
	    s_used + len > RT4D_TX_SINK_RING_BYTES || s_count >= RT4D_TX_SINK_MAX_CAPTURES) {
		s_dropped++;
		return false;
	}
	for (uint32_t i = 0u; i < len; i++) {
		s_ring[(s_head + i) % RT4D_TX_SINK_RING_BYTES] = s_work[i];
	}
	s_head = (s_head + len) % RT4D_TX_SINK_RING_BYTES;
	s_used += len;
	rt4d_tx_sink_entry_t e = {
		.mode = mode,
		.bits = bits,
		.len = len,
		.seq = s_seq++,
		.seed = seed,
		.crc32 = crc32_ieee(s_work, len),
	};
	s_meta[s_meta_head] = e;
	s_meta_head = (uint8_t)((s_meta_head + 1u) % RT4D_TX_SINK_MAX_CAPTURES);
	s_count++;
	return true;
}

uint8_t rt4d_tx_sink_capture_all(uint32_t seed)
{
	uint8_t n = 0u;

	for (uint8_t mode = RT4D_TX_SINK_MODE_DMR; mode <= RT4D_TX_SINK_MODE_DSTAR; mode++) {
		if (!rt4d_tx_sink_capture_mode(mode, seed)) {
			return n;
		}
		n++;
	}
	return n;
}

void rt4d_tx_sink_reset(void)
{
	memset(s_ring, 0, sizeof(s_ring));
	memset(s_meta, 0, sizeof(s_meta));
	memset(s_work, 0, sizeof(s_work));
	s_head = s_tail = s_used = 0u;
	s_meta_head = s_meta_tail = s_count = 0u;
	s_seq = s_dropped = 0u;
}

uint8_t rt4d_tx_sink_count(void)
{
	return s_count;
}

uint32_t rt4d_tx_sink_used(void)
{
	return s_used;
}

uint32_t rt4d_tx_sink_dropped(void)
{
	return s_dropped;
}

bool rt4d_tx_sink_pop(rt4d_tx_sink_entry_t *entry, uint8_t *out, uint16_t cap, uint16_t *len_out)
{
	if (entry == NULL || out == NULL || len_out == NULL || s_count == 0u) {
		return false;
	}
	const rt4d_tx_sink_entry_t *e = &s_meta[s_meta_tail];

	if (e->len > cap || e->len > s_used) {
		return false;
	}
	for (uint16_t i = 0u; i < e->len; i++) {
		out[i] = s_ring[(s_tail + i) % RT4D_TX_SINK_RING_BYTES];
	}
	s_tail = (s_tail + e->len) % RT4D_TX_SINK_RING_BYTES;
	s_used -= e->len;
	*entry = *e;
	*len_out = e->len;
	s_meta_tail = (uint8_t)((s_meta_tail + 1u) % RT4D_TX_SINK_MAX_CAPTURES);
	s_count--;
	return true;
}

#endif
