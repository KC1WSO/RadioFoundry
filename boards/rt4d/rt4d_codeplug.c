// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// RT-4D stock codeplug reader (docs/spec/rt4d-codeplug.md). The decode is pure so the host test can exercise it.
#include "rt4d_codeplug.h"

#include <string.h>

#include "dmr_rt4d.h"

#if !defined(RT4D_HOST_TEST)
#include "board.h"
#include "codeplug/codeplug.h"
#include "codeplug/codeplug_modes.h"
#include "codeplug/codeplug_records.h"
#include "codeplug/codeplug_tag.h"
#endif

#if defined(RT4D_HOST_TEST)
bool (*rt4d_host_stock_read_key)(uint16_t index, rt4d_stock_key_t *out);
bool (*rt4d_host_key_load)(uint8_t index, uint8_t record_type, const uint8_t *material, uint8_t material_len);
bool (*rt4d_host_key_clear)(void);
bool (*rt4d_host_cp_dmr_key_plan)(uint32_t rx_hz, uint32_t tx_hz, uint8_t cc, uint8_t slot,
				  bool *keyed, uint8_t *index, uint8_t material[32]);

static bool stock_key_load(uint8_t index, uint8_t record_type, const uint8_t *material, uint8_t material_len)
{
	return rt4d_host_key_load != NULL && rt4d_host_key_load(index, record_type, material, material_len);
}

static bool stock_key_clear(void)
{
	return rt4d_host_key_clear != NULL && rt4d_host_key_clear();
}
#else
#define stock_key_load(index, type, material, len)	rt4d_dmr_key_load((index), (type), (material), (len))
#define stock_key_clear()				rt4d_dmr_key_clear()
#endif

static uint32_t le32(const uint8_t *p)
{
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static uint16_t le16(const uint8_t *p)
{
	return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

bool rt4d_stock_decode(const uint8_t rec[RT4D_STOCK_RECORD], rt4d_stock_channel_t *out)
{
	if (rec == NULL || out == NULL) {
		return false;
	}
	// Blank: all 0xFF, or the zeroed slot an empty write leaves.
	bool all_ff = true, all_00 = true;
	for (uint8_t i = 0; i < 16u; i++) {
		all_ff = all_ff && rec[i] == 0xFFu;
		all_00 = all_00 && rec[i] == 0x00u;
	}
	if (all_ff || all_00) {
		return false;
	}

	uint32_t tx_raw = le32(rec + 5);
	uint32_t rx_raw = le32(rec + 9);
	if (tx_raw == 0u || tx_raw == 0xFFFFFFFFu || rx_raw == 0u || rx_raw == 0xFFFFFFFFu) {
		return false;
	}

	memset(out, 0, sizeof(*out));
	for (uint8_t i = 0; i < 16u; i++) {
		uint8_t c = rec[32u + i];
		if (c == 0xFFu || c == 0x00u) {
			break;
		}
		out->name[i] = (char)c;
	}
	out->tx_hz = tx_raw * 10u;	// record is in 10 Hz units; the wire frame is Hz
	out->rx_hz = rx_raw * 10u;
	out->cc = (uint8_t)((rec[1] >> 4) & 0x0Fu);
	out->slot = (uint8_t)((rec[0] >> 2) & 1u);
	out->power = (uint8_t)((rec[0] >> 1) & 1u);
	out->mode = rec[3];
	out->flag17 = ((rec[2] >> 6) & 1u) != 0u;
	out->tg = (uint16_t)((uint16_t)rec[20] | ((uint16_t)rec[21] << 8));
	out->encrypt_index = le16(rec + 0x14);
	return true;
}

bool rt4d_stock_decode_key(const uint8_t rec[RT4D_STOCK_KEY_RECORD], rt4d_stock_key_t *out)
{
	if (rec == NULL || out == NULL || rec[0] == 0xFFu || rec[0] == 0x00u) {
		return false;
	}
	uint8_t type = rec[1];
	uint8_t len = type == 0u ? 5u : type == 1u ? 16u : type == 2u ? 32u : 0u;
	if (len == 0u) {
		return false;
	}
	memset(out, 0, sizeof(*out));
	out->index = rec[0];
	out->type = type;
	for (uint8_t i = 0; i < 14u; i++) {
		uint8_t c = rec[2u + i];
		if (c == 0xFFu || c == 0x00u) {
			break;
		}
		out->alias[i] = (char)c;
	}
	bool blank = true;
	for (uint8_t i = 0; i < len; i++) {
		out->value[i] = rec[16u + i];
		blank = blank && out->value[i] == 0xFFu;
	}
	if (blank) {
		return false;	// an alias with no key material is not a usable key
	}
	out->value_len = len;
	return true;
}

bool rt4d_stock_read_key(uint16_t index, rt4d_stock_key_t *out)
{
#if defined(RT4D_HOST_TEST)
	if (rt4d_host_stock_read_key != NULL) {
		return rt4d_host_stock_read_key(index, out);
	}
	(void)index;
	(void)out;
	return false;
#else
	uint8_t rec[RT4D_STOCK_KEY_RECORD];
	if (board.flash == NULL || board.flash->read == NULL || index >= RT4D_STOCK_KEY_MAX) {
		return false;
	}
	if (!board.flash->read(RT4D_STOCK_KEY_BASE + (uint32_t)index * RT4D_STOCK_KEY_RECORD, rec, sizeof(rec))) {
		return false;
	}
	return rt4d_stock_decode_key(rec, out);
#endif
}

bool rt4d_stock_read(uint16_t index, rt4d_stock_channel_t *out)
{
#if defined(RT4D_HOST_TEST)
	(void)index;
	(void)out;
	return false;
#else
	uint8_t rec[RT4D_STOCK_RECORD];
	if (board.flash == NULL || board.flash->read == NULL || index >= RT4D_STOCK_MAX) {
		return false;
	}
	if (!board.flash->read(RT4D_STOCK_BASE + (uint32_t)index * RT4D_STOCK_RECORD, rec, sizeof(rec))) {
		return false;
	}
	return rt4d_stock_decode(rec, out);
#endif
}

uint16_t rt4d_stock_count(void)
{
	uint16_t n = 0;
	for (uint16_t i = 0; i < RT4D_STOCK_MAX; i++) {
		rt4d_stock_channel_t ch;
		if (rt4d_stock_read(i, &ch)) {
			n++;
		}
	}
	return n;
}

// Apply a stock channel to the HF6853. The mode byte 1/2/4 in the 0x82 payload is still a bench item, so 1 is used;
// the talkgroup's low byte is what the extracted frame carries.
bool rt4d_dmr_apply_stock(uint16_t index)
{
	rt4d_stock_channel_t ch;
	if (!rt4d_stock_read(index, &ch)) {
		return false;
	}
	rt4d_dmr_channel_t d = {
		.power = ch.power,
		.cc = ch.cc,
		.slot = ch.slot,
		.tx_hz = ch.tx_hz,
		.rx_hz = ch.rx_hz,
		.bw = 1u,
		.has_offset = ch.tx_hz != ch.rx_hz,
		.offset_hz = ch.tx_hz > ch.rx_hz ? ch.tx_hz - ch.rx_hz : ch.rx_hz - ch.tx_hz,
		.flag17 = ch.flag17,
		.tg_low = (uint8_t)ch.tg,
	};
	if (!rt4d_dmr_apply_channel(&d)) {
		return false;
	}
	// The channel record's 1-based key index (bytes 0x14-0x15) selects the encryption key. The stock
	// app uploads that record to the HF6853 with command 0x81 (index, wire type, material) at the end
	// of the channel-load sequence; reproduce that here.
	(void)rt4d_stock_apply_key(&ch);
	return true;
}

bool rt4d_stock_find_air(uint32_t rx_hz, uint32_t tx_hz, uint8_t cc, uint8_t slot,
			 rt4d_stock_channel_t *out)
{
	if (out == NULL) {
		return false;
	}
	for (uint16_t i = 0; i < RT4D_STOCK_MAX; i++) {
		rt4d_stock_channel_t ch;
		if (!rt4d_stock_read(i, &ch)) {
			continue;
		}
		if (ch.rx_hz == rx_hz && ch.tx_hz == tx_hz && ch.cc == cc && ch.slot == slot) {
			*out = ch;
			return true;
		}
	}
	return false;
}

typedef struct {
	bool keyed;
	bool clean;		// no key selected (explicit clear channel): a successful 0x81 clear returns true
	uint8_t index;		// 0x81 upload index (1..255)
	uint8_t material[32];
} rt4d_dmr_key_plan_t;

// Resolve one stock channel to either a usable AES-256 key or an explicit clear. Shared by the query used for
// the 0x82 voice_encryption flag and by the sender, so both always agree.
static void stock_key_plan(const rt4d_stock_channel_t *ch, rt4d_dmr_key_plan_t *plan)
{
	rt4d_stock_key_t key;

	memset(plan, 0, sizeof(*plan));
	if (ch == NULL || ch->encrypt_index == 0u) {
		plan->clean = true;
		return;
	}
	if (ch->encrypt_index > 255u) {
		return;
	}
	if (!rt4d_stock_read_key((uint16_t)(ch->encrypt_index - 1u), &key) || key.type != 2u ||
	    key.value_len != 32u) {
		// RT-4D encryption is AES-256 only: ARC (type 0) and AES-128 (type 1) records are not loaded.
		return;
	}
	plan->keyed = true;
	plan->index = (uint8_t)ch->encrypt_index;
	memcpy(plan->material, key.value, 32u);
	memset(&key, 0, sizeof(key));
}

static bool stock_plan_apply(const rt4d_dmr_key_plan_t *plan)
{
	if (!plan->keyed) {
		bool cleared = stock_key_clear();
		return plan->clean && cleared;
	}
	if (stock_key_load(plan->index, 2u, plan->material, 32u)) {
		return true;
	}
	// Baseband rejected the key: leave the channel clear, never with an older key.
	(void)stock_key_clear();
	return false;
}

bool rt4d_stock_channel_encrypted(const rt4d_stock_channel_t *ch)
{
	rt4d_dmr_key_plan_t plan;
	stock_key_plan(ch, &plan);
	bool keyed = plan.keyed;
	memset(&plan, 0, sizeof(plan));
	return keyed;
}

bool rt4d_stock_apply_key(const rt4d_stock_channel_t *ch)
{
	rt4d_dmr_key_plan_t plan;
	stock_key_plan(ch, &plan);
	bool ok = stock_plan_apply(&plan);
	memset(&plan, 0, sizeof(plan));
	return ok;
}

// Single-use row hint for the second policy check. Never cache key bytes.
// Re-read the record, require the exact air parameters, abort on change.
#if RT4D_FAST && !CONFIG_DMR_AES && !defined(RT4D_HOST_TEST)
static uint16_t clear_row;
#endif
static bool cp_dmr_key_plan(uint32_t rx_hz, uint32_t tx_hz, uint8_t cc, uint8_t slot,
			    rt4d_dmr_key_plan_t *plan)
{
	memset(plan, 0, sizeof(*plan));
#if defined(RT4D_HOST_TEST)
	if (rt4d_host_cp_dmr_key_plan == NULL) {
		return false;
	}
	return rt4d_host_cp_dmr_key_plan(rx_hz, tx_hz, cc, slot, &plan->keyed, &plan->index, plan->material);
#else
	uint16_t count = codeplug_channel_count();
#if RT4D_FAST && !CONFIG_DMR_AES
	clear_row = 0;
#endif
	for (uint16_t n = 1u; n <= count; n++) {
		channel_t ch;
		if (!codeplug_channel(n, &ch)) {
			continue;
		}
		if (ch.mode != RADIO_MODE_DMR || ch.rx_hz != rx_hz || ch.tx_hz != tx_hz ||
		    (ch.color_code & 0x0Fu) != (cc & 0x0Fu) || ch.timeslot != slot) {
			continue;
		}
#if CONFIG_DMR_AES
		if (ch.kind == CODEPLUG_KIND_DMR_AES && ch.aes_ref != 0u && ch.aes_ref <= 256u) {
			codeplug_system_t sy;
			uint8_t hdr[CODEPLUG_SYS_HDR];
			uint8_t key[32];
			uint8_t p[2u + CODEPLUG_TAG_HEAD_MAX];
			if (codeplug_tag_params(n, &ch, p, 2u) >= 2 && p[0] == 0x25u &&
			    (uint16_t)(1u + p[1]) == ch.aes_ref &&
			    codeplug_system(ch.system, &sy, hdr, 0) >= 0 && sy.type == CODEPLUG_SYSTYPE_DMR_AES &&
			    codeplug_traffic_key(ch.system, p[0], p[1], key, sizeof(key)) == (int)sizeof(key)) {
				// 0x81 is 1-based (0 is the clear form). Open-firmware key ID 0 is uploaded at slot 1;
				// a non-zero ID uses its own slot. The PI KID stays p[1] in the core DMR stack.
				plan->index = (uint8_t)(p[1] != 0u ? p[1] : 1u);
				memcpy(plan->material, key, sizeof(key));
				plan->keyed = true;
				memset(key, 0, sizeof(key));
				return true;
			}
			memset(key, 0, sizeof(key));
		}
#endif
		#if RT4D_FAST && !CONFIG_DMR_AES
		clear_row = n;
#endif
		// Plain DMR channel or an AES channel with a missing/invalid key: explicit clear on the matched
		// channel. Returning true stops the caller falling back to another channel's key.
		return true;
	}
	return false;
#endif
}

bool rt4d_cp_dmr_key_encrypted(uint32_t rx_hz, uint32_t tx_hz, uint8_t cc, uint8_t slot, bool *matched)
{
	rt4d_dmr_key_plan_t plan;
	bool m = cp_dmr_key_plan(rx_hz, tx_hz, cc, slot, &plan);
	if (matched != NULL) {
		*matched = m;
	}
	bool keyed = m && plan.keyed;
	memset(&plan, 0, sizeof(plan));
	return keyed;
}

bool rt4d_cp_dmr_key_apply(uint32_t rx_hz, uint32_t tx_hz, uint8_t cc, uint8_t slot)
{
	rt4d_dmr_key_plan_t plan;
	#if RT4D_FAST && !CONFIG_DMR_AES && !defined(RT4D_HOST_TEST)
	uint16_t n = clear_row;
	clear_row = 0;
	channel_t ch;
	if (n) {
		return codeplug_channel(n, &ch) && ch.mode == RADIO_MODE_DMR &&
		       ch.rx_hz == rx_hz && ch.tx_hz == tx_hz && ch.timeslot == slot &&
		       (ch.color_code & 15u) == (cc & 15u) && stock_key_clear();
	}
#endif
	if (!cp_dmr_key_plan(rx_hz, tx_hz, cc, slot, &plan)) {
		memset(&plan, 0, sizeof(plan));
		return false;
	}
	(void)stock_plan_apply(&plan);
	memset(&plan, 0, sizeof(plan));
	return true;
}
