// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// RT-4D DMR frame construction (docs/spec/rt4d-dmr.md). Pure builders so they can be checked on the host.
#include "dmr_rt4d.h"
#include "audio_bridge.h"
#include "baseband_rt4d.h"
#if RT4D_LOCAL_PTT
#include "local_ptt.h"
#endif

#include <string.h>
#if !defined(RT4D_HOST_TEST)
#include "hal_time.h"
#include "hal_watchdog.h"
#endif

#define FRAME_BYTES(payload)	((uint16_t)((payload) + RT4D_BB_OVERHEAD))

#if defined(RT4D_HOST_TEST)
void (*rt4d_host_delay_ms)(uint32_t ms);
static void dmr_delay_ms(uint32_t ms)
{
	if (rt4d_host_delay_ms != NULL) {
		rt4d_host_delay_ms(ms);
	}
}
#else
static void dmr_delay_ms(uint32_t ms)
{
	while (ms-- > 0u) {
		hal_watchdog_feed();
		hal_delay_ms(1u);
	}
}
#endif

static void put_be32(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)(v >> 24);
	p[1] = (uint8_t)(v >> 16);
	p[2] = (uint8_t)(v >> 8);
	p[3] = (uint8_t)v;
}

static void put_le32(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)v;
	p[1] = (uint8_t)(v >> 8);
	p[2] = (uint8_t)(v >> 16);
	p[3] = (uint8_t)(v >> 24);
}

// Share the digit loop across both programmed fields even with link-time optimization.
__attribute__((noinline)) uint32_t rt4d_dmr_pack_address_v52(uint32_t id, bool group)
{
	if (id > 0xFFFFFEu + (unsigned)group) return 0u;
	uint32_t packed = 0u;
	for (unsigned shift = 0; id; shift += 4u) {
		packed |= (id % 10u) << shift;
		id /= 10u;
	}
	return packed;
}

uint16_t rt4d_dmr_build_channel(uint8_t *out, uint16_t cap, const rt4d_dmr_channel_t *ch)
{
	uint8_t p[RT4D_DMR_CHANNEL_PAYLOAD];

	if (out == NULL || ch == NULL || cap < FRAME_BYTES(RT4D_DMR_CHANNEL_PAYLOAD)) {
		return 0u;
	}
	memset(p, 0, sizeof(p));
	p[0] = (uint8_t)(1u + (ch->power != 0u));
	p[1] = (uint8_t)(ch->cc & 0x0Fu);
	p[2] = (uint8_t)(ch->slot != 0u);
	put_be32(p + 3, ch->tx_hz);
	put_be32(p + 7, ch->rx_hz);
	p[11] = ch->bw != 0u ? ch->bw : 1u;
	put_be32(p + 12, ch->has_offset ? ch->offset_hz : 0xAAAAAAAAu);
	p[17] = ch->flag17;
	p[19] = ch->tg_low;
	return rt4d_baseband_build(out, 0x82u, 1u, 1u, p, sizeof(p));
}

uint16_t rt4d_dmr_build_channel_v52(uint8_t *out, uint16_t cap, const rt4d_dmr_channel_v52_t *ch)
{
	uint8_t p[21];
	bool split_cc = ch != NULL && (ch->rx_cc & 0x0Fu) != (ch->tx_cc & 0x0Fu);
	uint16_t len = split_cc ? 21u : 20u;

	if (out == NULL || ch == NULL || cap < FRAME_BYTES(len)) {
		return 0u;
	}
	// Only the optional TX color code shifts the common 18-byte suffix.
	p[0] = ch->slot;
	p[1] = (uint8_t)(ch->rx_cc & 0x0Fu);
	if (split_cc) p[2] = (uint8_t)(ch->tx_cc & 0x0Fu);
	uint8_t *fields = p + (split_cc ? 3u : 2u);
	fields[0] = ch->chdcdm;
	put_be32(fields + 1, ch->rx_hz);
	put_be32(fields + 5, ch->tx_hz);
	fields[9] = ch->call_type;
	put_be32(fields + 10, ch->call_id);
	fields[14] = ch->rx_group_list;
	fields[15] = ch->power;
	fields[16] = ch->polite;
	fields[17] = ch->voice_encryption;
	return rt4d_baseband_build(out, 0x82u, 1u, 1u, p, len);
}

uint16_t rt4d_dmr_build_freq_v52(uint8_t *out, uint16_t cap, uint32_t rx_hz, uint32_t tx_hz)
{
	uint8_t p[8];

	if (out == NULL || cap < FRAME_BYTES(sizeof(p))) {
		return 0u;
	}
	put_le32(p, rx_hz);
	put_le32(p + 4, tx_hz);
	return rt4d_baseband_build(out, 0x0Du, 1u, 1u, p, sizeof(p));
}

uint16_t rt4d_dmr_build_call_v52(uint8_t *out, uint16_t cap, bool start, uint8_t call_type, uint32_t call_id)
{
	uint8_t p[5];

	if (out == NULL || cap < FRAME_BYTES(sizeof(p))) {
		return 0u;
	}
	p[0] = call_type;
	put_be32(p + 1, call_id);
	return rt4d_baseband_build(out, 0x06u, 1u, start ? 1u : 0xFFu, p, sizeof(p));
}

uint16_t rt4d_dmr_build_sms_v52(uint8_t *out, uint16_t cap, uint8_t msg_type, uint32_t dest_id,
				 const uint8_t *msg, uint16_t msg_len)
{
	uint8_t p[5u + RT4D_DMR_SMS_MAX];

	if (out == NULL || msg_len > RT4D_DMR_SMS_MAX || (msg_len != 0u && msg == NULL) ||
	    (msg_type != 1u && msg_type != 2u && msg_type != 9u) ||
	    cap < FRAME_BYTES((uint16_t)(5u + msg_len))) {
		return 0u;
	}
	p[0] = msg_type;
	put_be32(p + 1, dest_id);
	if (msg_len != 0u) {
		memcpy(p + 5, msg, msg_len);
	}
	return rt4d_baseband_build(out, 0x07u, 1u, 1u, p, (uint16_t)(5u + msg_len));
}

uint16_t rt4d_dmr_build_own_id_v52(uint8_t *out, uint16_t cap, uint32_t id)
{
	uint8_t p[4];

	if (out == NULL || cap < FRAME_BYTES(sizeof(p))) {
		return 0u;
	}
	put_le32(p, id);
	return rt4d_baseband_build(out, 0x2Au, 1u, 1u, p, sizeof(p));
}

uint16_t rt4d_dmr_build_sms_mode_v52(uint8_t *out, uint16_t cap, uint8_t mode)
{
	uint8_t p[1] = { mode };

	if (out == NULL || cap < FRAME_BYTES(sizeof(p)) ||
	    (mode != 1u && mode != 2u && mode != 0xF0u && mode != 0xF1u)) {
		return 0u;
	}
	return rt4d_baseband_build(out, 0x55u, 1u, 1u, p, sizeof(p));
}

uint16_t rt4d_dmr_build_tune(uint8_t *out, uint16_t cap, uint8_t mode, uint32_t hz, uint8_t arg)
{
	uint8_t p[5];

	if (out == NULL || cap < FRAME_BYTES(sizeof(p))) {
		return 0u;
	}
	p[0] = mode;
	put_be32(p + 1, hz);
	return rt4d_baseband_build(out, 0x06u, 1u, arg, p, sizeof(p));
}

uint16_t rt4d_dmr_build_raw_tune(uint8_t *out, uint16_t cap, uint8_t band, uint32_t value)
{
	uint8_t p[5];

	if (out == NULL || cap < FRAME_BYTES(sizeof(p))) {
		return 0u;
	}
	p[0] = band;
	put_be32(p + 1, value);
	return rt4d_baseband_build(out, 0x0Au, 1u, 1u, p, sizeof(p));
}

uint16_t rt4d_dmr_build_key(uint8_t *out, uint16_t cap, uint8_t a, uint8_t b)
{
	uint8_t p[2] = { a, b };

	if (out == NULL || cap < FRAME_BYTES(sizeof(p))) {
		return 0u;
	}
	return rt4d_baseband_build(out, 0x57u, 1u, 1u, p, sizeof(p));
}

uint16_t rt4d_dmr_build_key_load(uint8_t *out, uint16_t cap, uint8_t index, uint8_t wire_type,
				 const uint8_t *material, uint8_t material_len)
{
	uint8_t p[2u + 32u];

	if (out == NULL) {
		return 0u;
	}
	// 0x81 carries a fixed material length per wire type: [0,0] is the only clear form; a key needs
	// a 1-based index and exactly the type's material. Refuse to build a mistyped/short upload.
	switch (wire_type) {
	case 0u:
		if (index != 0u || material_len != 0u) {
			return 0u;
		}
		break;
	case RT4D_DMR_KEY_ARC:
		if (index == 0u || material == NULL || material_len != 5u) {
			return 0u;
		}
		break;
	case RT4D_DMR_KEY_AES128:
		if (index == 0u || material == NULL || material_len != 16u) {
			return 0u;
		}
		break;
	case RT4D_DMR_KEY_AES256:
		if (index == 0u || material == NULL || material_len != 32u) {
			return 0u;
		}
		break;
	default:
		return 0u;
	}
	if (cap < FRAME_BYTES((uint16_t)(2u + material_len))) {
		return 0u;
	}
	p[0] = index;
	p[1] = wire_type;
	if (material_len != 0u) {
		memcpy(p + 2, material, material_len);
	}
	return rt4d_baseband_build(out, 0x81u, 1u, 1u, p, (uint16_t)(2u + material_len));
}

uint16_t rt4d_dmr_build_call(uint8_t *out, uint16_t cap, uint8_t mode, uint32_t value,
			     const uint8_t *rec145)
{
	uint8_t p[RT4D_DMR_CALL_PAYLOAD];

	if (out == NULL || rec145 == NULL || cap < FRAME_BYTES(sizeof(p))) {
		return 0u;
	}
	p[0] = mode;
	put_be32(p + 1, value);
	memcpy(p + 5, rec145, 145u);
	return rt4d_baseband_build(out, 0x07u, 1u, 1u, p, sizeof(p));
}

uint16_t rt4d_dmr_build_sms(uint8_t *out, uint16_t cap, uint32_t dest_id, const uint8_t *text,
			    uint16_t text_len)
{
	uint8_t p[5u + RT4D_DMR_SMS_MAX];

	if (out == NULL || text_len > RT4D_DMR_SMS_MAX || (text_len != 0u && text == NULL)) {
		return 0u;
	}
	if (cap < FRAME_BYTES((uint16_t)(5u + text_len))) {
		return 0u;
	}
	p[0] = RT4D_DMR_SMS_MODE;
	put_be32(p + 1, dest_id);
	if (text_len != 0u) {
		memcpy(p + 5, text, text_len);
	}
	return rt4d_baseband_build(out, 0x07u, 1u, 1u, p, (uint16_t)(5u + text_len));
}

uint16_t rt4d_dmr_build_simple(uint8_t *out, uint16_t cap, uint8_t cmd, uint8_t value)
{
	if (out == NULL || cap < FRAME_BYTES(1u)) {
		return 0u;
	}
	return rt4d_baseband_build(out, cmd, 1u, 1u, &value, 1u);
}

uint16_t rt4d_dmr_build_rssi(uint8_t *out, uint16_t cap, uint8_t kind)
{
	if (out == NULL || cap < FRAME_BYTES(1u)) {
		return 0u;
	}
	return rt4d_baseband_build(out, 0x05u, 1u, 1u, &kind, 1u);
}

uint16_t rt4d_dmr_build_monitor(uint8_t *out, uint16_t cap, bool enabled, bool rx_call)
{
	uint8_t p[2] = { enabled ? 1u : 0u, rx_call ? 1u : 0u };

	if (out == NULL || cap < FRAME_BYTES(2u)) {
		return 0u;
	}
	return rt4d_baseband_build(out, 0x62u, 1u, 1u, p, 2u);
}

// ---------------------------------------------------------------------------------------------------------------
// Runtime sequence (the stock's order and timeouts). On the host build these only frame; they do not touch UART.

static bool send_simple(uint8_t cmd, uint8_t value, uint16_t timeout_ms)
{
	uint8_t f[16];
	uint16_t n = rt4d_dmr_build_simple(f, sizeof(f), cmd, value);
	return n != 0u && rt4d_baseband_send(f, n, timeout_ms);
}

static bool dmr_enter_attempt(uint8_t key_a, uint8_t key_b, uint8_t gap)
{
	uint8_t f[32];
	uint16_t n;

	// Bounded config order: space every enter frame (notably 0x57 ACK -> 0x45) and give the first
	// 0x45/0x48/0x4C transition the delayed-completion timeout. No prelude is sent here.
	if (gap) dmr_delay_ms(gap);
	if (!send_simple(0x25u, 1u, RT4D_DMR_ENTER_FAST_TIMEOUT_MS)) {
		return false;
	}
	if (gap) dmr_delay_ms(gap);
	n = rt4d_dmr_build_key(f, sizeof(f), key_a, key_b);
	if (n == 0u || !rt4d_baseband_send(f, n, RT4D_DMR_ENTER_FAST_TIMEOUT_MS)) {
		return false;
	}
	dmr_delay_ms(RT4D_DMR_ENTER_GAP_MS);
	if (!send_simple(0x45u, 2u, RT4D_DMR_ENTER_DELAYED_TIMEOUT_MS)) {
		return false;
	}
	if (gap) dmr_delay_ms(gap);
	if (!send_simple(0x48u, 15u, RT4D_DMR_ENTER_DELAYED_TIMEOUT_MS)) {
		return false;
	}
	if (gap) dmr_delay_ms(gap);
	return send_simple(0x4Cu, 1u, RT4D_DMR_ENTER_DELAYED_TIMEOUT_MS);
}


// Confirmed wake only. Keep the sensitive key-to-mode delay and every ACK.
bool rt4d_dmr_resume_enter(void)
{
	return dmr_enter_attempt(0u, 0u, 0u);
}

bool rt4d_dmr_enter(uint8_t key_a, uint8_t key_b)
{
	// Clean direct stock-DMR receive entry: ACK-gate 0x25 [1] then 0x57/0x45/0x48/0x4C, all with real
	// status-0 replies. No HF6853 air-calibration or B0/B1/B5/BE prelude is sent. The pinned .24
	// emulator returns status-0 0x25 payload 01020024 and status-0 0x57/0x45/0x48/0x4C with no prelude,
	// but 0x45 ACK completion is delayed ~434 ms in matched emulator timing and the physical cold first
	// entry failed at zero-gap 57->45 with a 100 ms wait. One bounded retry recovers a cold first failure
	// (matching prior same-boot re-entry evidence) without bypassing any ACK/status gate.
	// 0x57 carries the two-byte stock enter word [key_a,key_b] ([0,0] in stock entry); its exact V5.2
	// field semantics (call-hold time vs key/slot) remain a bench question, so only ACK-gated entry is used.
	for (uint8_t attempt = 0u; attempt < RT4D_DMR_ENTER_ATTEMPTS; attempt++) {
		if (dmr_enter_attempt(key_a, key_b, RT4D_DMR_ENTER_GAP_MS)) {
			return true;
		}
		if (attempt + 1u < RT4D_DMR_ENTER_ATTEMPTS) {
			dmr_delay_ms(RT4D_DMR_ENTER_RETRY_DELAY_MS);
		}
	}
	return false;
}

bool rt4d_dmr_key_select(uint8_t key_index, uint8_t key_type)
{
	uint8_t f[16];
	uint16_t n = rt4d_dmr_build_key(f, sizeof(f), key_index, key_type);
	return n != 0u && rt4d_baseband_send(f, n, 100u);
}

static uint8_t active_key_type;	// wire type the baseband last accepted (0 = none)

bool rt4d_dmr_key_load(uint8_t index, uint8_t record_type, const uint8_t *material, uint8_t material_len)
{
	uint8_t f[2u + 32u + RT4D_BB_OVERHEAD];
	uint8_t wire_type;
	uint16_t n;

	switch (record_type) {
	case 0u:
		wire_type = RT4D_DMR_KEY_ARC;
		if (material_len != 5u) {
			return false;
		}
		break;
	case 1u:
		wire_type = RT4D_DMR_KEY_AES128;
		if (material_len != 16u) {
			return false;
		}
		break;
	case 2u:
		wire_type = RT4D_DMR_KEY_AES256;
		if (material_len != 32u) {
			return false;
		}
		break;
	default:
		return false;
	}
	if (index == 0u || material == NULL) {
		return false;	// rejected before any frame: the previously loaded key state is unchanged
	}
	n = rt4d_dmr_build_key_load(f, sizeof(f), index, wire_type, material, material_len);
	if (n == 0u || !rt4d_baseband_send(f, n, 100u)) {
		active_key_type = RT4D_DMR_KEY_UNKNOWN;	// module may have kept the old key or taken the new one
		return false;
	}
	active_key_type = wire_type;
	return true;
}

bool rt4d_dmr_key_clear(void)
{
	uint8_t f[2u + RT4D_BB_OVERHEAD];
	uint16_t n = rt4d_dmr_build_key_load(f, sizeof(f), 0u, 0u, NULL, 0u);

	if (n == 0u || !rt4d_baseband_send(f, n, 100u)) {
		active_key_type = RT4D_DMR_KEY_UNKNOWN;	// a failed clear never claims the module is clear
		return false;
	}
	active_key_type = 0u;
	return true;
}

uint8_t rt4d_dmr_active_key_type(void)
{
	return active_key_type;
}

bool rt4d_dmr_leave(void)
{
	bool ok = send_simple(0x4Cu, 1u, 100u);
	// Leaving DMR drops any active key from the module as well, so the next channel can never inherit it.
	if (active_key_type != 0u) {
		ok = rt4d_dmr_key_clear() && ok;
	}
	return ok;
}

bool rt4d_dmr_rssi_query(uint8_t kind)
{
	uint8_t f[16];
	uint16_t n = rt4d_dmr_build_rssi(f, sizeof(f), kind);
	return n != 0u && rt4d_baseband_send(f, n, 100u);
}

bool rt4d_dmr_monitor(bool enabled, bool rx_call)
{
	uint8_t f[16];
	uint16_t n = rt4d_dmr_build_monitor(f, sizeof(f), enabled, rx_call);
	return n != 0u && rt4d_baseband_send(f, n, 100u);
}

bool rt4d_dmr_audio_send_ex(const uint8_t *ulaw, uint8_t len, uint8_t *free_out)
{
	uint8_t f[RT4D_AUDIO_PLAYBACK_MAX + 16u];
	uint16_t n = rt4d_audio_build_playback(f, sizeof(f), ulaw, len);
	uint8_t cmd = 0;
	const uint8_t *cp = NULL;
	uint16_t plen = 0;

	if (n == 0u || !rt4d_baseband_send(f, n, 100u)) {
		return false;
	}
	// B5 opt 7 requires the patched extended ACK with the FIFO free byte. A status-0 zero-byte B5 ACK
	// is only the generic command ACK: do not claim playback success or reuse a stale free count.
	if (!rt4d_baseband_last_reply(&cmd, &cp, &plen) || cmd != 0xB5u || plen < 1u || cp == NULL) {
		return false;
	}
	if (free_out != NULL) {
		*free_out = (uint8_t)(cp[0] & 0x7Fu);
	}
	return true;
}

bool rt4d_dmr_audio_send(const uint8_t *ulaw, uint8_t len)
{
	return rt4d_dmr_audio_send_ex(ulaw, len, NULL);
}

bool rt4d_dmr_audio_query_free(bool mode2400, uint8_t *free_out)
{
	uint8_t f[16];
	uint16_t n = rt4d_audio_build_mode(f, sizeof(f), mode2400);

	if (n == 0u || free_out == NULL || !rt4d_baseband_send(f, n, 100u)) {
		return false;
	}
	uint8_t cmd = 0;
	const uint8_t *cp = NULL;
	uint16_t plen = 0;
	if (!rt4d_baseband_last_reply(&cmd, &cp, &plen) || cmd != 0xB5u || plen < 1u || cp == NULL) {
		return false;
	}
	*free_out = (uint8_t)(cp[0] & 0x7Fu);
	return true;
}

bool rt4d_dmr_apply_channel(const rt4d_dmr_channel_t *ch)
{
	uint8_t f[RT4D_DMR_CHANNEL_PAYLOAD + RT4D_BB_OVERHEAD];
	uint16_t n = rt4d_dmr_build_channel(f, sizeof(f), ch);
	// 0x82 is accepted silently by the stock .24 HF6853 (no ACK frame); the caller validates
	// completion at a later real ACK/report (2A/81/62) instead of waiting here.
	return n != 0u && rt4d_baseband_send_noack(f, n);
}

bool rt4d_dmr_program_freq_v52(uint32_t rx_hz, uint32_t tx_hz)
{
	uint8_t f[8u + RT4D_BB_OVERHEAD];
	uint16_t n = rt4d_dmr_build_freq_v52(f, sizeof(f), rx_hz, tx_hz);
	return n != 0u && rt4d_baseband_send(f, n, RT4D_DMR_PROGRAM_TIMEOUT_MS);
}

bool rt4d_dmr_program_channel_v52(const rt4d_dmr_channel_v52_t *ch)
{
	uint8_t f[21u + RT4D_BB_OVERHEAD];
	uint16_t n = rt4d_dmr_build_channel_v52(f, sizeof(f), ch);
	return n != 0u && rt4d_baseband_send(f, n, RT4D_DMR_PROGRAM_TIMEOUT_MS);
}

bool rt4d_dmr_send_channel_v52(const rt4d_dmr_channel_v52_t *ch)
{
	uint8_t f[21u + RT4D_BB_OVERHEAD];
	uint16_t n = rt4d_dmr_build_channel_v52(f, sizeof(f), ch);
	return n != 0u && rt4d_baseband_send_noack(f, n);
}

bool rt4d_dmr_send_freq_v52(uint32_t rx_hz, uint32_t tx_hz)
{
	uint8_t f[8u + RT4D_BB_OVERHEAD];
	uint16_t n = rt4d_dmr_build_freq_v52(f, sizeof(f), rx_hz, tx_hz);
	return n != 0u && rt4d_baseband_send_noack(f, n);
}

bool rt4d_dmr_send_call_v52(bool start, uint8_t call_type, uint32_t call_id)
{
#if RT4D_LOCAL_PTT
	if (start && !rt4d_local_dmr_start_allowed(call_type, call_id)) return false;
#elif defined(RT4D_PCM_RX_ONLY)
	return false;
#endif
	uint8_t f[5u + RT4D_BB_OVERHEAD];
	uint16_t n = rt4d_dmr_build_call_v52(f, sizeof(f), start, call_type, call_id);
	return n != 0u && rt4d_baseband_send(f, n, 3000u);
}

bool rt4d_dmr_send_own_id_v52(uint32_t id)
{
	uint8_t f[4u + RT4D_BB_OVERHEAD];
	uint16_t n = rt4d_dmr_build_own_id_v52(f, sizeof(f), id);
	return n != 0u && rt4d_baseband_send(f, n, RT4D_DMR_PROGRAM_TIMEOUT_MS);
}

bool rt4d_dmr_send_sms_mode_v52(uint8_t mode)
{
	uint8_t f[1u + RT4D_BB_OVERHEAD];
	uint16_t n = rt4d_dmr_build_sms_mode_v52(f, sizeof(f), mode);
	return n != 0u && rt4d_baseband_send(f, n, 100u);
}

static bool sms_key_state_ok(void)
{
	// 0 = acknowledged clear channel, 5 = acknowledged AES-256 key. UNKNOWN, ARC and AES-128 are refused
	// rather than guessing whether the module will send the data call clear or with a stale key.
	return active_key_type == 0u || active_key_type == RT4D_DMR_KEY_AES256;
}

bool rt4d_dmr_send_sms_v52(uint8_t msg_type, uint32_t dest_id, const uint8_t *msg, uint16_t msg_len)
{
	uint8_t f[5u + RT4D_DMR_SMS_MAX + RT4D_BB_OVERHEAD];
	if (!sms_key_state_ok()) {
		return false;
	}
	uint16_t n = rt4d_dmr_build_sms_v52(f, sizeof(f), msg_type, dest_id, msg, msg_len);
	return n != 0u && rt4d_baseband_send(f, n, 3000u);
}

bool rt4d_dmr_tune(uint8_t mode, uint32_t hz, uint8_t arg)
{
#ifdef RT4D_PCM_RX_ONLY
	return false;	// This legacy tune shares a command number with the voice call.
#endif
	uint8_t f[16];
	uint16_t n = rt4d_dmr_build_tune(f, sizeof(f), mode, hz, arg);
	return n != 0u && rt4d_baseband_send(f, n, 1000u);
}

bool rt4d_dmr_key_up(uint8_t mode, uint32_t value, const uint8_t *rec145)
{
#ifdef RT4D_PCM_RX_ONLY
	return false;
#endif
	uint8_t f[RT4D_DMR_CALL_PAYLOAD + RT4D_BB_OVERHEAD];
	uint16_t n = rt4d_dmr_build_call(f, sizeof(f), mode, value, rec145);
	return n != 0u && rt4d_baseband_send(f, n, 3000u);
}

bool rt4d_dmr_sms(uint32_t dest_id, const uint8_t *text, uint16_t text_len)
{
	uint8_t f[5u + RT4D_DMR_SMS_MAX + RT4D_BB_OVERHEAD];
	uint16_t n;

	// SMS follows the channel's key selection: the baseband applies channel privacy to the 0x07 mode 9
	// data call, so an active AES-256 key makes it encrypted and no key leaves it clear. Refuse an
	// unexpected/unknown legacy or unconfirmed key state (ARC/AES-128/UNKNOWN are not loaded by policy).
	if (!sms_key_state_ok()) {
		return false;
	}
	n = rt4d_dmr_build_sms(f, sizeof(f), dest_id, text, text_len);
	return n != 0u && rt4d_baseband_send(f, n, 3000u);
}

void rt4d_dmr_service(void)
{
	rt4d_baseband_poll();
}
