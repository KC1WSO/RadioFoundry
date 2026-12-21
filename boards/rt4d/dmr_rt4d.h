// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// RT-4D DMR (HF6853 baseband) frame construction. The layout is extracted from the stock beta42 image; see
// docs/spec/rt4d-dmr.md. These builders are pure: the caller sends the returned frame with rt4d_baseband_send().
#ifndef RT4D_DMR_H
#define RT4D_DMR_H

#include <stdbool.h>
#include <stdint.h>

#define RT4D_DMR_CHANNEL_PAYLOAD	20u
#define RT4D_DMR_CALL_PAYLOAD		150u

// One 48-byte stock channel record, expanded into the fields of the 0x82 frame.
typedef struct {
	uint8_t power;		// 0 = low, 1 = high
	uint8_t cc;		// colour code, 0..15
	uint8_t slot;		// 0 or 1
	uint32_t tx_hz;
	uint32_t rx_hz;
	uint8_t bw;		// 1, 2 or 4 (the stock's mode byte)
	bool has_offset;
	uint32_t offset_hz;
	uint8_t flag17;		// payload byte 17: the stock's (rec[2] >> 6) bit
	uint8_t tg_low;		// payload byte 19 (talkgroup's low byte)
} rt4d_dmr_channel_t;

// 0x82: per-channel DMR setup, legacy/disassembly (REA) 20-byte payload layout. out needs
// RT4D_DMR_CHANNEL_PAYLOAD + 9 bytes. Keep this layout distinct from the V5.2 manual format below;
// both use command 0x82 but their payload fields differ and are not interchangeable.
uint16_t rt4d_dmr_build_channel(uint8_t *out, uint16_t cap, const rt4d_dmr_channel_t *ch);

// Convert a resolved 24-bit numeric DMR address to the packed decimal
// word used by programmed V5.2 RX. The frame builders apply byte order.
// Only a group destination may use 0xFFFFFF. Zero signals an invalid address. Resolve channel defaults before packing.
uint32_t rt4d_dmr_pack_address_v52(uint32_t id, bool group);

// V5.2 manual (DMR module communication protocol) frame set, kept alongside the disassembly-derived
// builders until the diag image proves which set the stock AT32/HF6853 pair actually uses. These are pure
// frame constructors; none of them is wired into the runtime path yet. All builders return 0 for a NULL out,
// short cap, missing required pointer, or out-of-range length/type instead of writing past the buffer.
// 0x82 manual format 1 (rx_cc == tx_cc, 20-byte payload) or format 2 (21 bytes, separate Rxcc/Txcc):
// slot, cc[/rxcc,txcc], chdcdm, rxfreq(BE32), txfreq(BE32), calltype, callid(BE32), rxgroup, txpower,
// polite, voiceencryption. slot is 1 or 2; txpower 0 low / 1 high / 2 medium.
typedef struct {
	uint8_t slot;
	uint8_t rx_cc;
	uint8_t tx_cc;
	uint8_t chdcdm;
	uint32_t rx_hz;
	uint32_t tx_hz;
	uint8_t call_type;	// 1 individual, 2 group, 4 all-call
	uint32_t call_id;
	uint8_t rx_group_list;
	uint8_t power;
	uint8_t polite;
	uint8_t voice_encryption;
} rt4d_dmr_channel_v52_t;
uint16_t rt4d_dmr_build_channel_v52(uint8_t *out, uint16_t cap, const rt4d_dmr_channel_v52_t *ch);

// 0x0D manual set RX/TX frequency: payload [Rx_Freq LE32, Tx_Freq LE32] (note: LE here, BE in 0x82).
uint16_t rt4d_dmr_build_freq_v52(uint8_t *out, uint16_t cap, uint32_t rx_hz, uint32_t tx_hz);

// 0x06 manual call start/stop: payload [call_type, CallNum BE32]; frame byte 3 is 0x01 start / 0xFF stop.
uint16_t rt4d_dmr_build_call_v52(uint8_t *out, uint16_t cap, bool start, uint8_t call_type, uint32_t call_id);

// 0x07 manual SMS: payload [Msg_type(1/2/9), CallNum BE32, Msg bytes]; the manual's examples send Msg as
// UTF-16LE text. msg_len is the bytes after the 5-byte prefix (0..RT4D_DMR_SMS_MAX).
uint16_t rt4d_dmr_build_sms_v52(uint8_t *out, uint16_t cap, uint8_t msg_type, uint32_t dest_id,
				 const uint8_t *msg, uint16_t msg_len);

// 0x2A manual own-ID set: payload [ID LE32].
uint16_t rt4d_dmr_build_own_id_v52(uint8_t *out, uint16_t cap, uint32_t id);

// 0x55 manual SMS type/source-ID mode: payload [smsmode] (1 Hayi, 2 Moto; 0xF1 source-ID reporting on,
// 0xF0 off). Other values are rejected.
uint16_t rt4d_dmr_build_sms_mode_v52(uint8_t *out, uint16_t cap, uint8_t mode);

// 0x06: tune from a channel-table record. mode is 1, 2 or 4; hz is the record frequency.
uint16_t rt4d_dmr_build_tune(uint8_t *out, uint16_t cap, uint8_t mode, uint32_t hz, uint8_t arg);

// 0x0A: tune from a raw value.
uint16_t rt4d_dmr_build_raw_tune(uint8_t *out, uint16_t cap, uint8_t band, uint32_t value);

// 0x57: the two-byte command in the mode-enter sequence. The stock enter sends [0,0] here and the
// key material (if any) is uploaded separately with 0x81. V5.2 also describes 0x57 as call-hold-time
// select; that field semantic is not settled here, so only the stock [0,0] enter use and ACK gate apply.
uint16_t rt4d_dmr_build_key(uint8_t *out, uint16_t cap, uint8_t a, uint8_t b);

// 0x81: upload one encryption key. The stock payload is [1-based index, wire type, material], where
// wire type 1 = ARC (5 bytes), 4 = AES-128 (16 bytes), 5 = AES-256 (32 bytes). These are the stock's
// wire codes, not the codeplug record type (0/1/2). index 0 with no material clears the key.
#define RT4D_DMR_KEY_ARC	1u
#define RT4D_DMR_KEY_AES128	4u
#define RT4D_DMR_KEY_AES256	5u
uint16_t rt4d_dmr_build_key_load(uint8_t *out, uint16_t cap, uint8_t index, uint8_t wire_type,
				 const uint8_t *material, uint8_t material_len);

// 0x07: call setup / key-up. rec145 is the stock's 145-byte call record.
uint16_t rt4d_dmr_build_call(uint8_t *out, uint16_t cap, uint8_t mode, uint32_t value,
			     const uint8_t *rec145);

// 0x07 mode 9: send an SMS / short data message. The stock payload is [9, BE32(destination),
// text], text up to 145 bytes; the baseband applies the channel's privacy when a key is loaded.
#define RT4D_DMR_SMS_MODE	9u
#define RT4D_DMR_SMS_MAX	145u
uint16_t rt4d_dmr_build_sms(uint8_t *out, uint16_t cap, uint32_t dest_id, const uint8_t *text,
			    uint16_t text_len);

// A one-byte command (0x02, 0x0B, 0x0C, 0x25, 0x45, 0x48, 0x4C, 0x4D, 0x62).
uint16_t rt4d_dmr_build_simple(uint8_t *out, uint16_t cap, uint8_t cmd, uint8_t value);

// 0x05: RSSI/noise query. kind 1 = level, 2 = value, 3 = RSSI + noise.
uint16_t rt4d_dmr_build_rssi(uint8_t *out, uint16_t cap, uint8_t kind);

// 0x62: monitor set/clear (enable, receive-call reports).
uint16_t rt4d_dmr_build_monitor(uint8_t *out, uint16_t cap, bool enabled, bool rx_call);

// Runtime wrappers: send the 0x05/0x62/0xB5-opt7 frames over the USART3 link.
bool rt4d_dmr_rssi_query(uint8_t kind);
bool rt4d_dmr_monitor(bool enabled, bool rx_call);
bool rt4d_dmr_audio_send(const uint8_t *ulaw, uint8_t len);
// As rt4d_dmr_audio_send, also returning the FIFO free byte count from the extended B5 ACK.
bool rt4d_dmr_audio_send_ex(const uint8_t *ulaw, uint8_t len, uint8_t *free_out);
// Refresh the FIFO free byte count with B5 opt 5 (mode 0=4800, 2400 mode otherwise).
bool rt4d_dmr_audio_query_free(bool mode2400, uint8_t *free_out);

// Clean direct receive-only sequence, in the stock's order: 0x25/0x57/0x45/0x48/0x4C each require a
// real status-0 reply (no ACK is invented or bypassed). No air-calibration/prelude frames.
// Config-order timing (RX56): bounded post-ACK spacing before each enter frame (10 ms), 150 ms ACK wait
// for 0x25/0x57, 600 ms delayed-completion wait for 0x45/0x48/0x4C (covers pinned-emulator ~434 ms
// delayed 45 ACK), and at most two attempts with a 50 ms retry gap for a cold first-entry failure.
// Each wait yields/feeds the watchdog; worst-case failure stays bounded. False when a reply times out
// or returns nonzero status after bounded attempts.
#define RT4D_DMR_ENTER_FAST_TIMEOUT_MS		150u
#define RT4D_DMR_ENTER_DELAYED_TIMEOUT_MS	600u
#define RT4D_DMR_ENTER_GAP_MS			10u
#define RT4D_DMR_ENTER_ATTEMPTS			2u
#define RT4D_DMR_ENTER_RETRY_DELAY_MS		50u
bool rt4d_dmr_resume_enter(void);
bool rt4d_dmr_enter(uint8_t key_a, uint8_t key_b);
#if defined(RT4D_HOST_TEST)
// Host-test delay seam: records bounded spacing/retry waits in dmrFrameTest without HAL timing.
extern void (*rt4d_host_delay_ms)(uint32_t ms);
#endif
// 0x57 on its own: send the two-byte enter word (call-hold/key-slot semantics pending bench confirmation).
// The stock only uses [0,0] at mode entry.
bool rt4d_dmr_key_select(uint8_t key_index, uint8_t key_type);
// 0x81 on its own: upload key record `index` (1-based) with codeplug record type 0/1/2 and its
// material. Maps the record type to the stock wire code (1/4/5). False for an unsupported type.
bool rt4d_dmr_key_load(uint8_t index, uint8_t record_type, const uint8_t *material, uint8_t material_len);
// Clear the baseband's active key (0x81 with [0, 0]) so a clear channel cannot inherit the previous
// channel's key. Sets the active-key state to none on an acknowledged clear, or RT4D_DMR_KEY_UNKNOWN
// when the clear could not be confirmed (the module may still hold the old key).
bool rt4d_dmr_key_clear(void);
// The wire type of the last key the baseband acknowledged (0 = none, 1 ARC, 4 AES-128, 5 AES-256,
// RT4D_DMR_KEY_UNKNOWN = a load/clear was attempted but not acknowledged; data/voice must refuse).
#define RT4D_DMR_KEY_UNKNOWN	0xFFu
uint8_t rt4d_dmr_active_key_type(void);
bool rt4d_dmr_leave(void);
bool rt4d_dmr_apply_channel(const rt4d_dmr_channel_t *ch);

// Programmed channels require status-zero replies. Use the same per-command budget as own ID.
#define RT4D_DMR_PROGRAM_TIMEOUT_MS 100u
bool rt4d_dmr_program_freq_v52(uint32_t rx_hz, uint32_t tx_hz);
bool rt4d_dmr_program_channel_v52(const rt4d_dmr_channel_v52_t *ch);

// Legacy write-only variants for VFO handoff and diagnostics with silent modules.
// They report transport completion only. Never use as a fallback after an ACK timeout.
bool rt4d_dmr_send_channel_v52(const rt4d_dmr_channel_v52_t *ch);
bool rt4d_dmr_send_freq_v52(uint32_t rx_hz, uint32_t tx_hz);
bool rt4d_dmr_send_call_v52(bool start, uint8_t call_type, uint32_t call_id);
bool rt4d_dmr_send_own_id_v52(uint32_t id);
bool rt4d_dmr_send_sms_mode_v52(uint8_t mode);
// Send raw SMS bytes with the V5.2 manual 0x07 frame (Msg_type 1/2/9, destination, bytes). Used by the
// AT32 SMS envelope/router path and by clear text (text bytes as UTF-16LE when the peer displays text).
bool rt4d_dmr_send_sms_v52(uint8_t msg_type, uint32_t dest_id, const uint8_t *msg, uint16_t msg_len);
bool rt4d_dmr_tune(uint8_t mode, uint32_t hz, uint8_t arg);
bool rt4d_dmr_key_up(uint8_t mode, uint32_t value, const uint8_t *rec145);
// Send an SMS / short data message (0x07 mode 9) with the stock's 3000 ms timeout. Optionally
// encrypted: the baseband applies the channel privacy to the data call, so an active AES-256 key
// encrypts it and no key sends it clear (ARC/AES-128 states are refused).
bool rt4d_dmr_sms(uint32_t dest_id, const uint8_t *text, uint16_t text_len);
void rt4d_dmr_service(void);

#endif
