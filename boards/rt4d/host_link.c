// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// RT-4D host link: KISS/SLIP framing over USART6 and the AX.25 helpers. Transport only; the radio backend owns
// the air interface (docs/spec/rt4d-aprs.md explains why the BK4819 cannot carry Bell 202 APRS).
#include "host_link.h"
#if RT4D_AIR_TX_STAGE_DIAG
#include "air_rt4d.h"
#endif

#include <string.h>

#include "baseband_rt4d.h"
#include "sim_rt4d.h"
#if RT4D_P25_PAIRED_DIAG
#include "p25/p25Voice.h"
#endif
#if RT4D_P25_PAIRED_DIAG || RT4D_CHANNEL_STEP_WITNESS
#include "radio/radio.h"
#endif
#if !defined(RT4D_HOST_TEST)
#include "hal_time.h"
#endif

#define FEND	0xC0u
#define FESC	0xDBu
#define TFEND	0xDCu
#define TFESC	0xDDu

#define CMD_DATA	0x00u
#define CMD_TXDELAY	0x01u
#define CMD_PERSIST	0x02u
#define CMD_SLOTTIME	0x03u
#define CMD_TXTAIL	0x04u
#define CMD_FULLDUPLEX	0x05u
#define CMD_RETURN	0xFFu
// Vendor command (not in KISS): payload [1] enters the raw HF6853 recovery pass-through, [0] leaves it.
#define CMD_RT4D_PASSTHROUGH	0x0Eu
// Diagnostic build vendor commands: 0x0F [1] enters the clean K1<->HF6853 DMR update bridge (red LED);
// 0x0B "AT32" enters the resident K1 AT32 flash updater (never returns; resets after REBOOT). The KISS
// command byte's high nibble is the port and must be 0 here, so commands are limited to 0x00..0x0F.
#define CMD_RT4D_DMR_UPDATE	0x0Fu
#define CMD_RT4D_AT32_UPDATE	0x0Bu
// Vendor command (not in KISS): payload is one complete compact TLV fragment (rt4d_tlv.c).
#define CMD_RT4D_TLV		0x0Du
// Diagnostic bench hook: payload [1] = on/off, [2..5] = little-endian frequency in Hz.
// Starts/stops VFO auto-detect in the radio task (same path as a VFO FM tune) so the
// HF6853/USART3/calibration-RX path can be exercised from K1 without key presses.
#define CMD_RT4D_VFO_TEST	0x0Cu
// Diagnostic bench hook: payload [1] = on/off; mirrors raw HF6853 bytes to K1 (no framing).
#define CMD_RT4D_BB_SNIFF	0x0Au
// Diagnostic on-chip receive simulator: payload [mode] [flags] [optional hz LE32].
#define CMD_RT4D_SIM		0x09u
// Diagnostic direct HF6853 DMR bench drive: payload [op] [variant] [hz LE32] [cc] [slot] [call_type]
// [call_id LE32]. op 0 leave, 1 channel config + RX audio, 2 call start/TX, 3 call stop;
// variant 0 = V5.2 manual frames, 1 = REA/disassembly-derived frames.
#define CMD_RT4D_DMR_TEST	0x07u
// Diagnostic SPI NOR access (K1_UPDATE builds): op INFO/READ/ERASE/WRITE/RESET; replies use the same KISS command.
#define CMD_RT4D_SPI		0x08u
// K1_UPDATE-only bench control vendor command; payload and QUERY reply layout are documented in host_link.h.
#define CMD_RT4D_BENCH		0x06u

#if defined(RT4D_K1_UPDATE)
extern void rt4d_updater_entry(void) __attribute__((noreturn));
extern void rt4d_baseband_dmr_update_enter(void);
extern void rt4d_diag_vfo_test(bool on, uint32_t hz);
extern void rt4d_diag_sim(uint8_t mode, uint8_t flags, uint32_t hz);
extern void rt4d_diag_dmr(uint8_t op, uint8_t variant, uint32_t hz, uint8_t cc, uint8_t slot,
			  uint8_t call_type, uint32_t call_id);
extern void rt4d_diag_bench(const rt4d_host_bench_cmd_t *cmd);
extern bool rt4d_diag_bench_reply_take(uint8_t *out, uint16_t *len);
#if !defined(RT4D_HOST_TEST) && !defined(RT4D_K1_MAINTENANCE_ONLY)
static void spi_command(const uint8_t *p, size_t n);
#endif
#endif
static void send_kiss(uint8_t cmd, const uint8_t *data, size_t len);

#define RX_RING_SIZE	512u
#define RX_RING_MASK	(RX_RING_SIZE - 1u)

static volatile uint8_t rx_ring[RX_RING_SIZE];
static volatile uint16_t rx_head, rx_tail;
static volatile uint32_t last_rx_ms;	// last host byte received (idle release)

#ifdef RT4D_K1_MAINTENANCE_ONLY
// Only the 5-byte controller update and 2-byte modem update requests.
static uint8_t frame[5];
#else
static uint8_t frame[RT4D_HOST_TLV_MAX + 1u];	// command byte + payload (TLV fragments up to 612 bytes)
#endif
#if defined(RT4D_K1_UPDATE) && !defined(RT4D_FIELD_NO_VECTORS)
static rt4d_host_bench_cmd_t bench_cmd;	// decoded 0x06 payload; static keeps 12 B off the 160-word k1 stack
#endif
static size_t frame_len;
static bool in_frame;
static bool escaped;

static rt4d_host_send_cb send_cb;
static rt4d_host_frame_cb frame_cb;
static void *frame_ctx;
static rt4d_host_tlv_cb tlv_cb;
static void *tlv_ctx;
static volatile bool enabled;
#if RT4D_LOCAL_PTT || defined(RT4D_K1_MAINTENANCE_ONLY)
#include "local_ptt.h"
// PA12 is both RXD and PTT. One good byte or a wake burst inhibits
// local TX until reset, even after the idle timeout returns PA12 to GPIO.
enum { PTT_LINE_ERROR = 0x20u, PTT_HOST_BYTE = 0x40u, PTT_HOST_WAKE = 0x80u };
static volatile uint8_t serial_history, line_errors;
static volatile uint32_t ptt_edges;
bool rt4d_bench_locked(void) { return (serial_history & (PTT_HOST_BYTE | PTT_HOST_WAKE)) != 0; }
uint32_t rt4d_ptt_edges(void) { return ptt_edges; }
void rt4d_ptt_serial_evidence(uint8_t out[2])
{
	out[0] = serial_history;
	out[1] = line_errors;
}
#endif

#ifndef RT4D_K1_MAINTENANCE_ONLY
static uint8_t txdelay = 30u;	// 10 ms units
static uint8_t persistence = 63u;
static uint8_t slottime = 10u;
static uint8_t txtail = 5u;
#endif

// ---------------------------------------------------------------------------------------------------------------
// KISS / SLIP

_Static_assert((CMD_RT4D_DMR_UPDATE & ~0x0Fu) == 0u, "KISS command must fit the low nibble");
_Static_assert((CMD_RT4D_AT32_UPDATE & ~0x0Fu) == 0u, "KISS command must fit the low nibble");
_Static_assert((CMD_RT4D_BENCH & ~0x0Fu) == 0u, "KISS command must fit the low nibble");

#if defined(RT4D_K1_UPDATE) || defined(RT4D_HOST_TEST)
static uint16_t bench_le16(const uint8_t *p)
{
	return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t bench_le32(const uint8_t *p)
{
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

bool rt4d_host_bench_decode(const uint8_t *payload, size_t len, rt4d_host_bench_cmd_t *out)
{
	if (payload == NULL || out == NULL || len == 0u) {
		return false;
	}
	memset(out, 0, sizeof(*out));
	out->op = payload[0];
#ifdef RT4D_PCM_RX_ONLY
	if (out->op == 5u) return len == 1u;
	if (out->op != 10u || len != 6u) return false;
	out->u8 = payload[1];
	out->a = bench_le16(payload+2);
	out->b = bench_le16(payload+4);
	if (out->u8 == 6u) return out->b && out->b <= 160u;
#if RT4D_LOCAL_PTT
#if RT4D_FAST
 if (out->u8 == 26u) return !out->a && !out->b;
#endif
	if (out->u8 == 19u) return out->a >= 1u && out->a <= 10u && !out->b;
#if RT4D_FIELD_AUDIO
	#if RT4D_FIELD_P25_RX
 if (out->u8 == 22u) return out->a <= 7 && !out->b;
#if RT4D_KEY_TRACE
 if (out->u8 == 24u) return out->a<4 && !out->b;
#endif
 if (out->u8 == 25u) return !out->a && !out->b;
 if (out->u8 == 23u) return !out->a && !out->b;
#endif
 if (out->u8 == 21u) return !out->a && !out->b;
#endif
	if (out->u8 == 20u || out->u8 == 17u) return !out->a && !out->b;
#else
	if (out->u8 == 17u)
		return (!out->a && !out->b) || (out->a == 1u && !out->b) ||
		       ((out->a == 1u || out->a == 2u) && (out->b == 1u || out->b == 9u));
#endif
	if (out->a || out->b) return false;
	switch (out->u8) {
	case 1: case 3: case 4: case 8: case 10: case 11: case 12: case 13: case 14: case 18: return true;
	default: return false;
	}
#endif
	switch (out->op) {
	case 0x00u:	// STOP/CANCEL
		return len == 1u;
	case 0x01u:	// SELECT CHANNEL: position, or zone + position
		if (len == 3u) {
			out->a = bench_le16(payload + 1u);
			out->b = 0xFFFFu;
			return true;
		}
		if (len == 5u) {
			out->b = bench_le16(payload + 1u);
			out->a = bench_le16(payload + 3u);
			return true;
		}
		return false;
	case 0x02u:	// SET MODE (radio_mode_t)
		if (len != 2u || payload[1] > 3u) {
			return false;
		}
		out->u8 = payload[1];
		return true;
	case 0x03u:	// VFO TUNE hz
		if (len != 5u) {
			return false;
		}
		out->hz = bench_le32(payload + 1u);
		return true;
	case 0x04u:	// PTT on/off with optional timeout ms
		if ((len != 2u && len != 4u) || payload[1] > 1u) {
			return false;
		}
		out->u8 = payload[1];
		out->a = len == 4u ? bench_le16(payload + 2u) : 0u;
		return true;
	case 0x51u:	// read-only Auto VFO telemetry
	case 0x05u:	// QUERY
		return len == 1u;
	default:
		return false;
	}
}
#endif

static void dispatch(void)
{
	if (frame_len == 0u) {
		return;
	}
	uint8_t port = (uint8_t)(frame[0] >> 4);
	uint8_t cmd = (uint8_t)(frame[0] & 0x0Fu);
	if (port != 0u) {
		return;
	}
#if RT4D_K1_PULL && !defined(RT4D_K1_UPDATE)
	if (cmd != CMD_RT4D_BENCH) return;
#endif
	#ifdef RT4D_PCM_RX_ONLY
	// RX5 bench only. Permit exactly the clean HF maintenance request.
	// Raw passthrough, PTT, SPI writes and other non-bench commands stay disabled.
	if (cmd != CMD_RT4D_BENCH && cmd != CMD_RT4D_AT32_UPDATE &&
	    !(cmd == CMD_RT4D_DMR_UPDATE && frame_len == 2u && frame[1] == 1u)) return;
#endif
#ifdef RT4D_K1_MAINTENANCE_ONLY
#if RT4D_CHANNEL_STEP_WITNESS
	if (cmd == CMD_RT4D_BENCH && frame_len == 2u && frame[1] == 0x54u) {
		uint32_t reply[2] = { 0x0154u, radio_channel_step_timing() };
		send_kiss(CMD_RT4D_BENCH, (const uint8_t *)reply, sizeof(reply));
		return;
	}
#endif
#if RT4D_RX_WITNESS
	if (cmd == CMD_RT4D_BENCH && frame_len == 2u && frame[1] == RT4D_RX_WITNESS_OP) {
		uint32_t reply[RT4D_RX_WITNESS_WORDS];
		rt4d_rx_witness(reply);
		send_kiss(CMD_RT4D_BENCH, (const uint8_t *)reply, sizeof(reply));
		return;
	}
#endif
#if RT4D_RX_ADMISSION_WITNESS
	if (cmd == CMD_RT4D_BENCH && frame_len == 3u && frame[1] == RT4D_RX_ADMISSION_OP &&
	    (frame[2] == RT4D_RX_ADMISSION_P25 || frame[2] == RT4D_RX_ADMISSION_NXDN)) {
		uint32_t reply[RT4D_RX_ADMISSION_WORDS];
		rt4d_rx_admission_witness(frame[2], reply);
		send_kiss(CMD_RT4D_BENCH, (const uint8_t *)reply, sizeof(reply));
		return;
	}
#endif
#if RT4D_AIR_TX_STAGE_DIAG
	if (cmd == CMD_RT4D_BENCH && frame_len == 2u && frame[1] == 0xd5u) {
		uint8_t reply[] = {0xd5u, 2u, rt4d_air_tx_stage};
		send_kiss(CMD_RT4D_BENCH, reply, sizeof reply);
	}
#endif
#if RT4D_P25_PAIRED_DIAG
	if (cmd == CMD_RT4D_BB_SNIFF && frame_len == 2u && frame[1] <= 1u)
		rt4d_baseband_sniff(frame[1] != 0u);
	// Select the normal temporary receive mode. No synthetic call or
	// decoded voice is injected by the controller.
	if (cmd == CMD_RT4D_BB_SNIFF && frame_len == 2u && frame[1] == 3u)
		radio_req_mode(RADIO_MODE_P25);
	if (cmd == CMD_RT4D_BB_SNIFF && frame_len == 4u && frame[1] == 2u &&
	    !rt4d_baseband_sniff_active()) {
		uint32_t value = 0;
		bool ok = p25VoicePairedTrace(frame[2], frame[3], &value);
		uint8_t reply[] = {2u, frame[2], frame[3], ok, (uint8_t)value,
		                   (uint8_t)(value>>8), (uint8_t)(value>>16), (uint8_t)(value>>24)};
		send_kiss(CMD_RT4D_BB_SNIFF, reply, sizeof(reply));
	}
#endif
	if (cmd == CMD_RT4D_DMR_UPDATE && frame_len == 2u && frame[1] == 1u)
		rt4d_baseband_dmr_update_enter();
	if (cmd == CMD_RT4D_AT32_UPDATE && frame_len == 5u &&
	    frame[1] == 'A' && frame[2] == 'T' && frame[3] == '3' && frame[4] == '2')
		rt4d_updater_entry();
#else
	switch (cmd) {
	case CMD_DATA:
		if (frame_len > 1u && frame_cb != NULL) {
			frame_cb(frame + 1u, frame_len - 1u, frame_ctx);
		}
		break;
	case CMD_TXDELAY:
		if (frame_len >= 2u) txdelay = frame[1];
		break;
	case CMD_PERSIST:
		if (frame_len >= 2u) persistence = frame[1];
		break;
	case CMD_SLOTTIME:
		if (frame_len >= 2u) slottime = frame[1];
		break;
	case CMD_TXTAIL:
		if (frame_len >= 2u) txtail = frame[1];
		break;
	case CMD_FULLDUPLEX:
		(void)0;
		break;
	case CMD_RT4D_PASSTHROUGH:
		if (frame_len >= 2u) {
			rt4d_baseband_passthrough(frame[1] != 0u);
		}
		break;
	case CMD_RT4D_DMR_UPDATE:
#if defined(RT4D_K1_UPDATE)
		if (frame_len >= 2u && frame[1] != 0u) {
			rt4d_baseband_dmr_update_enter();
		}
#endif
		break;
	case CMD_RT4D_AT32_UPDATE:
#if defined(RT4D_K1_UPDATE)
		if (frame_len == 5u && frame[1] == 'A' && frame[2] == 'T' && frame[3] == '3' && frame[4] == '2') {
			rt4d_updater_entry();	// fixed .updater start; does not return
		}
#endif
		break;
	case CMD_RT4D_TLV:
		if (frame_len > 1u && tlv_cb != NULL) {
			tlv_cb(frame + 1u, frame_len - 1u, tlv_ctx);
		}
		break;
	case CMD_RT4D_VFO_TEST:
#if defined(RT4D_K1_UPDATE) && !defined(RT4D_FIELD_NO_VECTORS)
		if (frame_len >= 6u) {
			uint32_t hz = (uint32_t)frame[2] | ((uint32_t)frame[3] << 8) |
				      ((uint32_t)frame[4] << 16) | ((uint32_t)frame[5] << 24);
			rt4d_diag_vfo_test(frame[1] != 0u, hz);
		}
#endif
		break;
	case CMD_RT4D_BB_SNIFF:
#if defined(RT4D_K1_UPDATE)
		if (frame_len >= 2u) {
			rt4d_baseband_sniff(frame[1] != 0u);
		}
#endif
		break;
	case CMD_RT4D_SIM:
#if defined(RT4D_K1_UPDATE) && !defined(RT4D_FIELD_NO_VECTORS)
		// Older replay firmwares used 09 A2 as a query. Reject foreign
		// commands before they can stop live RX and retune the VFO.
		if ((frame_len == 3u || frame_len == 7u) && frame[1] <= RT4D_SIM_DSTAR &&
		    (frame[2] & 0xf0u) == 0u) {
			uint32_t hz = 145500000u;
			if (frame_len >= 7u) {
				hz = (uint32_t)frame[3] | ((uint32_t)frame[4] << 8) |
				     ((uint32_t)frame[5] << 16) | ((uint32_t)frame[6] << 24);
			}
			rt4d_diag_sim(frame[1], frame[2], hz);
		}
#endif
		break;
	case CMD_RT4D_DMR_TEST:
#if defined(RT4D_K1_UPDATE) && !defined(RT4D_FIELD_NO_VECTORS)
		if (frame_len >= 3u) {
			uint8_t op = frame[1];
			uint8_t variant = frame[2];
			uint32_t hz = 145550000u;
			uint32_t call_id = 1u;
			uint8_t cc = 1u;
			uint8_t slot = 1u;
			uint8_t call_type = 2u;
			if (frame_len >= 7u) {
				hz = (uint32_t)frame[3] | ((uint32_t)frame[4] << 8) |
				     ((uint32_t)frame[5] << 16) | ((uint32_t)frame[6] << 24);
			}
			if (frame_len >= 8u) {
				cc = frame[7];
			}
			if (frame_len >= 9u) {
				slot = frame[8];
			}
			if (frame_len >= 10u) {
				call_type = frame[9];
			}
			if (frame_len >= 14u) {
				call_id = (uint32_t)frame[10] | ((uint32_t)frame[11] << 8) |
					  ((uint32_t)frame[12] << 16) | ((uint32_t)frame[13] << 24);
			}
			rt4d_diag_dmr(op, variant, hz, cc, slot, call_type, call_id);
		}
#endif
		break;
#if defined(RT4D_K1_UPDATE) || RT4D_K1_PULL
	case CMD_RT4D_BENCH:
#if RT4D_K1_PULL
		if (frame_len >= 2u) {
			uint16_t n = 0;
			if (frame[1] == 0xe0u) n = rt4d_lcd_pull(frame+1, frame_len-1);
#if RT4D_K1_AUDIO
			else if (frame[1] == 0x52u || frame[1] == 0x53u)
				n = rt4d_audio_pull(frame+1, frame_len-1);
#endif
			if (n && n <= RT4D_HOST_TLV_MAX) {
				send_kiss(CMD_RT4D_BENCH, frame+1, n);
				break;
			}
		}
#endif
#if defined(RT4D_K1_UPDATE) && !defined(RT4D_FIELD_NO_VECTORS)
		if (frame_len >= 2u &&
		    rt4d_host_bench_decode(frame + 1u, frame_len - 1u, &bench_cmd)) {
			rt4d_diag_bench(&bench_cmd);
		}
#endif
		break;
#endif
	case CMD_RT4D_SPI:
#if defined(RT4D_K1_UPDATE) && !defined(RT4D_HOST_TEST)
		if (frame_len >= 2u) {
			spi_command(frame + 1u, frame_len - 1u);
		}
#endif
		break;
	case CMD_RETURN:
		// The host asking for command mode must not silently cut the link; the UI owns that.
		break;
	default:
		break;
	}
#endif
}

static void parse_byte(uint8_t b)
{
	if (b == FEND) {
		if (in_frame && frame_len > 0u) {
			dispatch();
		}
		in_frame = true;
		escaped = false;
		frame_len = 0u;
		return;
	}
	if (!in_frame) {
		return;
	}
	#ifdef RT4D_K1_MAINTENANCE_ONLY
	// Neither valid update request contains a reserved byte. Reject the
	// entire frame on any escape, including one just before the delimiter.
	if (b == FESC) {
		in_frame = false;
		frame_len = 0;
		return;
	}
#else
	if (b == FESC) {
		escaped = true;
		return;
	}
	if (escaped) {
		escaped = false;
		if (b == TFEND) {
			b = FEND;
		} else if (b == TFESC) {
			b = FESC;
		}
	}
#endif
	if (frame_len < sizeof(frame)) {
		frame[frame_len++] = b;
	} else {
		in_frame = false;
		frame_len = 0u;
	}
}

void rt4d_host_feed(const uint8_t *data, size_t len)
{
#if RT4D_LOCAL_PTT || defined(RT4D_K1_MAINTENANCE_ONLY)
	if (len) serial_history |= PTT_HOST_BYTE;
#endif
	for (size_t i = 0; i < len; i++) {
		uint16_t next = (uint16_t)((rx_head + 1u) & RX_RING_MASK);
		if (next == rx_tail) {
			return;	// the main loop is not keeping up; drop the rest
		}
		rx_ring[rx_head] = data[i];
		rx_head = next;
	}
#if !defined(RT4D_HOST_TEST)
	last_rx_ms = hal_millis();
#endif
}

// ---------------------------------------------------------------------------------------------------------------
// AX.25

uint16_t rt4d_ax25_fcs(const uint8_t *data, size_t len)
{
	uint16_t crc = 0xFFFFu;
	for (size_t i = 0; i < len; i++) {
		crc ^= data[i];
		for (uint8_t bit = 0; bit < 8u; bit++) {
			crc = (crc & 1u) ? (uint16_t)((crc >> 1) ^ 0x8408u) : (uint16_t)(crc >> 1);
		}
	}
	return (uint16_t)~crc;
}

size_t rt4d_hdlc_stuff(const uint8_t *in, size_t len, uint8_t *out, size_t cap)
{
	size_t bytes = 0;
	uint8_t bitpos = 0;
	uint8_t ones = 0;

	memset(out, 0, cap);
	for (size_t i = 0; i < len; i++) {
		for (int8_t b = 7; b >= 0; b--) {
			uint8_t bit = (uint8_t)((in[i] >> b) & 1u);
			if (bytes >= cap) {
				return 0u;
			}
			out[bytes] |= (uint8_t)(bit << (7 - bitpos));
			if (++bitpos == 8u) {
				bitpos = 0;
				bytes++;
			}
			if (bit != 0u) {
				if (++ones == 5u) {
					if (bytes >= cap) {
						return 0u;
					}
					// bitpos is the position of the stuffed zero in the current byte
					if (++bitpos == 8u) {
						bitpos = 0;
						bytes++;
					}
					ones = 0;
				}
			} else {
				ones = 0;
			}
		}
	}
	return bytes + (bitpos != 0u ? 1u : 0u);
}

// ---------------------------------------------------------------------------------------------------------------
// Transport

#if !defined(RT4D_HOST_TEST)

#include "pins.h"
#include "platform.h"
#include "hal_time.h"
#include "hal_watchdog.h"
#include "board.h"
#include "at32f423.h"
#include "FreeRTOS.h"
#include "task.h"

#if defined(RT4D_K1_UPDATE) && !defined(RT4D_FIELD_NO_VECTORS)
// K1 bench QUERY replies are built by the radio task and sent from this task so send_kiss() stays single-threaded.
static uint8_t bench_reply_buf[RT4D_HOST_BENCH_REPLY_LEN];

static void bench_reply_poll(void)
{
	uint16_t n = (uint16_t)sizeof(bench_reply_buf);
	if (rt4d_diag_bench_reply_take(bench_reply_buf, &n) && n != 0u) {
		send_kiss(CMD_RT4D_BENCH, bench_reply_buf, n);
	}
}
#endif

// The host link must be serviced even when the radio task is off or saving, so it gets its own task.
// 5 ms is far below a KISS command's timing and costs nothing while idle.
static void host_task(void *arg)
{
	(void)arg;
	uint32_t last = 0;
	for (;;) {
		if (rt4d_baseband_passthrough_active()) {
			rt4d_baseband_bridge_pump();
			vTaskDelay(pdMS_TO_TICKS(1));
			continue;
		}
		uint32_t now = hal_millis();
		if ((uint32_t)(now - last) > 2000u && !rt4d_baseband_sniff_active()) {
			last = now;
			// Keep raw host text from interleaving with a KISS/TLV output frame from the radio task.
			vTaskSuspendAll();
			for (const char *m = "\r\n#K1\r\n"; *m != 0; m++) {
				at32_uart_put(USART6, (uint8_t)*m);
			}
			(void)xTaskResumeAll();
		}
#if !RT4D_P25_PAIRED_DIAG
		rt4d_host_poll();
#endif
#if defined(RT4D_K1_UPDATE) && !defined(RT4D_FIELD_NO_VECTORS)
		bench_reply_poll();
#endif
		if (rt4d_baseband_sniff_active()) {
#if CONFIG_RT4D_VFO_DUAL12
			vTaskDelay(pdMS_TO_TICKS(1));
#else
			if (rt4d_baseband_sniff_pump()) {
				taskYIELD();
			} else {
				vTaskDelay(pdMS_TO_TICKS(1));
			}
#endif
			continue;
		}
		vTaskDelay(pdMS_TO_TICKS(rt4d_baseband_passthrough_active() ? 1 : 5));
	}
}

static bool host_task_started;

static void uart_send(const uint8_t *data, size_t len, void *ctx)
{
	(void)ctx;
	for (size_t i = 0; i < len; i++) {
		at32_uart_put(USART6, data[i]);
	}
}

#if defined(RT4D_K1_ECHO)
// Bounded TX: if the peripheral is misconfigured, a diagnostic must print nothing rather than hang the boot.
static void echo_put(uint8_t c)
{
	for (uint32_t i = 0; i < 200000u && (USART6->STS & USART_STS_TDBE) == 0u; i++) {
	}
	USART6->DT = c;
}

static void echo_text(const char *s)
{
	for (; *s != 0; s++) {
		echo_put((uint8_t)*s);
	}
}

static void echo_hex32(uint32_t v)
{
	static const char hex[] = "0123456789ABCDEF";
	echo_put('0');
	echo_put('x');
	for (int shift = 28; shift >= 0; shift -= 4) {
		echo_put((uint8_t)hex[(v >> shift) & 0xFu]);
	}
}

// Phase 1: poll STS/DT with USART6_IRQn still disabled. Any byte here proves PA11/PA12, MUX8, the pull-up and the
// 115200 divisor without involving the vector table or FreeRTOS. Phase 2 turns the interrupt on, so the same boot
// says whether the NVIC path works too.
void rt4d_k1_echo_boot(void)
{
	echo_text("\r\n#K1ECHO\r\n");
	echo_text("#REG BAUDR=");
	echo_hex32(USART6->BAUDR);
	echo_text(" CTRL1=");
	echo_hex32(USART6->CTRL1);
	echo_text(" MUXH=");
	echo_hex32(GPIOA->MUXH);
	echo_text(" PULL=");
	echo_hex32(GPIOA->PULL);
	echo_text(" CFGR=");
	echo_hex32(GPIOA->CFGR);
	echo_text(" IDT=");
	echo_hex32(GPIOA->IDT);
	echo_text("\r\n");

	// 10 s, long enough for a host that attaches after the reset. A progress line every 2 s includes the live STS
	// and the pin levels, so a listener that opens late still gets the register state.
	uint32_t start = hal_millis();
	uint32_t count = 0;
	uint32_t tick = start;
	while ((uint32_t)(hal_millis() - start) < 10000u) {
#if CONFIG_WATCHDOG
		hal_watchdog_feed();
#endif
		uint32_t now = hal_millis();
		uint32_t st = USART6->STS;
		if ((st & (USART_STS_RDBF | USART_STS_ROERR | USART_STS_FERR | USART_STS_NERR)) != 0u) {
			uint8_t b = (uint8_t)USART6->DT;	// reading STS then DT clears RDBF and the error flags
			echo_text("P ");
			echo_hex32(st);
			echo_text(" ");
			echo_hex32(b);
			echo_text("\r\n");
			count++;
			continue;
		}
		if ((uint32_t)(now - tick) >= 2000u) {
			tick = now;
			echo_text("#POLL ");
			echo_hex32(now - start);
			echo_text(" STS=");
			echo_hex32(st);
			echo_text(" IDT=");
			echo_hex32(GPIOA->IDT);
			echo_text("\r\n");
		}
	}
	echo_text("#POLL_END ");
	echo_hex32(count);
	echo_text("\r\n");
	NVIC_EnableIRQ(USART6_IRQn);
	echo_text("#IRQ_ON\r\n");
}
#endif

// One byte per interrupt. Reading STS then DT clears RDBF and the error flags (platform/at32f423/uart.c).
void USART6_IRQHandler(void)
{
#if defined(RT4D_K1_ECHO)
	uint32_t st = USART6->STS;
	uint8_t b = (uint8_t)USART6->DT;
	echo_text("I ");
	echo_hex32(st);
	echo_text(" ");
	echo_hex32(b);
	echo_text("\r\n");
#else
#if CONFIG_RT4D_VFO_DUAL12
	rt4d_sniff_tx_irq();
	if (!(USART6->STS & (USART_STS_RDBF | USART_STS_ROERR | USART_STS_FERR | USART_STS_NERR))) return;
#endif
	int32_t c = at32_uart_take(USART6);
#if RT4D_LOCAL_PTT || defined(RT4D_K1_MAINTENANCE_ONLY)
	// A grounded key during the boot listen window is a BREAK. Log the
	// line error, but don't mistake it or an empty interrupt for data.
	// The keypad still needs a full release after the UART lets go.
	if (c == AT32_UART_ERROR) {
		serial_history |= PTT_LINE_ERROR;
		if (line_errors < UINT8_MAX) line_errors++;
	}
#endif
	if (c >= 0) {
		uint8_t b = (uint8_t)c;
		last_rx_ms = hal_millis();
		if (rt4d_baseband_passthrough_active()) {
			// Raw bridge: queue the host's byte; the host task forwards it to USART3 unparsed.
			rt4d_baseband_passthrough_host_byte(b);
			return;
		}
		rt4d_host_feed(&b, 1u);
	}
#endif
}

#else

static void uart_send(const uint8_t *data, size_t len, void *ctx)
{
	(void)data;
	(void)len;
	(void)ctx;
}

#endif

// ---------------------------------------------------------------------------------------------------------------
// Public

#if RT4D_K1_PULL && !defined(RT4D_HOST_TEST)
static void k1_wake_arm(bool on);
#endif

void rt4d_host_init(rt4d_host_send_cb send, rt4d_host_frame_cb on_frame, void *ctx)
{
	send_cb = send != NULL ? send : uart_send;
	frame_cb = on_frame;
	frame_ctx = ctx;
	tlv_cb = NULL;
	tlv_ctx = NULL;
	rx_head = rx_tail = 0u;
	frame_len = 0u;
	in_frame = false;
	escaped = false;
	enabled = false;
	last_rx_ms = 0u;
#if RT4D_K1_PULL && !defined(RT4D_HOST_TEST)
	k1_wake_arm(true);
#endif
}

#if !defined(RT4D_HOST_TEST)
// K1 wake while PA12 is back on PTT: a host wake burst (e.g. 128 x 0x55 at 115200) makes many edges on PA12.
// A PTT press gives one edge and holds the line low, so an edge count distinguishes the host from the key.
static volatile uint32_t wake_edges;

void EXINT15_10_IRQHandler(void)
{
	if ((EXINT_INTSTS & (1u << 12)) != 0u) {
		EXINT_INTSTS = (1u << 12);
		wake_edges++;
#if RT4D_LOCAL_PTT || defined(RT4D_K1_MAINTENANCE_ONLY)
		// Keep the keypad's edge count independent of the wake window.
		// Revoke local PTT before the radio task can poll this burst.
		ptt_edges++;
		if (wake_edges >= 32u) serial_history |= PTT_HOST_WAKE;
#endif
	}
}

static void k1_wake_arm(bool on)
{
	if (on) {
		wake_edges = 0u;
		at32_exint_route(GPIOA, 12u);
		EXINT_INTEN &= ~(1u << 12);
		EXINT_POLCFG1 |= (1u << 12);
		EXINT_POLCFG2 |= (1u << 12);
		EXINT_INTSTS = (1u << 12);
		NVIC_ClearPendingIRQ(EXINT15_10_IRQn);
		NVIC_EnableIRQ(EXINT15_10_IRQn);
		EXINT_INTEN |= (1u << 12);
	} else {
		EXINT_INTEN &= ~(1u << 12);
		EXINT_INTSTS = (1u << 12);
		NVIC_DisableIRQ(EXINT15_10_IRQn);
		wake_edges = 0u;
	}
}
#endif

void rt4d_host_wake_poll(void)
{
#if !defined(RT4D_HOST_TEST)
	if (enabled) {
		return;
	}
	static uint32_t last_count, last_change_ms;
	uint32_t c = wake_edges;
	uint32_t now = hal_millis();
	if (c != last_count) {
		last_count = c;
		last_change_ms = now;
	}
	if (c >= 32u) {
		wake_edges = 0u;
		last_count = 0u;
		rt4d_host_enable(true);
		return;
	}
	if (c != 0u && (uint32_t)(now - last_change_ms) > 200u) {
		wake_edges = 0u;
		last_count = 0u;
	}
#endif
}

void rt4d_host_enable(bool on)
{
#if !defined(RT4D_HOST_TEST)
	if (on == enabled) {
		return;
	}
	if (on) {
		k1_wake_arm(false);
		last_rx_ms = hal_millis();
		at32_pin_af(GPIOA, AT32_PIN(11), RT4D_AF_USART6, false);
		at32_pin_rx(GPIOA, AT32_PIN(12), RT4D_AF_USART6, AT32_PULL_UP);
		at32_uart_start(USART6, 115200, true);
#if !defined(RT4D_K1_ECHO)
		// The echo build enables the IRQ only after its poll phase, so phase 1 runs with no interrupt at all.
		NVIC_EnableIRQ(USART6_IRQn);
		if (!host_task_started) {
			// Budgeted together with the heap in board.mk. This task can start before the UI.
			host_task_started = xTaskCreate(host_task, "k1", RT4D_HOST_STACK_WORDS, NULL, 1, NULL) == pdPASS;
		}
#endif
	} else {
		USART6->CTRL1 &= ~(USART_CTRL1_REN | USART_CTRL1_RDBFIEN);
		// PA12 is PTT again: input with a pull-up, exactly as the keypad driver expects.
		at32_pin_in(GPIOA, AT32_PIN(12), AT32_PULL_UP);
		k1_wake_arm(true);
	}
#endif
	enabled = on;
}

bool rt4d_host_enabled(void)
{
	return enabled;
}

bool rt4d_host_idle_release(uint32_t idle_ms)
{
#if RT4D_P25_PAIRED_DIAG
	// The diagnostic has TX inhibited and keeps K1 available for readout.
	(void)idle_ms;
	return false;
#endif
#if !defined(RT4D_HOST_TEST)
	if (!enabled || rt4d_baseband_passthrough_active() || rt4d_baseband_sniff_active()) {
		return false;
	}
#if RT4D_LOCAL_PTT || defined(RT4D_K1_MAINTENANCE_ONLY)
	// On a quiet boot give the pin back promptly. A host still gets
	// its full session timeout and can wake the UART at any time.
	if (!rt4d_bench_locked() && idle_ms > 500u) idle_ms = 500u;
#endif
	if ((uint32_t)(hal_millis() - last_rx_ms) < idle_ms) {
		return false;
	}
	rt4d_host_enable(false);
	return true;
#else
	(void)idle_ms;
	return false;
#endif
}

void rt4d_host_poll(void)
{
#if defined(RT4D_K1_ECHO)
	// The echo build has no KISS path: print a heartbeat instead, so a listener that attaches late still proves
	// the application is running and what PA11/PA12 read.
	static uint32_t last;
	uint32_t now = hal_millis();
	if ((uint32_t)(now - last) >= 2000u) {
		last = now;
		echo_text("#ALIVE ");
		echo_hex32(now);
		echo_text(" B=");
		echo_hex32(USART6->BAUDR);
		echo_text(" C=");
		echo_hex32(USART6->CTRL1);
		echo_text(" I=");
		echo_hex32(GPIOA->IDT);
		echo_text("\r\n");
	}
#else
	while (rx_tail != rx_head) {
		uint8_t b = rx_ring[rx_tail];
		rx_tail = (uint16_t)((rx_tail + 1u) & RX_RING_MASK);
		parse_byte(b);
	}
#endif
}

#if defined(RT4D_K1_UPDATE) && !defined(RT4D_HOST_TEST) && !defined(RT4D_K1_MAINTENANCE_ONLY)
// External SPI NOR access for the K1 codeplug writer. Request payload: [op, args...]; response data: [op, status,
// data...] in a KISS frame with CMD_RT4D_SPI. Ops: 0 INFO, 1 READ(addr u32, n u16 <= 512), 2 ERASE(addr u32),
// 3 WRITE(addr u32, n bytes), 4 RESET. `frame` is the incoming command buffer and is reused for the reply.
static void spi_command(const uint8_t *p, size_t n)
{
	uint8_t op = p[0];
	uint8_t status = 2u;	// no/usable flash or bad request
	uint16_t rlen = 0u;
	uint32_t addr = 0u;
	uint16_t arg = 0u;
	if (n >= 5u) {
		addr = (uint32_t)p[1] | ((uint32_t)p[2] << 8) | ((uint32_t)p[3] << 16) | ((uint32_t)p[4] << 24);
	}
	if (n >= 7u) {
		arg = (uint16_t)(p[5] | ((uint16_t)p[6] << 8));
	}
	bool ready = board.flash != NULL && board.flash->size != 0u;
	if (op == 0u) {
		uint32_t jedec = board.flash != NULL && board.flash->jedec != NULL ? board.flash->jedec() : 0u;
		uint32_t size = board.flash != NULL ? board.flash->size : 0u;
		status = ready ? 0u : 1u;
		frame[0] = op;
		frame[1] = status;
		frame[2] = (uint8_t)size;
		frame[3] = (uint8_t)(size >> 8);
		frame[4] = (uint8_t)(size >>16);
		frame[5] = (uint8_t)(size >>24);
		frame[6] = (uint8_t)jedec;
		frame[7] = (uint8_t)(jedec >> 8);
		frame[8] = (uint8_t)(jedec >> 16);
		frame[9] = (uint8_t)(jedec >> 24);
		send_kiss(CMD_RT4D_SPI, frame, 10u);
		return;
	}
	if (op == 1u && n == 7u && ready && arg != 0u && arg <= 512u && addr < board.flash->size &&
	    arg <= board.flash->size - addr) {
		if (board.flash->read != NULL && board.flash->read(addr, frame + 2, arg)) {
			status = 0u;
			rlen = arg;
		}
		frame[0] = op;
		frame[1] = status;
		send_kiss(CMD_RT4D_SPI, frame, (size_t)rlen + 2u);
		return;
	}
	if (op == 2u && n == 5u && ready && board.flash->erase != NULL) {
		uint32_t a = addr & ~(board.flash->erase_size - 1u);
		if (a < board.flash->size && board.flash->erase(a)) {
			status = 0u;
		}
	} else if (op == 3u && n > 5u && ready && board.flash->write != NULL && n - 5u <= 512u &&
		   addr < board.flash->size && n - 5u <= board.flash->size - addr) {
		if (board.flash->write(addr, p + 5u, (uint32_t)(n - 5u))) {
			status = 0u;
		}
	} else if (op == 4u && n == 1u) {
		frame[0] = op;
		frame[1] = 0u;
		send_kiss(CMD_RT4D_SPI, frame, 2u);
		hal_delay_ms(20u);
		__DSB();
		NVIC_SystemReset();
		return;
	} else if (!(op == 1u || op == 2u || op == 3u || op == 4u)) {
		status = 1u;
	}
	frame[0] = op;
	frame[1] = status;
	send_kiss(CMD_RT4D_SPI, frame, 2u);
}
#endif

static void send_kiss(uint8_t cmd, const uint8_t *data, size_t len)
{
	static uint8_t out[96];
	size_t used = 0;

	if (send_cb == NULL) {
		return;
	}
	// Serialize complete frames across the host task and radio task (the latter now emits
	// accepted SMS/TNC events). The task-level suspend lets USART RX interrupts continue
	// while keeping this single static staging buffer and the UART frame contiguous.
#if !defined(RT4D_HOST_TEST)
	vTaskSuspendAll();
#endif
	// Emit through a small staging buffer so a large frame does not need a large stack.
	for (size_t i = 0; i < len + 2u; i++) {
		uint8_t b;
		if (i == 0u) {
			b = FEND;
		} else if (i == 1u) {
			b = cmd;
		} else {
			b = data[i - 2u];
		}
		if (i >= 2u && b == FEND) {
			out[used++] = FESC;
			b = TFEND;
		} else if (i >= 2u && b == FESC) {
			out[used++] = FESC;
			b = TFESC;
		}
		out[used++] = b;
		if (used >= sizeof(out) - 4u) {
			send_cb(out, used, frame_ctx);
			used = 0;
		}
	}
	out[used++] = FEND;
	send_cb(out, used, frame_ctx);
#if !defined(RT4D_HOST_TEST)
	(void)xTaskResumeAll();
#endif
}

__attribute__((noinline)) void rt4d_host_send_frame(const uint8_t *ax25, size_t len)
{
	if (ax25 == NULL || len == 0u) {
		return;
	}
	send_kiss(CMD_DATA, ax25, len);
}

void rt4d_host_set_tlv_handler(rt4d_host_tlv_cb cb, void *ctx)
{
	tlv_cb = cb;
	tlv_ctx = ctx;
}

__attribute__((noinline)) bool rt4d_host_send_tlv(const uint8_t *tlv, size_t len)
{
	if (tlv == NULL || len == 0u || len > RT4D_HOST_TLV_MAX) {
		return false;
	}
	send_kiss(CMD_RT4D_TLV, tlv, len);
	return true;
}
