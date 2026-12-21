// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// RT-4D host link: KISS/SLIP framing over USART6 (PA11 TX, PA12 RX, 115200 8N1) and the AX.25 helpers a radio
// backend needs. This is transport only. It does not key the BK4819: the chip's FSK engine is FFSK 1200/1800 or
// 1200/2400, not Bell 202 (1200/2200), so it cannot carry standard APRS/AX.25 AFSK. See docs/spec/rt4d-aprs.md.
#ifndef RT4D_HOST_LINK_H
#define RT4D_HOST_LINK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define RT4D_KISS_MAX_FRAME	330u	// AX.25 UI frame with a full APRS information field
#define RT4D_HOST_TLV_MAX	612u	// one TLV fragment from the K1 gateway (DMR bearer MTU + margin)

#if RT4D_K1_PULL
uint16_t rt4d_lcd_pull(uint8_t *payload, uint16_t len);
#if RT4D_K1_AUDIO
uint16_t rt4d_audio_pull(uint8_t *payload, uint16_t len);
#endif
#endif

// One TLV fragment arrived from the host (K1 vendor KISS command 0x0D). The bytes are the complete
// TLV frame (rt4d_tlv.c) to feed toward the air bearer. Null drops them.
typedef void (*rt4d_host_tlv_cb)(const uint8_t *frame, size_t len, void *ctx);

// A complete KISS data frame arrived from the host. The bytes are the AX.25 frame without its FCS: the radio
// backend appends the FCS and does the HDLC framing.
typedef void (*rt4d_host_frame_cb)(const uint8_t *frame, size_t len, void *ctx);
// Bytes go out to the host (already KISS-encoded).
typedef void (*rt4d_host_send_cb)(const uint8_t *data, size_t len, void *ctx);

void rt4d_host_init(rt4d_host_send_cb send, rt4d_host_frame_cb frame, void *ctx);
void rt4d_host_enable(bool on);
bool rt4d_host_enabled(void);
// While the link is released (PA12 is PTT), watch PA12 edges for a host wake burst and re-enable the K1 link.
void rt4d_host_wake_poll(void);
// Release USART6/PA12 after idle_ms with no host traffic (not while a bridge/sniff is active): PA12 returns to PTT.
// Returns true when the link was released.
bool rt4d_host_idle_release(uint32_t idle_ms);

// Drain the receive ring and dispatch complete KISS frames. Call from the main loop.
void rt4d_host_poll(void);

#if defined(RT4D_K1_ECHO)
// One-boot USART6 diagnostic: print the register readback, poll STS/DT for 6 s with interrupts still off, then
// enable USART6_IRQn and echo from the handler. Proves PA12 (MUX8, pull-up), baud and the vector table separately.
void rt4d_k1_echo_boot(void);
#endif

// Queue one AX.25 frame to the host as a KISS data frame.
void rt4d_host_send_frame(const uint8_t *ax25, size_t len);

// Register the handler for host->radio TLV fragments (KISS vendor command 0x0D).
void rt4d_host_set_tlv_handler(rt4d_host_tlv_cb cb, void *ctx);
// Queue one TLV fragment to the host as a KISS vendor command 0x0D frame. False when len is 0 or
// exceeds RT4D_HOST_TLV_MAX.
bool rt4d_host_send_tlv(const uint8_t *tlv, size_t len);

// Feed bytes from the UART receive interrupt (or a test).
void rt4d_host_feed(const uint8_t *data, size_t len);

// AX.25 FCS: CRC-16/X.25 (poly 0x1021 reflected, init 0xFFFF, xorout 0xFFFF), sent low byte first.
uint16_t rt4d_ax25_fcs(const uint8_t *data, size_t len);

// HDLC bit-stuffing into out (no flags). Returns the stuffed length, or 0 if cap is too small.
size_t rt4d_hdlc_stuff(const uint8_t *in, size_t len, uint8_t *out, size_t cap);

#if defined(RT4D_K1_UPDATE) || defined(RT4D_HOST_TEST)
// K1_UPDATE-only bench control vendor command 0x06 (KISS port 0). Payload bytes after the command byte:
//   00                      STOP/CANCEL: release radio PTT and clear the bench PTT deadman.
//   01 pos_le16             SELECT CHANNEL: position (0-based) in the current zone.
//   01 zone_le16 pos_le16   SELECT CHANNEL: zone index, then position (0-based).
//   02 mode                 SET MODE: radio_mode_t (0 FM, 1 DMR, 2 P25, 3 NXDN) on the current channel/VFO.
//   03 hz_le32              VFO TUNE: set the RX frequency and enter the VFO (TX follows RX unless split).
//   04 on [timeout_le16]    PTT: on=0 releases; on=1 keys the core PTT for timeout ms (default 5000,
//                           clamped 100..15000) with a radio-task watchdog and host-idle release.
//   05                      QUERY: request one KISS reply (command 0x06, 31-byte payload below).
// QUERY reply payload (little-endian):
//   [05, state, mode, flags, bw, color_code, timeslot,
//    zone_lo, zone_hi, pos_lo, pos_hi, size_lo, size_hi,
//    rx_hz(4), tx_hz(4), req_handled(4), req_dropped(4), ptt_remaining_ms(2)]
//   state: radio_state_t; mode: radio_mode_t; flags: bit0 VFO, bit1 bench PTT held, bit2 zone position
//   ready, bit3 host link enabled, bit4 simulator active, bit5 VFO auto-detect active, bit6 VFO auto FM
//   fallback. ptt_remaining_ms is 0 when no bench PTT is held (clamped to 0xFFFF).
// Other commands send no reply; send a QUERY and wait for its reply to serialize the radio-task mailbox.
#define RT4D_HOST_BENCH_REPLY_LEN 31u

typedef struct {
	uint8_t op;	// subop 0..5
	uint8_t u8;	// mode (op 2) or PTT on/off (op 4)
	uint16_t a;	// SELECT position (op 1) or PTT timeout ms (op 4, 0 = default)
	uint16_t b;	// SELECT zone (op 1; 0xFFFF = keep current zone)
	uint32_t hz;	// VFO tune frequency (op 3)
} rt4d_host_bench_cmd_t;

// Decode one 0x06 payload (bytes after the KISS command byte). False for malformed/truncated/unknown payloads.
bool rt4d_host_bench_decode(const uint8_t *payload, size_t len, rt4d_host_bench_cmd_t *out);
#endif

#if RT4D_RX_WITNESS
enum { RT4D_RX_WITNESS_OP = 0x52, RT4D_RX_WITNESS_WORDS = 9 };
void rt4d_rx_witness(uint32_t out[RT4D_RX_WITNESS_WORDS]);
#endif

#if RT4D_RX_ADMISSION_WITNESS
enum { RT4D_RX_ADMISSION_OP = 0x53, RT4D_RX_ADMISSION_WORDS = 12,
       RT4D_RX_ADMISSION_P25 = 2, RT4D_RX_ADMISSION_NXDN = 3 };
void rt4d_rx_admission_witness(uint8_t mode, uint32_t out[RT4D_RX_ADMISSION_WORDS]);
#endif

#endif
