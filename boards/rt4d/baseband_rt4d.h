// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// RT-4D DMR baseband link: USART3 at 115200 8N1 on PA6 (RX) and PA7 (TX), with PB1 as the power/reset gate. Frames
// are 0x68 ... 0x10 with a big-endian length and a big-endian one's-complement sum (hardware-rt4d.md, "DMR baseband").
#ifndef RT4D_BASEBAND_H
#define RT4D_BASEBAND_H

#include <stdint.h>
#include <stdbool.h>
#include "audio_bridge.h"

#define RT4D_BB_START	0x68u
#define RT4D_BB_END	0x10u
#define RT4D_BB_OVERHEAD	9u	// start, command, two bytes, checksum, length and the end byte
#define RT4D_BB_MAX_PAYLOAD	0x1FFu

// P25/NXDN symbol stream frames from the patched HF6853: 5F 5F len_hi len_lo payload[len] 55 AA,
// payload D1 06 + 36 packed dibits (4800 sym/s: 144 symbols; 2400 sym/s: first 18 bytes = 72 symbols).
#define RT4D_TAP_START	0x5Fu
#define RT4D_TAP_BYTES	36u

// Generic discriminator-sample stream from the patched HF6853 (B5 opt 6 mode 2), usable by any mode the AT32
// soft modem fits (P25 Phase 2 H-DQPSK 6000 sym/s first; wider-band modes depend on the ring/decimal rate):
//   5F 5F 00 B6 D1 07 <180 bytes> 55 AA          (188 bytes per 30 ms block)
// The 180 data bytes hold 360 samples at 12 kSa/s, 4-bit signed two's-complement nibbles, high nibble first
// (sample 0 in bits 7..4 of byte 0). The cave removes the block mean and scales each 30 ms block by a power of
// two (so the block mean absolute deviation is 2..4 nibble units); a nibble is a relative discriminator level,
// not a fixed frequency. The AT32 soft modem therefore opens with rx_counts_per_khz = 0 (level tracked) and
// dequantizes at RT4D_D107_COUNTS_PER_LSB counts per nibble.
#define RT4D_D107_RATE_HZ	12000u
#define RT4D_D107_SAMPLES	360u	// 30 ms at 12 kSa/s
#define RT4D_D107_BYTES		180u	// nibble-packed samples
#define RT4D_D107_PAYLOAD_TAG	0x07u
#define RT4D_D107_PAYLOAD_LEN	(2u + RT4D_D107_BYTES)	// D1 07 + 180 bytes = 182 (0x00B6)
#define RT4D_D107_FRAME_BYTES	(6u + RT4D_D107_PAYLOAD_LEN)	// 188
#define RT4D_D107_COUNTS_PER_LSB	750	// 1000 counts/kHz if the cave's nominal 750 Hz/LSB scale holds
#if CONFIG_DSTAR_D107
#define RT4D_D107_FRAMES 5u // one retained record and four waiting
// Radio task only. Flush/reset revokes the lease. Peek does not advance the FIFO.
bool rt4d_d107_claim(void);
#if RT4D_MIXED_CHANNEL_RX
bool rt4d_d107_takeover(void);
#endif
bool rt4d_d107_owned(void);
const uint8_t *rt4d_d107_peek(uint32_t *missing);
void rt4d_d107_consume(void);
#elif CONFIG_RT4D_VFO_DUAL12
#define RT4D_D107_FRAMES 4u

#else
#define RT4D_D107_FRAMES 2u
#endif
#if CONFIG_RT4D_VFO_DUAL12
const uint8_t *rt4d_vfo_sample_peek(bool *gap);
void rt4d_vfo_sample_consume(void);
#endif

// The power gate: low for 200 ms, then high, before the first frame
void rt4d_baseband_power_on(void);
// Drop PB1 and park the link. The HF6853 drives its own copy of the BK4819 3-wire bus through 100R resistors
// (schematic sheets DIG/RF); the stock firmware holds PB1 low in the analog FM path so only the AT32 drives it.
void rt4d_baseband_power_off(void);
#if RT4D_FAST
bool rt4d_bb_sleep(void);
bool rt4d_bb_sleeping(void);
bool rt4d_bb_resume(void);
#endif
// True while PB1 is up and the USART3 link owns the HF6853.
bool rt4d_baseband_hw_ready(void);

// Configure USART3 (PA6 RX / PA7 TX, 115200 8N1) and the receive ring. Call power_on first.
void rt4d_baseband_init(void);
// Same once per power-on/reset; later calls keep the running link and queues intact (VFO auto-detect tunes).
// Returns true when this call initialized the link (caller may need the baseband boot delay).
bool rt4d_baseband_ensure_init(void);

// Bounded HF6853 application boot wait (68 1a 00 00 ...): hardware init polls the USART3 ring while yielding
// for up to RT4D_BB_BOOT_WAIT_MS after PB1 release/250 ms startup settle, so a cold module (~1.5 s boot) is
// ready before DMR/air setup. A missing notification times out bounded and leaves fail-closed ACK checks in
// force. The wait yields/feeds the watchdog; it never spins past the timeout.
#define RT4D_BB_BOOT_WAIT_MS	2000u
bool rt4d_baseband_boot_seen(void);
void rt4d_baseband_boot_reset(void);
bool rt4d_baseband_wait_boot(uint32_t timeout_ms);
#if defined(RT4D_HOST_TEST)
// Test-only observation seam for boot/reset hooks (no target state).
void rt4d_baseband_set_test_boot_hooks(void (*air_fn)(void), void (*rt_fn)(void));
#endif
#if defined(RT4D_BB_TRACE)
// Diagnostic buffered trace pump (drained from the radio status loop) and whole-line drop count.
void rt4d_baseband_trace_pump(void);
uint32_t rt4d_baseband_trace_dropped_count(void);
#endif

// Raw recovery pass-through: USART6 (K1) <-> USART3 (HF6853), bytes forwarded in the interrupts, while the
// normal 0x68 parser and poll are suspended. Entering pulses PB1 (power_on) so the BK7252 bootloader sees the
// host's connect frame. Call from the host link, not from an interrupt.
void rt4d_baseband_passthrough(bool on);
bool rt4d_baseband_passthrough_active(void);
// Clean DMR update bridge for the diagnostic build: no debug text, red LED, auto-reset on idle.
void rt4d_baseband_dmr_update_enter(void);
void rt4d_baseband_dmr_update_exit(void);
bool rt4d_baseband_passthrough_clean(void);
// Queue one host->module byte from the USART6 interrupt (refreshes the bridge idle timer).
void rt4d_baseband_passthrough_host_byte(uint8_t b);
// Drain both bridge queues to the USARTs; call from the K1 host task while the bridge is active.
void rt4d_baseband_bridge_pump(void);
// Diagnostic counters (K1 diagnostics).
uint32_t rt4d_baseband_replies_count(void);
// Bounded trace ring helper (used by the diagnostic BB_TRACE build, host-testable): whole-line enqueue
// refuses to split a line, counts dropped lines, and keeps at most size-1 bytes.
typedef struct {
	volatile uint8_t *buf;
	uint16_t size;
	volatile uint16_t head;
	volatile uint16_t tail;
	volatile uint32_t dropped;
} rt4d_trace_ring_t;
void rt4d_trace_ring_init(rt4d_trace_ring_t *r, volatile uint8_t *buf, uint16_t size);
bool rt4d_trace_ring_put(rt4d_trace_ring_t *r, uint8_t b);
bool rt4d_trace_ring_get(rt4d_trace_ring_t *r, uint8_t *b);
bool rt4d_trace_ring_put_line(rt4d_trace_ring_t *r, char dir, uint32_t ms,
			      const uint8_t *frame, uint16_t n);
uint32_t rt4d_baseband_tap_seen_count(void);
// Opt-in development integration (RT4D_REFW_DMR_RX01=y build option, default off): the donor MIT
// DMR RX-01 parser is the single framing/checksum/consumer parser for inbound 0x68 controller
// frames on the baseband byte path. It only stores an opaque one-shot 32-byte data item for an
// accepted identifier 0x60 long event; no text/alias/GPS interpretation, audio, call routing,
// outbound response or other effect is implemented. Accepted tag-2 items are captured into a
// bounded two-slot ingress FIFO (one per single-step accepted frame) so adjacent uploads stay
// separately serviceable; excess/simultaneous arrivals remain open per the frozen contract.
// Existing queues/events and 5F5F patched tap frames keep their prior path. State resets with
// baseband boot/power/init state.
#if defined(RT4D_REFW_DMR_RX01) && RT4D_REFW_DMR_RX01
#define RT4D_REFW_DMR_BLOCK_BYTES 32u
// Accepted identifier-07 tag-2 notification intent. It carries no message text.
typedef struct {
	uint8_t status;
	uint8_t selection;
} rt4d_refw_dmr_notification_t;
bool rt4d_baseband_refw_dmr_notification_pop(rt4d_refw_dmr_notification_t *out);
uint32_t rt4d_baseband_refw_dmr_notification_dropped_count(void);
bool rt4d_baseband_refw_dmr_last_status(uint8_t identifier, uint8_t *status_out);
bool rt4d_baseband_refw_dmr_has_pending(void);
bool rt4d_baseband_refw_dmr_service_data(uint8_t *descriptor_out,
					 uint8_t block_out[RT4D_REFW_DMR_BLOCK_BYTES]);
void rt4d_baseband_refw_dmr_cleanup(void);
uint32_t rt4d_baseband_refw_dmr_accepted_count(void);
uint32_t rt4d_baseband_refw_dmr_rejected_count(void);
// Status/probe observations (no transmit/audio/route effect): valid tag-2 0x60 receipts, accepted
// long-event pending items, one-shot deliveries, queue occupancy, last descriptor and FIFO drops.
uint32_t rt4d_baseband_refw_dmr_rx60_count(void);
uint32_t rt4d_baseband_refw_dmr_pending60_count(void);
uint32_t rt4d_baseband_refw_dmr_delivered_count(void);
uint8_t rt4d_baseband_refw_dmr_last_delivered_descriptor(void);
uint32_t rt4d_baseband_refw_dmr_pending_count(void);
// Incremented whenever a valid tag-2 0x60 item arrives while the two-slot ingress FIFO is full.
uint32_t rt4d_baseband_refw_dmr_pending_dropped_count(void);
void rt4d_baseband_refw_dmr_reset(void);
#endif
// Diagnostic byte/frame counters (USART3 bytes, RX errors, 5F magic bytes, D1 06/D1 07/D1 08 frames, bad tap frames).
uint32_t rt4d_baseband_rx_bytes_count(void);
uint32_t rt4d_baseband_rx_errors_count(void);
uint32_t rt4d_baseband_rx_overflow_count(void);
uint32_t rt4d_baseband_rx_reject_count(void);
uint32_t rt4d_baseband_tap_magic_count(void);
uint32_t rt4d_baseband_d106_count(void);
uint32_t rt4d_baseband_d107_count(void);
uint32_t rt4d_baseband_d108_count(void);
uint32_t rt4d_baseband_tap_bad_count(void);
// Bench raw sniffer: mirror every HF6853 byte to K1 while the normal parser runs.
void rt4d_baseband_sniff(bool on);
bool rt4d_baseband_sniff_active(void);
uint32_t rt4d_baseband_sniff_bytes_count(void);
void rt4d_sniff_tx_irq(void);
bool rt4d_baseband_sniff_pump(void);

// Write a whole frame and wait up to timeout_ms for a reply carrying the same command with reply status
// a1=0/a2=0. A matching frame with a nonzero status fails closed (and is counted as a reject), never an ACK.
// A B5 timeout blocks further B5 writes until the delayed reply drains or a valid boot starts a new session.
bool rt4d_baseband_send(const uint8_t *frame, uint16_t len, uint16_t timeout_ms);

// Immediately after a failed 06 command, distinguish a matched nonzero status from a lost ACK.
bool rt4d_baseband_call_rejected(void);

// Write a whole frame without waiting. Legacy transports may have silent commands.
// False when the baseband link is not ready. A successful write does not prove acceptance.
bool rt4d_baseband_send_noack(const uint8_t *frame, uint16_t len);

#if defined(RT4D_HOST_TEST)
// Host-test transport seams: tx records TX frames and returns scripted ACK results; reply optionally
// supplies rt4d_baseband_last_reply() for callers checking B5 extended ACK payload bytes. NULL keeps
// the no-baseband stubs (senders fail cleanly). `wait_ack` matches send vs _send_noack.
extern bool (*rt4d_host_baseband_tx)(const uint8_t *frame, uint16_t len, bool wait_ack, uint16_t timeout_ms);
extern bool (*rt4d_host_baseband_reply)(uint8_t *cmd, const uint8_t **payload, uint16_t *len);
// Host-only optional cold/warm init seam for actual-board harness tests (NULL = legacy false).
extern bool (*rt4d_host_baseband_ensure_init)(void);
// Parser status-matcher seam: arm a wait for `cmd`, feed frames with rt4d_baseband_sim_feed(), then read
// whether a status-0 reply was accepted or a status-nonzero reply was rejected; clear between cases.
// Clearing an unresolved B5 wait models a timeout.
// arm_frame mirrors rt4d_baseband_send()'s request inspection (BE stop payload allows status 1).
void rt4d_host_reply_wait_arm(uint8_t cmd);
void rt4d_host_reply_wait_arm_frame(const uint8_t *frame, uint16_t len);
bool rt4d_host_reply_wait_hit(void);
bool rt4d_host_reply_wait_rejected(void);
void rt4d_host_reply_wait_clear(void);
#endif

// Drain the receive ring and parse every complete frame. Call from the main loop. The last reply is kept for
// rt4d_baseband_last_reply(). A synchronous B5 wait keeps its first matched reply through that poll.
void rt4d_baseband_poll(void);
// Radio task only. No partial record and no unread USART3 bytes.
bool rt4d_baseband_between_frames(void);
bool rt4d_baseband_last_reply(uint8_t *cmd, const uint8_t **payload, uint16_t *len);
// A zero-byte B5 status-0 ACK is a valid command ACK (last_reply len=0) but is NOT the patched extended ACK:
// B5 options 2..7 consumers require len>=1 before trusting the free/count payload byte.

// Number of complete D1 06 records waiting for the next service poll.
uint8_t rt4d_baseband_rx_pending(void);
typedef enum { RT4D_D106_EMPTY, RT4D_D106_READY, RT4D_D106_GAP } rt4d_d106_result_t;
// Pop one symbol record. GAP means earlier records were lost before this one was queued.
rt4d_d106_result_t rt4d_baseband_rx_pop(uint8_t out[RT4D_TAP_BYTES]);
// Drop queued and partially received symbol records (retune / session restart).
void rt4d_baseband_rx_flush(void);

// One 80-byte 8 kSa/s G.711 mu-law record queued from a 5F5F D1 08 audio frame.
bool rt4d_baseband_audio_pop(uint8_t out[RT4D_AUDIO_SAMPLES]);

// One 9-byte compressed voice frame queued from a module->host 0x54 upload (0x52 recording enabled).
#define RT4D_VOICE_FRAME_BYTES	9u
bool rt4d_baseband_voice_pop(uint8_t out[RT4D_VOICE_FRAME_BYTES]);
// True for a whole module->host 0x54 voice upload frame (a1=0x02 response, 9 bytes), copying its payload
bool rt4d_baseband_parse_voice_upload(const uint8_t *frame, uint16_t len, uint8_t out[RT4D_VOICE_FRAME_BYTES]);

// One module->host 0x07 SMS upload (manual format 1/2): type (1 individual/2 all/9 group), dest/src IDs
// (big-endian in the frame), smslen and data bytes. One slot: a second upload before pop is counted as dropped.
#define RT4D_BB_SMS_MAX		145u
typedef struct {
	uint8_t type;
	bool has_src;
	uint8_t len;
	uint32_t dest;
	uint32_t src;
	uint8_t data[RT4D_BB_SMS_MAX];
} rt4d_bb_sms_t;
// Admit addressed SMS for this configured owner and optional group, discarding any old pending upload.
void rt4d_baseband_sms_address(uint32_t own_id, uint32_t group_id);
bool rt4d_baseband_sms_pop(rt4d_bb_sms_t *out);
uint32_t rt4d_baseband_sms_dropped_count(void);
// Drop any queued 0x07 upload and clear its drop counter (leave/abort/init).
void rt4d_baseband_sms_flush(void);

// One module->host 0x62 monitor/call report upload (a1=2; V5.2 monitor contract): call_type, destination,
// source and receive color code. This is the normal stock-DMR call-state report, separate from command ACKs.
// Both report formats expose numeric DMR IDs. The original frames and
// last-reply payloads retain the module's packed decimal wire bytes.
#define RT4D_BB_MONITOR_MIN	10u
typedef struct {
	uint8_t call_type;
	uint8_t rxcc;
	uint32_t dest;
	uint32_t src;
} rt4d_bb_monitor_t;
// Decode a native 06/02/60 voice start without consuming a report or
// changing activity. Its payload has no color code, so rxcc is 0xff.
bool rt4d_baseband_parse_call_start(const uint8_t *frame, uint16_t len, rt4d_bb_monitor_t *out);
bool rt4d_baseband_parse_monitor_upload(const uint8_t *frame, uint16_t len, rt4d_bb_monitor_t *out);
// One queued 0x62 monitor report (one slot; a report arriving before pop counts as dropped), or false when none.
bool rt4d_baseband_monitor_pop(rt4d_bb_monitor_t *out);
uint32_t rt4d_baseband_monitor_dropped_count(void);
void rt4d_baseband_monitor_flush(void);

// Stock-DMR native receive stage counters (0x59 activity, 0x06 metadata, 0x07 data, 0x54 voice upload,
// 0x62 monitor, unmapped 0x3e, and K1-raw-ring drops). Counts are saturating 4-bit test/stage observability
// in one 32-bit word (exact-fill bench RAM budget).
bool rt4d_baseband_dmr_rx_active(void);
// True only while active indication is from native voice/call metadata, not a data-only 0x07 upload.
#if RT4D_IDLE_WATCH
// Ordered voice boundary from validated uploads. Reset before monitor entry.
enum { WATCH_NONE, WATCH_START, WATCH_END };
uint8_t rt4d_watch_voice(void);
void rt4d_watch_reset(void);
#endif
bool rt4d_baseband_dmr_rx_call_active(void);
// Snapshot of active native 06 voice. Zero IDs mean unavailable. No monitor report is consumed.
bool rt4d_baseband_dmr_rx_call(rt4d_bb_monitor_t *out);
void rt4d_baseband_dmr_rx_reset(void);
// Board poll clock, also usable for deterministic host replays.
void rt4d_baseband_dmr_service(uint32_t now);
uint8_t rt4d_baseband_n59_count(void);
uint8_t rt4d_baseband_n06_count(void);
uint8_t rt4d_baseband_n07_count(void);
uint8_t rt4d_baseband_n54_count(void);
uint8_t rt4d_baseband_n62_count(void);
uint8_t rt4d_baseband_n3e_count(void);
uint8_t rt4d_baseband_sniff_drop_count(void);

// One 180-byte nibble-packed discriminator record queued from a 5F5F D1 07 sample frame, or false when none.
bool rt4d_baseband_sample_pop(uint8_t out[RT4D_D107_BYTES]);
// Drop any queued D1 07 records (retune / session restart).
void rt4d_baseband_sample_flush(void);
// Decode a D1 07 payload (D1 07 + 180 bytes, len = 182) into signed nibbles (-8..7) or soft-modem sample counts.
bool rt4d_d107_payload(const uint8_t *payload, uint16_t len, int8_t nibbles[RT4D_D107_SAMPLES]);
void rt4d_d107_unpack(const uint8_t data[RT4D_D107_BYTES], int16_t out[RT4D_D107_SAMPLES]);
// Unpack `n` samples starting at sample `first` into counts (first + n <= 360); used to feed the soft modem in
// small chunks without a 720-byte static buffer.
void rt4d_d107_unpack_range(const uint8_t data[RT4D_D107_BYTES], uint16_t first, uint16_t n,
			    int16_t *out);
// Pack nibbles (-8..7) into the D1 07 data layout (tests and the on-chip simulator).
void rt4d_d107_pack(const int8_t nibbles[RT4D_D107_SAMPLES], uint8_t data[RT4D_D107_BYTES]);

// Diagnostic on-chip receive simulator: inject raw HF6853 bytes into the normal parser/queue path.
void rt4d_baseband_sim_feed(const uint8_t *data, uint16_t len);

// ── P25 Phase 2 H-CPM TX provider glue (B5 opt 5 mode 2 / B5 opt 2 bursts) ──
// One B5 opt 2 burst carries 180 symbols (45 packed dibits) = two 15 ms cave half-slots / one 30 ms TDMA slot.
// The provider paces the 12 logical 30 ms burst places, sends B5 opt 5 [5,2,cfg] when the cave mode is configured,
// repeats B5 opt 5 [5,2] to refresh free FIFO space without resetting reader/cfg state, queues each due 45-byte burst
// with B5 opt 2, and starts/stops the stock calibration transmitter around the transmission. RX stream state (B5 opt
// 6) is independent of the TX mode and is left untouched; if an aborted transmission could leave FIFO bytes behind,
// the next start clears via B5 opt 4 and asks the board to restore the active RX mode.
#define RT4D_P2_TX_BURST_BYTES	45u
#define RT4D_P2_TX_PLACES	12u
#define RT4D_P2_TX_HALF_SLOT_US	15000u
#define RT4D_P2_TX_SLOT_US	30000u
#define RT4D_P2_CFG_GATE	0x01u	// TDMA gate: alternating 60 ms two-slot frames
#define RT4D_P2_CFG_SLOT1	0x02u	// active slot parity 1 (half-slots 2/3); 0 = half-slots 0/1
#define RT4D_P2_CFG_ENV		0x04u	// 1 ms sin^2 edge envelope (effective with gate)
#define RT4D_P2_CFG_GUARD	0x08u	// 6+6 inbound guard symbols forced to level 0
#define RT4D_P2_TX_CFG_CONTINUOUS	RT4D_P2_CFG_GUARD

typedef struct {
	// Send a patched B5 command payload (payload[0] = option) and return the extended ACK free byte count.
	bool (*b5)(const uint8_t *payload, uint16_t len, uint8_t *free_out, void *ctx);
	// Stock B5 remote start (true) / stop (false) of the calibration transmitter.
	bool (*stock)(bool start, void *ctx);
	// Drive one 30 ms burst place; true when a burst is due for the granted logical channel (45 packed bytes).
	bool (*slot)(uint8_t pos, uint8_t burst[RT4D_P2_TX_BURST_BYTES], void *ctx);
	// Optional: re-enable the active B5 opt 6 RX stream after an opt 4 clear.
	bool (*rx_restore)(void *ctx);
} rt4d_p2_tx_ops_t;

typedef struct {
	const rt4d_p2_tx_ops_t *ops;
	void *ctx;
	bool active;		// configured; service() drives the slot clock / drain
	bool keyed;		// stock start was sent; stock stop is owed
	bool failed;		// bus/command failure; service stops and reports inactive
	bool dirty;		// an abort may have left FIFO bytes; next begin clears via opt 4
	bool fifo_dirty;	// a burst was queued since the FIFO was last seen empty
	uint8_t cfg;
	uint8_t free_bytes;	// last extended ACK free count (0..127)
	uint8_t pos;		// next 30 ms place 0..11
	uint32_t next_us;	// deadline of `pos` (30 ms cadence)
	uint32_t drain_since_us;	// when the FIFO first showed empty after core DONE
	uint32_t begins, places, bursts, refreshes, overflow, send_fails, key_fails, ends, aborts;
} rt4d_p2_tx_provider_t;

// cfg for a granted logical channel slot (0/1): always guard; optional gate + parity mapped to the channel's
// alternating inbound places and 1 ms envelope (envelope only applies with the gate in the cave).
uint8_t rt4d_p2_tx_cfg_select(uint8_t slot, bool gate, bool envelope);
void rt4d_p2_tx_provider_init(rt4d_p2_tx_provider_t *p, const rt4d_p2_tx_ops_t *ops, void *ctx);
bool rt4d_p2_tx_provider_begin(rt4d_p2_tx_provider_t *p, uint8_t cfg, uint32_t now_us);
void rt4d_p2_tx_provider_abort(rt4d_p2_tx_provider_t *p);
// Drive the 30 ms place clock while core_active, or drain the FIFO for 30 ms after core DONE then stock stop.
// Returns true while the provider still needs service.
bool rt4d_p2_tx_provider_service(rt4d_p2_tx_provider_t *p, uint32_t now_us, bool core_active);
bool rt4d_p2_tx_provider_refresh(rt4d_p2_tx_provider_t *p, uint8_t *free_out);
static inline bool rt4d_p2_tx_provider_active(const rt4d_p2_tx_provider_t *p)
{
	return p != 0 && p->active;
}

// The frame's checksum: big-endian 16-bit words summed with carries folded, then inverted. The caller leaves bytes 4
// and 5 at 0xFF while building
uint16_t rt4d_baseband_sum(const uint8_t *frame, uint16_t len);

// Lay out a frame into out (RT4D_BB_OVERHEAD + len bytes) and return its length
uint16_t rt4d_baseband_build(uint8_t *out, uint8_t cmd, uint8_t b2, uint8_t b3,
			     const void *payload, uint16_t len);

// True for a whole frame that passes the checksum; points at its payload
bool rt4d_baseband_parse(const uint8_t *frame, uint16_t len, uint8_t *cmd, uint8_t *b2,
			 uint8_t *b3, const uint8_t **payload, uint16_t *payload_len);

#endif
