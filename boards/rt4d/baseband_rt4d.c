// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// RT-4D DMR baseband frames (hardware-rt4d.md, "DMR baseband"): the frame layout and checksum measured on the wire,
// and the PB1 power order. Interoperability facts; the implementation is original.
#include <string.h>
#include "baseband_rt4d.h"
#include "audio_bridge.h"
#include "config.h"
#if RT4D_FIELD_AUDIO
#define FIELD_AUDIO_IMPLEMENTATION
#include "field_audio.h"
#endif
#if RT4D_LOCAL_PTT || defined(RT4D_K1_MAINTENANCE_ONLY)
#include "local_ptt.h"
#endif
#if RT4D_R2_SHARED_RX
#include "radio/radio_p25.h"
#if !CONFIG_DSTAR_D107 || !CONFIG_P25 || CONFIG_P25_PHASE2 || CONFIG_NXDN
#error "Shared samples need exclusive D107, P25 idle loan, no Phase 2 or NXDN"
#endif
#endif
#if defined(RT4D_REFW_DMR_RX01) && RT4D_REFW_DMR_RX01
#include "refw/dmr_rx.h"
#endif
#if !defined(RT4D_HOST_TEST)
#include "pins.h"
#include "power_hold.h"
static power_hold_t modem_hold;
#include "rf_rt4d.h"
#include "platform.h"
#include "hal_time.h"
#include "hal_watchdog.h"
#endif

#define HDR	4u	// start, command and the two command bytes

// Fail-closed module-boot reset hooks: target board/air modules provide the reset definitions; host
// tests may install observation callbacks without adding target RAM or weak-symbol collisions.
#if defined(RT4D_HOST_TEST)
static void (*host_boot_air_hook)(void);
static void (*host_boot_rt_hook)(void);
void rt4d_baseband_set_test_boot_hooks(void (*air_fn)(void), void (*rt_fn)(void))
{
	host_boot_air_hook = air_fn;
	host_boot_rt_hook = rt_fn;
}
static void baseband_call_boot_hooks(void)
{
	if (host_boot_air_hook != NULL) host_boot_air_hook();
	if (host_boot_rt_hook != NULL) host_boot_rt_hook();
}
#else
#if CONFIG_AIR
extern void rt4d_air_on_baseband_boot(void);
#endif
extern void rt4d_rt4d_on_baseband_boot(void);
static void baseband_call_boot_hooks(void)
{
#if CONFIG_AIR
	rt4d_air_on_baseband_boot();
#endif
	rt4d_rt4d_on_baseband_boot();
}
#endif
static void baseband_rx_ring_reset(void);

void rt4d_baseband_power_on(void)
{
#if !defined(RT4D_HOST_TEST)
	modem_hold.parked = false; // Full recovery pulse.
	at32_pin_out(GPIOB, AT32_PIN(1), false, false);
	hal_delay_ms(200);
	at32_pin_write(GPIOB, AT32_PIN(1), true);
#endif
}

static uint16_t fold(uint32_t sum)
{
	while ((sum >> 16) != 0) {
		sum = (sum & 0xFFFFu) + (sum >> 16);
	}
	return (uint16_t)~sum;
}

uint16_t rt4d_baseband_sum(const uint8_t *frame, uint16_t len)
{
	uint32_t sum = 0;
	uint16_t i = 0;
	for (; i + 1u < len; i += 2u) {
		sum += (uint16_t)((uint16_t)frame[i] << 8 | frame[i + 1u]);
	}
	if (i < len) {
		sum += (uint32_t)frame[i] << 8;
	}
	return fold(sum);
}

uint16_t rt4d_baseband_build(uint8_t *out, uint8_t cmd, uint8_t b2, uint8_t b3,
			     const void *payload, uint16_t len)
{
	out[0] = RT4D_BB_START;
	out[1] = cmd;
	out[2] = b2;
	out[3] = b3;
	out[4] = 0xFFu;	// the sum counts these as 0xFFFF
	out[5] = 0xFFu;
	out[6] = (uint8_t)(len >> 8);
	out[7] = (uint8_t)len;
	if (len != 0) {
		memcpy(out + HDR + 4u, payload, len);
	}
	out[HDR + 4u + len] = RT4D_BB_END;
	uint16_t n = (uint16_t)(len + RT4D_BB_OVERHEAD);
	uint16_t sum = rt4d_baseband_sum(out, n);
	out[4] = (uint8_t)(sum >> 8);
	out[5] = (uint8_t)sum;
	return n;
}

bool rt4d_baseband_parse(const uint8_t *frame, uint16_t len, uint8_t *cmd, uint8_t *b2,
			 uint8_t *b3, const uint8_t **payload, uint16_t *payload_len)
{
	if (len < RT4D_BB_OVERHEAD || frame[0] != RT4D_BB_START) {
		return false;
	}
	uint16_t n = (uint16_t)((uint16_t)frame[6] << 8 | frame[7]);
	if (n > RT4D_BB_MAX_PAYLOAD || n + RT4D_BB_OVERHEAD > len) {
		return false;
	}
	if (frame[HDR + 4u + n] != RT4D_BB_END) {
		return false;
	}
	uint16_t sent = (uint16_t)((uint16_t)frame[4] << 8 | frame[5]);
	uint32_t sum = 0;
	uint16_t i = 0;
	for (; i + 1u < n + RT4D_BB_OVERHEAD; i += 2u) {
		sum += i == 4u ? 0xFFFFu : (uint16_t)((uint16_t)frame[i] << 8 | frame[i + 1u]);
	}
	if (i < n + RT4D_BB_OVERHEAD) {
		sum += (uint32_t)frame[i] << 8;
	}
	if (sent != fold(sum)) {
		return false;
	}
	*cmd = frame[1];
	*b2 = frame[2];
	*b3 = frame[3];
	*payload = frame + HDR + 4u;
	*payload_len = n;
	return true;
}

static bool voice_upload_payload(const uint8_t *payload, uint16_t plen,
				 uint8_t out[RT4D_VOICE_FRAME_BYTES])
{
	if (payload == NULL || plen != RT4D_VOICE_FRAME_BYTES) {
		return false;
	}
	if (out != NULL) {
		memcpy(out, payload, RT4D_VOICE_FRAME_BYTES);
	}
	return true;
}

bool rt4d_baseband_parse_voice_upload(const uint8_t *frame, uint16_t len, uint8_t out[RT4D_VOICE_FRAME_BYTES])
{
	uint8_t cmd, b2, b3;
	const uint8_t *payload;
	uint16_t plen;

	if (!rt4d_baseband_parse(frame, len, &cmd, &b2, &b3, &payload, &plen) || cmd != 0x54u || b2 != 2u) {
		return false;
	}
	return voice_upload_payload(payload, plen, out);
}

// ── Bounded diagnostic trace ring (host-testable; hardware BB_TRACE reuses idle pt_host_ring) ──
void rt4d_trace_ring_init(rt4d_trace_ring_t *r, volatile uint8_t *buf, uint16_t size)
{
	if (r == NULL) {
		return;
	}
	r->buf = buf;
	r->size = size;
	r->head = 0u;
	r->tail = 0u;
	r->dropped = 0u;
}

static uint16_t trace_used(const rt4d_trace_ring_t *r)
{
	return r->head >= r->tail ? (uint16_t)(r->head - r->tail)
				  : (uint16_t)(r->size - r->tail + r->head);
}

bool rt4d_trace_ring_put(rt4d_trace_ring_t *r, uint8_t b)
{
	if (r == NULL || r->buf == NULL || r->size < 2u) {
		return false;
	}
	uint16_t next = (uint16_t)((r->head + 1u) % r->size);
	if (next == r->tail) {
		r->dropped++;
		return false;
	}
	r->buf[r->head] = b;
	r->head = next;
	return true;
}

bool rt4d_trace_ring_get(rt4d_trace_ring_t *r, uint8_t *b)
{
	if (r == NULL || r->buf == NULL || r->size < 2u || b == NULL || r->head == r->tail) {
		return false;
	}
	*b = r->buf[r->tail];
	r->tail = (uint16_t)((r->tail + 1u) % r->size);
	return true;
}

bool rt4d_trace_ring_put_line(rt4d_trace_ring_t *r, char dir, uint32_t ms,
			      const uint8_t *frame, uint16_t n)
{
	static const char hex[] = "0123456789abcdef";

	if (r == NULL || r->buf == NULL || r->size < 2u || (n != 0u && frame == NULL)) {
		return false;
	}
	uint32_t need = 10u + 2u * (uint32_t)n;	// dir + space + 6 digits + 2*n hex + CRLF
	uint32_t free_space = (uint32_t)(r->size - 1u) - trace_used(r);
	if (need > free_space || need > 0xFFFFu) {
		r->dropped++;	// drop the whole line; never enqueue a partial trace record
		return false;
	}
	(void)rt4d_trace_ring_put(r, (uint8_t)dir);
	(void)rt4d_trace_ring_put(r, ' ');
	for (uint8_t i = 0u; i < 6u; i++) {
		(void)rt4d_trace_ring_put(r, (uint8_t)hex[(ms >> (4u * (5u - i))) & 0x0Fu]);
	}
	for (uint16_t i = 0u; i < n; i++) {
		(void)rt4d_trace_ring_put(r, (uint8_t)hex[frame[i] >> 4]);
		(void)rt4d_trace_ring_put(r, (uint8_t)hex[frame[i] & 0x0Fu]);
	}
	(void)rt4d_trace_ring_put(r, '\r');
	(void)rt4d_trace_ring_put(r, '\n');
	return true;
}

// ── D1 07: quantized discriminator samples (generic sample path) ──
// NiBBLE layout: sample 2k in bits 7..4 (high nibble first), sample 2k+1 in bits 3..0, each two's complement
// (-8..7). Unpack scales to counts; the soft modem tracks level/offset (rx_counts_per_khz = 0).
bool rt4d_d107_payload(const uint8_t *payload, uint16_t len, int8_t nibbles[RT4D_D107_SAMPLES])
{
	if (payload == NULL || nibbles == NULL || len != RT4D_D107_PAYLOAD_LEN ||
	    payload[0] != 0xD1u || payload[1] != RT4D_D107_PAYLOAD_TAG) {
		return false;
	}
	for (uint16_t i = 0; i < RT4D_D107_BYTES; i++) {
		uint8_t b = payload[2u + i];
		int8_t hi = (int8_t)(b >> 4);
		int8_t lo = (int8_t)(b & 0x0Fu);
		if (hi >= 8) {
			hi = (int8_t)(hi - 16);
		}
		if (lo >= 8) {
			lo = (int8_t)(lo - 16);
		}
		nibbles[2u * i] = hi;
		nibbles[2u * i + 1u] = lo;
	}
	return true;
}

void rt4d_d107_unpack_range(const uint8_t data[RT4D_D107_BYTES], uint16_t first, uint16_t n, int16_t *out)
{
	for (uint16_t i = 0; i < n; i++) {
		uint16_t s = (uint16_t)(first + i);
		uint8_t b = data[s >> 1];
		int8_t v = (int8_t)((s & 1u) ? (b & 0x0Fu) : (b >> 4));
		if (v >= 8) {
			v = (int8_t)(v - 16);
		}
		out[i] = (int16_t)(v * RT4D_D107_COUNTS_PER_LSB);
	}
}

void rt4d_d107_unpack(const uint8_t data[RT4D_D107_BYTES], int16_t out[RT4D_D107_SAMPLES])
{
	rt4d_d107_unpack_range(data, 0u, RT4D_D107_SAMPLES, out);
}

void rt4d_d107_pack(const int8_t nibbles[RT4D_D107_SAMPLES], uint8_t data[RT4D_D107_BYTES])
{
	for (uint16_t i = 0; i < RT4D_D107_BYTES; i++) {
		int8_t hi = nibbles[2u * i];
		int8_t lo = nibbles[2u * i + 1u];
		uint8_t uh = (uint8_t)(hi < -8 ? -8 : hi > 7 ? 7 : hi) & 0x0Fu;
		uint8_t ul = (uint8_t)(lo < -8 ? -8 : lo > 7 ? 7 : lo) & 0x0Fu;
		data[i] = (uint8_t)((uh << 4) | ul);
	}
}

// ── P25 Phase 2 H-CPM TX provider (B5 opt 5 mode 2 / opt 2 bursts) ──
uint8_t rt4d_p2_tx_cfg_select(uint8_t slot, bool gate, bool envelope)
{
	uint8_t cfg = RT4D_P2_CFG_GUARD;

	if (gate) {
		cfg |= RT4D_P2_CFG_GATE;
		// Logical channel 0 transmits in inbound odd places, channel 1 in even places.
		if (slot == 0u) {
			cfg |= RT4D_P2_CFG_SLOT1;
		}
		if (envelope) {
			cfg |= RT4D_P2_CFG_ENV;
		}
	}
	return cfg;
}

void rt4d_p2_tx_provider_init(rt4d_p2_tx_provider_t *p, const rt4d_p2_tx_ops_t *ops, void *ctx)
{
	memset(p, 0, sizeof(*p));
	p->ops = ops;
	p->ctx = ctx;
	p->free_bytes = 127u;
}

bool rt4d_p2_tx_provider_refresh(rt4d_p2_tx_provider_t *p, uint8_t *free_out)
{
	uint8_t payload[2] = { 5u, 2u };
	uint8_t free_now = 0u;

	if (p == NULL || !p->active || p->ops == NULL || p->ops->b5 == NULL) {
		return false;
	}
	if (!p->ops->b5(payload, sizeof(payload), &free_now, p->ctx)) {
		p->send_fails++;
		return false;
	}
	p->free_bytes = (uint8_t)(free_now & 0x7Fu);
	p->refreshes++;
	if (p->free_bytes >= 127u) {
		p->fifo_dirty = false;
	}
	if (free_out != NULL) {
		*free_out = p->free_bytes;
	}
	return true;
}

bool rt4d_p2_tx_provider_begin(rt4d_p2_tx_provider_t *p, uint8_t cfg, uint32_t now_us)
{
	uint8_t payload[3] = { 5u, 2u, cfg };
	uint8_t free_now = 0u;

	if (p == NULL || p->ops == NULL || p->ops->b5 == NULL || p->ops->stock == NULL ||
	    p->ops->slot == NULL || p->active) {
		return false;
	}
	if (p->dirty) {
		uint8_t clear[1] = { 4u };

		if (!p->ops->b5(clear, sizeof(clear), &free_now, p->ctx)) {
			p->send_fails++;
			return false;
		}
		p->free_bytes = (uint8_t)(free_now & 0x7Fu);
		p->fifo_dirty = false;
	}
	if (!p->ops->b5(payload, sizeof(payload), &free_now, p->ctx)) {
		p->send_fails++;
		return false;
	}
	p->cfg = cfg;
	p->free_bytes = (uint8_t)(free_now & 0x7Fu);
	if (p->dirty) {
		if (p->ops->rx_restore != NULL) {
			(void)p->ops->rx_restore(p->ctx);
		}
		p->dirty = false;
	}
	p->active = true;
	p->keyed = false;
	p->failed = false;
	p->fifo_dirty = (p->free_bytes < 127u);
	p->pos = 0u;
	p->next_us = now_us;
	p->drain_since_us = 0u;
	p->begins++;
	return true;
}

static void provider_unkey(rt4d_p2_tx_provider_t *p)
{
	if (p->keyed) {
		if (!p->ops->stock(false, p->ctx)) {
			p->key_fails++;
		}
		p->keyed = false;
	}
}

void rt4d_p2_tx_provider_abort(rt4d_p2_tx_provider_t *p)
{
	if (p == NULL || !p->active) {
		return;
	}
	provider_unkey(p);
	if (p->fifo_dirty) {
		p->dirty = true;
	}
	p->active = false;
	p->failed = false;
	p->aborts++;
}

static bool provider_send_burst(rt4d_p2_tx_provider_t *p, const uint8_t burst[RT4D_P2_TX_BURST_BYTES])
{
	uint8_t payload[1u + RT4D_P2_TX_BURST_BYTES];
	uint8_t free_now = 0u;

	if (p->free_bytes < RT4D_P2_TX_BURST_BYTES) {
		if (!rt4d_p2_tx_provider_refresh(p, &free_now)) {
			p->failed = true;
			return false;
		}
		if (p->free_bytes < RT4D_P2_TX_BURST_BYTES) {
			p->overflow++;
			p->failed = true;
			return false;
		}
	}
	payload[0] = 2u;
	memcpy(payload + 1u, burst, RT4D_P2_TX_BURST_BYTES);
	if (!p->ops->b5(payload, sizeof(payload), &free_now, p->ctx)) {
		p->send_fails++;
		p->failed = true;
		return false;
	}
	p->free_bytes = (uint8_t)(free_now & 0x7Fu);
	p->fifo_dirty = true;
	p->bursts++;
	return true;
}

static bool provider_fail_stop(rt4d_p2_tx_provider_t *p)
{
	provider_unkey(p);
	if (p->fifo_dirty) {
		p->dirty = true;
	}
	p->active = false;
	return false;
}

bool rt4d_p2_tx_provider_service(rt4d_p2_tx_provider_t *p, uint32_t now_us, bool core_active)
{
	if (p == NULL || !p->active) {
		return false;
	}
	if (p->failed) {
		return provider_fail_stop(p);
	}
	if (!core_active) {
		// Core has no more bursts: wait for the cave FIFO to empty, then one half-slot/30 ms tail before unkey.
		if (!p->keyed) {
			p->active = false;
			p->ends++;
			return false;
		}
		if (p->free_bytes != 127u) {
			if (!rt4d_p2_tx_provider_refresh(p, NULL)) {
				provider_unkey(p);
				p->active = false;
				return false;
			}
		}
		if (p->free_bytes >= 127u) {
			if (p->drain_since_us == 0u) {
				p->drain_since_us = now_us != 0u ? now_us : 1u;
			}
			if ((uint32_t)(now_us - p->drain_since_us) >= RT4D_P2_TX_SLOT_US) {
				provider_unkey(p);
				p->active = false;
				p->fifo_dirty = false;
				p->ends++;
				return false;
			}
			return true;
		}
		p->drain_since_us = 0u;
		return true;
	}

	// Drive due 30 ms burst places in order. A burst is 45 packed dibits = two 15 ms cave half-slots.
	uint8_t serviced = 0u;

	while (serviced < RT4D_P2_TX_PLACES && (int32_t)(now_us - p->next_us) >= 0) {
		uint8_t burst[RT4D_P2_TX_BURST_BYTES];
		bool due = p->ops->slot(p->pos, burst, p->ctx);

		p->places++;
		serviced++;
		if (due) {
			if (!provider_send_burst(p, burst)) {
				return provider_fail_stop(p);
			}
		}
		p->pos = (uint8_t)((p->pos + 1u) % RT4D_P2_TX_PLACES);
		p->next_us += RT4D_P2_TX_SLOT_US;
		if (!p->keyed) {
			// Key after the first place is queued so a due place-0 burst is already in the FIFO at start.
			if (!p->ops->stock(true, p->ctx)) {
				p->key_fails++;
				p->failed = true;
				return provider_fail_stop(p);
			}
			p->keyed = true;
		}
	}
	return true;
}

// ── 5F5F tap stream framing and queues (host-testable; no HAL calls) ──
#if defined(RT4D_HOST_TEST) || !defined(RT4D_BB_TRACE)
#define trace_init() do { } while (0)
#define trace_hex(dir, f, n) do { (void)(dir); (void)(f); (void)(n); } while (0)
#else
static void trace_init(void);
static void trace_hex(char dir, const uint8_t *f, uint16_t n);
#endif

static uint8_t rx_frame[RT4D_BB_MAX_PAYLOAD + RT4D_BB_OVERHEAD];
static uint16_t rx_len;
#if defined(RT4D_REFW_DMR_RX01) && RT4D_REFW_DMR_RX01
// Small ingress queue for the one-shot opaque item. The single-step parser accepts one frame
// per step; each accepted item is retired from the parser into this two-slot FIFO so two
// adjacent uploads remain separately serviceable one at a time (simultaneous arrivals are
// otherwise open in the frozen contract).
#define RT4D_REFW_PENDING_SLOTS 2u
typedef struct {
	refw_dmr_receiver_t rx;
	uint8_t pending_desc[RT4D_REFW_PENDING_SLOTS];
	uint8_t pending_block[RT4D_REFW_PENDING_SLOTS][REFW_DMR_LONG_EVENT_BLOCK_BYTES];
	uint8_t pending_head, pending_tail, pending_count;
	rt4d_refw_dmr_notification_t notifications[RT4D_REFW_PENDING_SLOTS];
	uint8_t notification_head, notification_tail, notification_count;
	uint32_t notification_dropped;
	uint8_t tap_active;
	uint8_t ready;
	uint8_t last_descriptor;
	uint32_t pending_dropped;
	uint32_t rx60_count;
	uint32_t pending60_count;
	uint32_t delivered_count;
} refw_ctx_t;
#if defined(RT4D_HOST_TEST)
static refw_ctx_t refw_ctx_storage;
static refw_ctx_t *refw_ctx = &refw_ctx_storage;
#else
void *pvPortMalloc(size_t xWantedSize);
static refw_ctx_t *refw_ctx;
#endif
static void refw_ctx_init(refw_ctx_t *c)
{
	memset(c, 0, sizeof(*c));
	refw_dmr_receiver_init(&c->rx);
	c->ready = 1u;
}
static bool refw_ctx_ensure(void)
{
#if defined(RT4D_HOST_TEST)
	if (refw_ctx == NULL) {
		return false;
	}
	if (!refw_ctx->ready) {
		refw_ctx_init(refw_ctx);
	}
	return true;
#else
	if (refw_ctx == NULL) {
		refw_ctx = (refw_ctx_t *)pvPortMalloc(sizeof(*refw_ctx));
		if (refw_ctx == NULL) {
			return false;
		}
		refw_ctx_init(refw_ctx);
	}
	return refw_ctx->ready != 0u;
#endif
}
static void refw_state_reset(void)
{
	if (refw_ctx == NULL) {
		return;
	}
	refw_ctx_init(refw_ctx);
}
static void refw_capture_pending(void)
{
	uint8_t descriptor = 0u;
	uint8_t block[REFW_DMR_LONG_EVENT_BLOCK_BYTES];
	if (!refw_dmr_service_data(&refw_ctx->rx, &descriptor, block)) {
		return;
	}
	if (refw_ctx->pending_count >= RT4D_REFW_PENDING_SLOTS) {
		refw_ctx->pending_dropped++;
		return;	// simultaneous excess is observable via pending_dropped_count
	}
	refw_ctx->pending_desc[refw_ctx->pending_head] = descriptor;
	memcpy(refw_ctx->pending_block[refw_ctx->pending_head], block, sizeof(block));
	refw_ctx->pending_head = (uint8_t)((refw_ctx->pending_head + 1u) % RT4D_REFW_PENDING_SLOTS);
	refw_ctx->pending_count++;
}
static void refw_capture_notification(uint8_t status)
{
	if (refw_ctx->notification_count >= RT4D_REFW_PENDING_SLOTS) {
		refw_ctx->notification_dropped++;
		return;
	}
	rt4d_refw_dmr_notification_t *event =
		&refw_ctx->notifications[refw_ctx->notification_head];
	event->status = status;
	event->selection = refw_ctx->rx.id07_selection;
	refw_ctx->notification_head =
		(uint8_t)((refw_ctx->notification_head + 1u) % RT4D_REFW_PENDING_SLOTS);
	refw_ctx->notification_count++;
}
#endif
/* Only the first bytes of the last reply are consumed (B5 extended ACK free count is byte 0); keeping a
 * full RT4D_BB_MAX_PAYLOAD copy cost 512 B of RAM beside the audio/P25 buffers. */
#ifdef RT4D_PCM_RX_ONLY
#include "rx3_bridge.h"
#define LAST_REPLY_BYTES 327u // One extra byte to distinguish oversized PCM replies.
#else
#define LAST_REPLY_BYTES 16u
#endif
static uint8_t last_cmd;
static uint8_t last_payload[LAST_REPLY_BYTES];
static uint16_t last_len;
static volatile uint32_t replies;
static volatile uint32_t diag_tap_magic, diag_d106, diag_d107, diag_d108, diag_tap_bad, tap_seen;
static volatile bool reply_wait;
static volatile bool reply_wait_hit;
static volatile bool reply_wait_reject;
static volatile bool reply_wait_be_stop;
static volatile uint8_t reply_wait_cmd;
static uint8_t call_operation, call_target[5];
static volatile bool b5_outstanding;
static volatile bool boot_notify_seen;
#if RT4D_FAST
static volatile bool sleeping, awake_notice;
#endif
static volatile uint32_t diag_rx_overflow, diag_rx_reject;
// Native receive observations packed in one 32-bit word to fit the exact-fill bench RAM budget:
// bits 0..27 = seven saturating 4-bit counters (59, 06, 07, 54, 62, 3e, sniff drop); bit 28 = native rx active.
// (The worker's 64-bit/8-bit layout needed 8 B and overflowed this profile's 48,880 B RAM by 8 B. The word sits in
// its own .bss.stage input section so it does not shift the 8-byte-aligned mode-control state in the same LTO unit.)
#define DIAG_STAGE_ACTIVE_BIT	28u
#define DIAG_STAGE_DATA_ONLY_BIT	29u	// accepted 0x07 data upload opened active; not a voice/call
#define DIAG_STAGE_NIBBLE_MASK	0xFu
static volatile uint32_t diag_stage __attribute__((section(".bss.stage")));
static uint32_t stage_lock(void)
{
#if defined(RT4D_HOST_TEST)
	return 0u;
#else
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	return primask;
#endif
}
static void stage_unlock(uint32_t primask)
{
#if defined(RT4D_HOST_TEST)
	(void)primask;
#else
	__set_PRIMASK(primask);
#endif
}
static uint8_t stage_get(uint8_t shift) { return (uint8_t)((diag_stage >> shift) & DIAG_STAGE_NIBBLE_MASK); }
static void stage_inc(uint8_t shift)
{
	uint32_t primask = stage_lock();
	uint8_t v = stage_get(shift);
	if (v != DIAG_STAGE_NIBBLE_MASK) {
		v++;
		diag_stage = (diag_stage & ~((uint32_t)DIAG_STAGE_NIBBLE_MASK << shift)) | ((uint32_t)v << shift);
	}
	stage_unlock(primask);
}
#if RT4D_IDLE_WATCH
static volatile uint8_t watch_voice;
uint8_t rt4d_watch_voice(void) { return watch_voice; }
void rt4d_watch_reset(void) { watch_voice = WATCH_NONE; }
#endif
static rt4d_bb_monitor_t native_call;
static bool native_activity;

// The one-slot upload is held for at most two receive maintenance ticks.
static uint8_t sms_upload_age;
static void stage_active(bool on, const rt4d_bb_monitor_t *identity)
{
	uint32_t primask = stage_lock();
	#if RT4D_IDLE_WATCH
	// Publish native identity and watch ownership under the same lock.
	// A reset may be the only end indication after the modem restarts.
	if (on && identity) watch_voice = WATCH_START;
	else if (watch_voice == WATCH_START) watch_voice = WATCH_END;
#endif
	if (!on) native_activity = false;
	if (identity) native_call = *identity;
	else memset(&native_call, 0, sizeof native_call);
	const uint32_t voice = (uint32_t)1u << DIAG_STAGE_ACTIVE_BIT;
	const uint32_t data = (uint32_t)1u << DIAG_STAGE_DATA_ONLY_BIT;
	diag_stage = (diag_stage & ~(voice | data)) | (on ? voice : 0u);
	stage_unlock(primask);
}
static void stage_data_active(bool on)
{
	uint32_t primask = stage_lock();
	if (on) {
		// A valid data upload opens the diagnostic active indication only when no voice/call
		// metadata is active; an in-progress call stays call-active across data traffic.
		if ((diag_stage & ((uint32_t)1u << DIAG_STAGE_ACTIVE_BIT)) == 0u) {
			diag_stage |= ((uint32_t)1u << DIAG_STAGE_ACTIVE_BIT) |
				       ((uint32_t)1u << DIAG_STAGE_DATA_ONLY_BIT);
		}
	} else if (diag_stage & ((uint32_t)1u << DIAG_STAGE_DATA_ONLY_BIT)) {
		diag_stage &= ~(((uint32_t)1u << DIAG_STAGE_ACTIVE_BIT) |
				 ((uint32_t)1u << DIAG_STAGE_DATA_ONLY_BIT));
	}
	stage_unlock(primask);
}
static bool stage_is_active(void) { return (diag_stage & ((uint32_t)1u << DIAG_STAGE_ACTIVE_BIT)) != 0u; }
static __attribute__((noinline)) bool stage_is_call_active(void)
{
	// Take one coherent snapshot of voice and data ownership.
	const uint32_t voice = (uint32_t)1u << DIAG_STAGE_ACTIVE_BIT;
	const uint32_t data = (uint32_t)1u << DIAG_STAGE_DATA_ONLY_BIT;
	return (diag_stage & (voice | data)) == voice;
}

// The carrier flag and accepted call have different lifetimes. The stock
// service runs independently of call start, nominally every 500 x 981 us.
// An explicit end or reset always takes precedence over this fallback.
void rt4d_baseband_dmr_service(uint32_t now)
{
	static uint32_t last;
	if ((uint32_t)(now - last) < 491u) return;
	last = now;
	sms_upload_age >>= 1;
	if (!native_activity && stage_is_call_active()) {
#if RT4D_FIELD_AUDIO
		field_audio_stop(FIELD_STOP_IDLE);
#endif
		stage_active(false, NULL);
	}
}

static bool be_stop_request(const uint8_t *frame, uint16_t len)
{
	// BE stop payload is 01 01 00 00; the .24 module answers it with a1=0/a2=1. BE start (last byte 1)
	// must still require status 0. This exception is limited to that exact stop request.
	return frame != NULL && len == 13u && frame[1] == 0xBEu && frame[8] == 0x01u && frame[9] == 0x01u &&
	       frame[10] == 0x00u && frame[11] == 0x00u;
}

static bool arm_reply_wait(const uint8_t *frame, uint16_t len)
{
	// B5 replies carry no option or sequence number. After timeout do not
	// transmit another B5 until the old reply drains or the module boots.
	if (frame[1] == 0xB5u && b5_outstanding) return false;
	reply_wait_cmd = frame[1];
	call_operation = 0;
	if (len == 14 && frame[1] == 6 && frame[2] == 1 && frame[6] == 0 && frame[7] == 5) {
		memcpy(call_target, frame + 8, sizeof call_target);
		call_operation = frame[3];
	}
	reply_wait_be_stop = be_stop_request(frame, len);
	reply_wait_hit = false;
	reply_wait_reject = false;
	reply_wait = true;
	return true;
}

static bool call_rejected;

bool rt4d_baseband_call_rejected(void)
{
	return call_rejected;
}

static void end_reply_wait(void)
{
	// Preserve the first matched rejection, even if another frame followed
	// it in this poll. Uploads and an interrupted wait are not rejections.
	call_rejected = reply_wait && reply_wait_cmd == 0x06u && reply_wait_reject;
	if (reply_wait && reply_wait_cmd == 0xB5u && !reply_wait_hit && !reply_wait_reject)
		b5_outstanding = true;
	reply_wait = false;
	reply_wait_hit = false;
	reply_wait_reject = false;
	reply_wait_be_stop = false;
}

// Symbol frame queue (radio task drains; baseband parser runs on the K1 host task or status poll)
#define TAP_FRAMES	4u
static uint8_t tap_frames[TAP_FRAMES][RT4D_TAP_BYTES];
static volatile uint8_t tap_head, tap_tail, tap_count;
static uint8_t tap_result[TAP_FRAMES];
static bool tap_lost;
#if RT4D_P25_PAIRED_DIAG
static uint8_t paired_next = 1u;
#endif
// Count bytes in flight at the last flush, including an overlapped
// start in the last two bytes of a damaged record.
#if CONFIG_DSTAR_D107 || CONFIG_RT4D_VFO_DUAL12
static union {
	uint32_t both;
	struct { uint16_t symbols, samples; } separate;
} stale_tap;
#define stale_sample_sync stale_tap.separate.samples
#define stale_sync_bytes stale_tap.separate.symbols
static uint32_t sample_seq; // position includes lost records, diag_d107 counts valid ones only
#else
static uint16_t stale_sync_bytes;
#endif
// Discriminator sample queue (30 ms blocks), absent from ordinary Phase 1 builds.
#if CONFIG_RT4D_VFO_DUAL12 || CONFIG_DSTAR_D107 || defined(RT4D_HOST_TEST) || (defined(CONFIG_P25_PHASE2) && CONFIG_P25_PHASE2)
#define RT4D_D107_QUEUE	1
#else
#define RT4D_D107_QUEUE	0
#endif
#if RT4D_D107_QUEUE
typedef struct {
	uint8_t frames[RT4D_D107_FRAMES][RT4D_D107_BYTES];
#if CONFIG_DSTAR_D107 || CONFIG_RT4D_VFO_DUAL12
	uint32_t seq[RT4D_D107_FRAMES], next_seq;
#endif
	volatile uint8_t head, tail, count;
} rt4d_sample_mem_t;
#if RT4D_R2_SHARED_RX
// Only the explicit D-STAR/YSF VFO uses D107 in this profile.
static rt4d_sample_mem_t *sample_pool;
#else
static rt4d_sample_mem_t sample_storage;
#define sample_pool (&sample_storage)
#if CONFIG_DSTAR_D107
static bool claimed;
#endif
#endif
#endif
// Audio capture queue (10 ms / 80 mu-law bytes per D1 08 frame; 40 ms total).
#define AUDIO_FRAMES	4u
static uint8_t audio_frames[AUDIO_FRAMES][RT4D_AUDIO_SAMPLES];
static volatile uint8_t audio_head, audio_tail, audio_count;
// Module->host 0x54 voice uploads (one 9-byte AMBE+2 frame per 20 ms; 80 ms total).
#define VOICE_FRAMES	4u
static uint8_t voice_frames[VOICE_FRAMES][RT4D_VOICE_FRAME_BYTES];
static volatile uint8_t voice_head, voice_tail, voice_count;
// Module->host 0x62 monitor/call report (one slot; the radio task drains it per status poll).
static rt4d_bb_monitor_t monitor_upload;
static volatile bool monitor_upload_ready;
static volatile uint32_t monitor_upload_dropped;

static void monitor_upload_reset(void)
{
	memset(&monitor_upload, 0, sizeof(monitor_upload));
	monitor_upload_ready = false;
	monitor_upload_dropped = 0u;
}
// Module->host 0x07 SMS upload: one received message slot (kept small for the finished image's RAM budget).
static rt4d_bb_sms_t sms_upload;
static uint32_t sms_own_id, sms_group_id;
// The radio task reads and updates this counter after draining the UART ring.
static uint32_t sms_upload_dropped;

// Native starts and monitor reports share a type and two eight-digit
// packed decimal addresses. Convert once before publishing numeric IDs.
static uint32_t call_address(const uint8_t *p)
{
	uint32_t packed = (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
	uint32_t id = 0;
	for (unsigned i = 0; i < 8u; ++i) {
		unsigned digit = packed >> 28;
		if (digit > 9u) return 0;
		id = id * 10u + digit;
		packed <<= 4;
	}
	return id <= 0xFFFFFFu ? id : 0;
}

static bool call_identity(const uint8_t *p, uint8_t cc, rt4d_bb_monitor_t *out)
{
	uint32_t dest = call_address(p + 1), src = call_address(p + 5);
	if (!dest || !src || src == 0xFFFFFFu) return false;
	if (out != NULL) {
		*out = (rt4d_bb_monitor_t){ .call_type = p[0], .rxcc = cc, .dest = dest, .src = src };
	}
	return true;
}

static bool monitor_payload_parse(const uint8_t *p, uint16_t plen, rt4d_bb_monitor_t *out)
{
	return p != NULL && plen >= RT4D_BB_MONITOR_MIN && call_identity(p, p[9], out);
}

// The original controller accepts group metadata with a tenth byte,
// which is not part of either address. Do not interpret it as a color code.
static bool call_body(const uint8_t *p, uint16_t len)
{
	return len == 9u || (len == 10u && p[0] == 2u);
}

bool rt4d_baseband_parse_call_start(const uint8_t *frame, uint16_t len, rt4d_bb_monitor_t *out)
{
	uint8_t cmd, b2, b3;
	const uint8_t *p;
	uint16_t plen;
	return frame != NULL &&
	       rt4d_baseband_parse(frame, len, &cmd, &b2, &b3, &p, &plen) &&
	       len == RT4D_BB_OVERHEAD + plen && cmd == 0x06u && b2 == 2u && b3 == 0x60u &&
	       call_body(p, plen) && call_identity(p, 0xFFu, out);
}

bool rt4d_baseband_parse_monitor_upload(const uint8_t *frame, uint16_t len, rt4d_bb_monitor_t *out)
{
	uint8_t cmd, b2, b3;
	const uint8_t *p;
	uint16_t plen;

	if (frame == NULL || !rt4d_baseband_parse(frame, len, &cmd, &b2, &b3, &p, &plen) ||
	    cmd != 0x62u || b2 != 2u) {
		return false;
	}
	return monitor_payload_parse(p, plen, out);
}

// Decode the manual 0x07 SMS upload envelope explicitly. Format 1 is
// [type, dest, len, data]; format 2 is [type, dest, src, len, data]. A
// payload whose bytes satisfy both length equations is ambiguous and fails
// closed instead of silently preferring format 2 and shifting the data.
static bool sms_upload_layout(const uint8_t *p, uint16_t plen, bool *has_src, uint8_t *len)
{
	bool fmt2, fmt1;

	if (p == NULL || plen < 6u || has_src == NULL || len == NULL) {
		return false;
	}
	fmt2 = plen >= 10u && plen == (uint16_t)(10u + p[9]);
	fmt1 = plen == (uint16_t)(6u + p[5]);
	if (fmt2 == fmt1) {
		return false;	// neither format, or both length equations match
	}
	if (fmt2) {
		*has_src = true;
		*len = p[9];
	} else {
		*has_src = false;
		*len = p[5];
	}
	// Empty envelopes have no bridge delivery. Do not let one occupy the only slot.
	return *len != 0u && *len <= RT4D_BB_SMS_MAX;
}

static void sms_upload_reset(void)
{
	sms_upload_age = 0u;
	sms_upload_dropped = 0u;
}

__attribute__((noinline)) void rt4d_baseband_sms_address(uint32_t own_id, uint32_t group_id)
{
	sms_upload_reset();
	sms_own_id = own_id;
	sms_group_id = group_id;
}

void rt4d_baseband_sms_flush(void)
{
	sms_upload_reset();
}

static __attribute__((noinline)) bool sms_upload_take(const uint8_t *p, uint16_t plen)
{
	uint8_t type, len;
	uint32_t dest, src = 0;
	bool has_src = false;
	const uint8_t *data;

	if (!sms_own_id || !sms_upload_layout(p, plen, &has_src, &len)) {
		return false;
	}
	type = p[0];
	dest = (uint32_t)p[1] << 24 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 8 | p[4];
	uint32_t target = type == 1u ? sms_own_id : type == 9u ? sms_group_id : type == 2u ? 0xffffffu : 0u;
	if (!dest || dest != target) {
		return false;
	}
	if (has_src) {
		src = (uint32_t)p[5] << 24 | (uint32_t)p[6] << 16 | (uint32_t)p[7] << 8 | p[8];
		data = p + 10;
	} else {
		data = p + 6;
	}
	if (sms_upload_age != 0u) {
		sms_upload_dropped++;
		return true;
	}
	sms_upload.type = type;
	sms_upload.has_src = has_src;
	sms_upload.len = len;
	sms_upload.dest = dest;
	sms_upload.src = src;
	memcpy(sms_upload.data, data, len);
	sms_upload_age = 2u;
	return true;
}

static void baseband_rx_state_reset(void)
{
	reply_wait = false;
	reply_wait_hit = false;
	reply_wait_reject = false;
	reply_wait_be_stop = false;
	rx_len = 0u;
#if defined(RT4D_REFW_DMR_RX01) && RT4D_REFW_DMR_RX01
	refw_state_reset();
#endif
	tap_head = tap_tail = tap_count = 0u;
	tap_lost = false;
#if RT4D_D107_QUEUE
	rt4d_baseband_sample_flush();
#endif
	audio_head = audio_tail = audio_count = 0u;
	voice_head = voice_tail = voice_count = 0u;
	monitor_upload_reset();
	rt4d_baseband_sms_address(0u, 0u);
	stage_active(false, NULL);
}

static void baseband_on_boot_notify(void)
{
	b5_outstanding = false;
	baseband_rx_state_reset();
	baseband_rx_ring_reset();
	boot_notify_seen = true;
#if RT4D_FAST
 if (sleeping) rt4d_baseband_power_off();
#endif
	baseband_call_boot_hooks();
}

// Single native event classifier shared by the original frame parser and the opt-in RX-01
// single-step parser. Callers supply one already-validated frame and its extracted fields.
static void dispatch_bb_frame(const uint8_t *frame, uint16_t total, uint8_t cmd, uint8_t b2,
			      uint8_t b3, const uint8_t *payload, uint16_t plen, bool mon_ok,
			      const rt4d_bb_monitor_t *mon, bool voice_ok)
{
#if defined(RT4D_REFW_DMR_RX01) && RT4D_REFW_DMR_RX01
	// Any nonzero 0x60 tag is module->host direction, not a command reply wait match.
	const bool refw_60_direction = cmd == 0x60u && b2 != 0u;
#else
	const bool refw_60_direction = false;
#endif
	// Module->host reply framing: a1 (frame[2]) is 0 for command replies, a2 (frame[3]) is status
	// (0 success). 0x54 voice uploads / 0x07 SMS uploads / 0x62 monitor reports use a1 != 0 and are data,
	// not command ACKs.
#ifdef RT4D_PCM_RX_ONLY
	if (mon_ok) rx3_note(1, payload);
	if (cmd == 0x59 && b2) rx3_note(2, NULL);
	if (cmd == 6 && b2) {
		if (b2 == 2 && b3 == 0x60 && call_body(payload, plen)) rx3_note(0, payload);
		else rx3_note(3, NULL);
	}
#endif
	#if RT4D_KEY_TRACE
    extern void rt4d_key_event(uint8_t,uint8_t);
    // Preserve the native call event's full direction and 9-bit length.
    // 14 = direction, 16/17 = length low byte with bit 8 encoded in event.
    // No payload, subscriber ID or change to command acceptance.
    if (cmd == 6 && b2 && b3 == 0x61) {
        rt4d_key_event(14, b2);
        rt4d_key_event(16 + (plen >> 8), (uint8_t)plen);
    }
    if(cmd==0x06 || cmd==0x1a || cmd==0x3e)
        rt4d_key_event(cmd==6?(b2?4:5):cmd,b3);
#endif
    bool native_report = (cmd == 0x59u || cmd == 0x06u) && b2 != 0u;
	// Short opaque 0x07 data uploads (<6 B) remain valid native data indications;
	// >=6 B must match a structurally complete SMS/manual upload envelope.
	bool sms_candidate = cmd == 0x07u && b2 == 2u && plen != 0u &&
			     (plen < 6u || sms_upload_take(payload, plen));
	bool upload_frame = (cmd == 0x54u && b2 != 0u) || sms_candidate || mon_ok ||
			    native_report || refw_60_direction;
	bool be_stop_ack = reply_wait && reply_wait_be_stop && cmd == 0xBEu && b2 == 0u && b3 == 1u;
	// Only the exact empty status-0 boot notification is a boot/reboot reset trigger.
	bool boot_notice = cmd == 0x1Au && b2 == 0u && b3 == 0u && plen == 0u;
	bool malformed_boot = cmd == 0x1Au && !boot_notice;
	if (cmd == 0x59u && b2 != 0u) {
		stage_inc(0u);
		// Only a qualified start opens voice. Carrier loss is a hint until
		// the periodic check, but a new carrier ends a previous call.
		if (plen == 1u && payload[0] <= 1u) {
			bool carrier = payload[0] != 0;
			if (b2 == 2u && !b3) {
				// Release a previous voice on new activity, or a data-only indication on idle.
				if (stage_is_call_active() == carrier) {
#if RT4D_FIELD_AUDIO
					if (carrier) field_audio_stop(FIELD_STOP_OTHER_59);
#endif
					stage_active(false, NULL);
				}
				native_activity = carrier;
			} else if (!carrier) {
				stage_active(false, NULL);
			}
		}
	} else if (cmd == 0x06u && b2 != 0u) {
		stage_inc(4u);
		if (b3 == 0x60u && call_body(payload, plen)) {
			// Call audio is independent of address availability. Discard the
			// previous identity even on an unrecognized replacement start.
			rt4d_bb_monitor_t call;
			bool known = b2 == 2u && call_identity(payload, 0xffu, &call) &&
				     (call.call_type == 1u || call.call_type == 2u ||
				      (call.call_type == 4u && call.dest == 0xffffffu));
			stage_active(true, known ? &call : NULL);
		} else if (plen || (b3 != 0x7cu &&
			   !(b2 == 2u && (b3 == 0x72u || (b3 >> 1) == (0x76u >> 1))))) {
#if RT4D_IDLE_WATCH
			// A valid end can arrive even if the initial report was missed.
			if (b2 == 2u && b3 == 0x6fu && !plen) watch_voice = WATCH_END;
#endif
			// Empty 7C and tag-2 72 preserve an established voice route.
			// Analog watch squelch edges also carry no DMR voice state.
			// 0x06 end (0x6f len0) and any malformed metadata/format fail closed:
			// never leave a stale active-call indication behind.
#if RT4D_FIELD_AUDIO
			if (stage_is_call_active())
				field_audio_stop(b2 == 2u && b3 == 0x6fu && !plen ?
						 FIELD_STOP_END : FIELD_STOP_OTHER_06);
#endif
			stage_active(false, NULL);
		}
	} else if (cmd == 0x07u) {
		// Generic structural data-upload gate: only a structurally valid
		// addressed 0x07 upload can open native data-active indication; a
		// module reply/ACK, malformed/overlong/empty upload fails closed and
		// clears any stale native data-active state (ACKs stay out of n07).
		if (b2 != 0u) {
			stage_inc(8u);
		}
		// A data reply or malformed upload cannot end an independent voice call.
		stage_data_active(sms_candidate);
	} else if (cmd == 0x54u && b2 != 0u) {
		stage_inc(12u);
	} else if (mon_ok) {
		stage_inc(16u);
	} else if (cmd == 0x3eu && b2 == 0x3eu) {
		stage_inc(20u);
	}

	#if RT4D_FAST
 if (cmd==0x3e && b2==0x3f && b3==0 && plen==0) {
  if (sleeping) rt4d_baseband_power_off();
  else awake_notice=true;
 }
#endif
 // A tag-2 0x60 long-event upload is data, never a command reply: it must not overwrite a
	// true (e.g. B5 extended ACK) last_reply or count as a reply.
	if (!refw_60_direction) {
		// Keep B5 credit (or its absence) with the first matched status
		// while poll drains the rest of this burst. Boot cancels the wait.
		bool b5_done = reply_wait && reply_wait_cmd == 0xB5u &&
			       (reply_wait_hit || reply_wait_reject);
		if (b5_outstanding && cmd == 0xB5u && b2 == 0u) {
			b5_outstanding = false; // expired reply, never publish its credit
		} else if (!b5_done || boot_notice) {
			last_cmd = cmd;
			last_len = plen < LAST_REPLY_BYTES ? plen : (uint16_t)LAST_REPLY_BYTES;
			memcpy(last_payload, payload, last_len);
		}
		replies++;
	}
	if (boot_notice) {
		baseband_on_boot_notify();
	} else if (malformed_boot) {
		diag_rx_reject++;
	}
	if (!upload_frame && !malformed_boot && (b2 != 0u || (b3 != 0u && !be_stop_ack))) {
		diag_rx_reject++;
	}
	trace_hex('R', frame, total);
	if (voice_ok && voice_count < VOICE_FRAMES) {
		memcpy(voice_frames[voice_head], payload, RT4D_VOICE_FRAME_BYTES);
		voice_head = (uint8_t)((voice_head + 1u) % VOICE_FRAMES);
		voice_count++;
	}
	if (mon_ok) {
		if (monitor_upload_ready) {
			monitor_upload_dropped++;
		} else {
			monitor_upload = *mon;
			monitor_upload_ready = true;
		}
	}
	// A module->host 0x54/0x62/0x60 upload is not the ACK to a host->module frame
	// Latch the first matching reply. A later duplicate in the same poll cannot
	// turn an explicit rejection into success.
	// Tag-2 data has upload direction even if malformed.
	if (reply_wait && !reply_wait_hit && !reply_wait_reject && cmd == reply_wait_cmd &&
	    !(cmd == 0x07u && b2 == 2u)) {
		// V5.2 §§3.7.2–3: the modem can report the transition
		// instead of sending a direction-zero reply. Match the entire
		// requested call type and destination before completing START.
		if (upload_frame) {
			if (cmd == 6 && b2 == 2 &&
			    ((call_operation == 1 && b3 == 0x61 && (plen == 5 || plen == 9) &&
			      !memcmp(payload, call_target, sizeof call_target)) ||
			     (call_operation == 0xff && b3 == 0x62 && !plen)))
				reply_wait_hit = true;
			return;
		}
		bool status_ok = b2 == 0u && (b3 == 0u || (b3 == 1u && reply_wait_be_stop && cmd == 0xBEu));
		if (status_ok) {
			reply_wait_hit = true;
		} else {
			reply_wait_reject = true;	// explicit non-success status: fail closed, never ACK
		}
	}
}

static bool take_frame(void)
{
	// A tap length above the buffer limit can never complete. Reject at the
	// high byte, retaining an overlapping 5F 5F sync or a controller start.
	if (rx_len == 3u && rx_frame[0] == RT4D_TAP_START && rx_frame[2] > (RT4D_BB_MAX_PAYLOAD >> 8)) {
		diag_tap_bad++;
		if (rx_frame[2] == RT4D_TAP_START) {
			// The overlapping pair drops one byte of the old prefix.
			if (stale_sync_bytes != 0u) {
				stale_sync_bytes--;
			}
#if CONFIG_DSTAR_D107 || CONFIG_RT4D_VFO_DUAL12
			if (stale_sample_sync) stale_sample_sync--;
#endif
			rx_len = 2u;
			return false;
		}
		rx_frame[0] = rx_frame[2];
		rx_len = rx_frame[0] == RT4D_BB_START ? 1u : 0u;
		return true;
	}
	if (rx_len < 4u) {
		return false;
	}
	if (rx_frame[0] == RT4D_TAP_START) {
		if (rx_frame[1] != RT4D_TAP_START) {
			rx_len = 0u;
			return true;
		}
		uint16_t n = (uint16_t)((uint16_t)rx_frame[2] << 8 | rx_frame[3]);
		uint16_t total = (uint16_t)(n + 6u);
		if (n > RT4D_BB_MAX_PAYLOAD || rx_len < total) {
			return false;
		}
		bool trailer_ok = rx_frame[4u + n] == 0x55u && rx_frame[5u + n] == 0xAAu;
		if (n >= 2u && rx_frame[4] == 0xD1u && rx_frame[5] == 0x06u &&
		    (n != 2u + RT4D_TAP_BYTES || !trailer_ok) && stale_sync_bytes == 0u)
			tap_lost = true;
		if (trailer_ok && n >= 2u && rx_frame[4] == 0xD1u) {
			const uint8_t *symbols = NULL;
			if (rx_frame[5] == 0x06u && n == 2u + RT4D_TAP_BYTES)
				symbols = rx_frame + 6u;
#if RT4D_P25_PAIRED_DIAG
			if (rx_frame[5] == 0x09u) {
				uint8_t sum = 0, cumulative = 0;
				if (n == 230u) {
					for (unsigned i = 0; i < 232u; ++i) {
						sum += rx_frame[i];
						cumulative += sum;
					}
					if (sum == rx_frame[232] && cumulative == rx_frame[233] &&
					    rx_frame[6] >= 1u && rx_frame[6] <= 16u && rx_frame[7] == 5u &&
					    rx_frame[8] == 0u && rx_frame[9] <= 15u &&
					    rx_frame[10] + 256u * rx_frame[11] < 2160u &&
					    stale_sync_bytes == 0u) {
						uint8_t sequence = rx_frame[6];
						if (sequence >= paired_next) {
							if (sequence != paired_next) tap_lost = true;
							paired_next = sequence + 1u;
							symbols = rx_frame + 16u;
						}
					}
				}
				if (!symbols) tap_lost = true;
			}
#endif
			if (symbols != NULL) {
				diag_d106++;
				if (stale_sync_bytes == 0u && tap_count < TAP_FRAMES) {
					memcpy(tap_frames[tap_head], symbols, RT4D_TAP_BYTES);
					tap_result[tap_head] = tap_lost ? RT4D_D106_GAP : RT4D_D106_READY;
					tap_lost = false;
					tap_head = (uint8_t)((tap_head + 1u) % TAP_FRAMES);
					tap_count++;
					tap_seen++;
				} else if (stale_sync_bytes == 0u) {
					// Queue drops the newest, so the gap belongs after the buffered records.
					tap_lost = true;
				}
			} else if (rx_frame[5] == RT4D_D107_PAYLOAD_TAG && n == RT4D_D107_PAYLOAD_LEN) {
				diag_d107++;
#if RT4D_D107_QUEUE
#if RT4D_R2_SHARED_RX
				// Finish this copy before the radio task may return the loan.
				uint32_t mask = stage_lock();
#endif
				rt4d_sample_mem_t *q = sample_pool;
				#if CONFIG_DSTAR_D107 || CONFIG_RT4D_VFO_DUAL12
				// Finish framing across an ownership change, but neither
				// deliver the old record nor charge the new owner a gap.
				++sample_seq;
				if (q && stale_sample_sync) q->next_seq = sample_seq + 1u;
				else
#endif
				if (q && q->count < RT4D_D107_FRAMES) {
#if CONFIG_DSTAR_D107 || CONFIG_RT4D_VFO_DUAL12
					q->seq[q->head] = sample_seq;
#endif
					memcpy(q->frames[q->head], rx_frame + 6u, RT4D_D107_BYTES);
					q->head = (uint8_t)((q->head + 1u) % RT4D_D107_FRAMES);
					q->count++;
				}
#if RT4D_R2_SHARED_RX
				stage_unlock(mask);
#endif
#endif
			} else {
				uint8_t audio[RT4D_AUDIO_SAMPLES];
				if (rt4d_audio_tap_payload(rx_frame + 4u, n, audio)) {
					diag_d108++;
					if (audio_count < AUDIO_FRAMES) {
						memcpy(audio_frames[audio_head], audio, RT4D_AUDIO_SAMPLES);
						audio_head = (uint8_t)((audio_head + 1u) % AUDIO_FRAMES);
						audio_count++;
					}
				} else {
					diag_tap_bad++;
				}
			}
		} else {
			diag_tap_bad++;
			// Mark only the damaged stream. Older queued records remain
			// contiguous. Never search the payload for an apparent sync.
#if CONFIG_DSTAR_D107 || CONFIG_RT4D_VFO_DUAL12
			if (n == RT4D_D107_PAYLOAD_LEN && rx_frame[4] == 0xD1u &&
			    rx_frame[5] == RT4D_D107_PAYLOAD_TAG && !stale_sample_sync) ++sample_seq;
#endif
			// Keep a controller or tap prefix in the trailer. Both must
			// still pass the complete frame validation on subsequent input.
			const uint8_t *tail = rx_frame + 4u + n;
			if (tail[0] == RT4D_BB_START || tail[1] == RT4D_BB_START) {
				rx_frame[0] = RT4D_BB_START;
				rx_frame[1] = tail[1];
				rx_len = tail[0] == RT4D_BB_START ? 2u : 1u;
				return true;
			}
			if (tail[1] == RT4D_TAP_START) {
				rx_len = tail[0] == RT4D_TAP_START ? 2u : 1u;
				// A flush between the two sync bytes leaves one stale.
				stale_sync_bytes = rx_len == 2u && stale_sync_bytes > n + 4u;
#if CONFIG_DSTAR_D107 || CONFIG_RT4D_VFO_DUAL12
				stale_sample_sync = rx_len == 2u && stale_sample_sync > n + 4u;
#endif
				return false; // original 5F 5F is already at rx_frame[0..1]
			}
		}
		rx_len = 0u;
		return true;
	}
#if defined(RT4D_REFW_DMR_RX01) && RT4D_REFW_DMR_RX01
	return false;	// 0x68 controller frames use the integrated RX-01 parser (refw_feed)
#else
	if (rx_len < RT4D_BB_OVERHEAD) {
		return false;
	}
	uint16_t n = (uint16_t)((uint16_t)rx_frame[6] << 8 | rx_frame[7]);
	uint16_t total = (uint16_t)(n + RT4D_BB_OVERHEAD);
	if (n > RT4D_BB_MAX_PAYLOAD || rx_len < total) {
		return false;
	}
	uint8_t cmd, b2, b3;
	const uint8_t *payload;
	uint16_t plen;
	if (rt4d_baseband_parse(rx_frame, total, &cmd, &b2, &b3, &payload, &plen)) {
		rt4d_bb_monitor_t mon;
		bool mon_ok = cmd == 0x62u && b2 == 2u && monitor_payload_parse(payload, plen, &mon);
		bool voice_ok = cmd == 0x54u && b2 == 2u && plen == RT4D_VOICE_FRAME_BYTES;
		dispatch_bb_frame(rx_frame, total, cmd, b2, b3, payload, plen, mon_ok,
				  mon_ok ? &mon : NULL, voice_ok);
	} else {
		diag_rx_reject++;
	}
	rx_len = 0u;
	return true;
#endif
}

#if defined(RT4D_REFW_DMR_RX01) && RT4D_REFW_DMR_RX01
static size_t refw_dispatch_step(const uint8_t *frame, uint16_t len)
{
	size_t consumed = 0u;
	(void)refw_dmr_process_step(&refw_ctx->rx, frame, len, &consumed);
	if (consumed == 1u && frame[0] == RT4D_BB_START) {
		// RX-01 consumes one byte only for a rejected complete candidate.
		diag_rx_reject++;
	}
	if (consumed >= RT4D_BB_OVERHEAD) {
		// RX-01 consumes N+9 only for one validated leading frame.
		const uint16_t total = (uint16_t)consumed;
		const uint8_t cmd = frame[1];
		const uint8_t b2 = frame[2];
		const uint8_t b3 = frame[3];
		const uint8_t *payload = frame + HDR + 4u;
		const uint16_t plen = (uint16_t)(total - RT4D_BB_OVERHEAD);
		rt4d_bb_monitor_t mon;
		bool mon_ok = cmd == 0x62u && b2 == 2u &&
			      monitor_payload_parse(payload, plen, &mon);
		bool voice_ok = cmd == 0x54u && b2 == 2u &&
				plen == RT4D_VOICE_FRAME_BYTES;
		if (cmd == 0x60u && b2 != 2u) {
			// Only tag-2 0x60 frames are module->host uploads; other tags never
			// produce deliverable data in this ingress.
			refw_dmr_cleanup(&refw_ctx->rx);
		} else if (cmd == 0x60u && b2 == 2u) {
			refw_ctx->rx60_count++;
			if (refw_ctx->rx.has_pending) {
				refw_ctx->pending60_count++;
				refw_capture_pending();
			}
		}
		if (cmd == 0x07u && b2 == 2u && plen == 1u) {
			// RX-02 records the selection; hand off only the approved notification intent.
			refw_capture_notification(b3);
		}
		dispatch_bb_frame(frame, total, cmd, b2, b3, payload, plen, mon_ok,
				  mon_ok ? &mon : NULL, voice_ok);
	}
	return consumed;
}

static void __attribute__((noinline)) refw_feed(uint8_t b)
{
	if (b == RT4D_TAP_START) {
		diag_tap_magic++;
	}
	if (!refw_ctx_ensure()) {
		return;
	}
	if (refw_ctx->tap_active) {
		if (rx_len == 1u && rx_frame[0] == RT4D_TAP_START && b != RT4D_TAP_START) {
			// Same resynchronisation as the original byte feeder: b may start a new frame.
			refw_ctx->tap_active = 0u;
			rx_len = 0u;
		} else {
			if (rx_len >= sizeof(rx_frame)) {
				refw_ctx->tap_active = 0u;
				rx_len = 0u;
				if (b == RT4D_TAP_START) {
					refw_ctx->tap_active = 1u;
					rx_frame[0] = b;
					rx_len = 1u;
					return;
				}
			} else {
				rx_frame[rx_len++] = b;
				if (rx_len >= 3u && take_frame()) {
					refw_ctx->tap_active = 0u;
				}
				return;
			}
		}
	}
	if (b == RT4D_TAP_START && rx_len == 0u) {
		refw_ctx->tap_active = 1u;
		rx_frame[0] = b;
		rx_len = 1u;
		return;
	}
	// 0x68 controller stream: the RX-01 single-step parser is the single framer/validator/consumer.
	if (rx_len >= sizeof(rx_frame)) {
		rx_len = 0u;
	}
	rx_frame[rx_len++] = b;
	// A rejected length can leave several complete frames buffered. Drain them
	// without waiting for another byte, compacting only the incomplete tail.
	uint16_t pos = 0u;
	while (pos < rx_len) {
		if (rx_frame[pos] != RT4D_BB_START) {
			pos++;
			continue;
		}
		size_t consumed = refw_dispatch_step(rx_frame + pos, rx_len - pos);
		if (consumed == 0u) {
			break;
		}
		pos += (uint16_t)consumed;
	}
	if (pos >= rx_len) {	// A boot notice can also clear rx_len during dispatch.
		rx_len = 0u;
	} else if (pos != 0u) {
		rx_len -= pos;
		memmove(rx_frame, rx_frame + pos, rx_len);
	}
}
#endif

// A byte at a time; 0x68 or 5F 5F resynchronises a frame that lost its head.
static void feed(uint8_t b)
{
	if (rx_len == 0u) {
#if CONFIG_DSTAR_D107 || CONFIG_RT4D_VFO_DUAL12
		stale_tap.both = 0u;
#else
		stale_sync_bytes = 0u;
#endif
	}
#if defined(RT4D_REFW_DMR_RX01) && RT4D_REFW_DMR_RX01
	refw_feed(b);
	(void)b;
	return;
#else
	if (b == RT4D_TAP_START) {
		diag_tap_magic++;
	}
	if (rx_len == 0u && b != RT4D_BB_START && b != RT4D_TAP_START) {
		return;
	}
	if (rx_len >= sizeof(rx_frame)) {
		rx_len = 0u;
		if (b == RT4D_BB_START || b == RT4D_TAP_START) {
			rx_frame[0] = b;
			rx_len = 1u;
		}
		return;
	}
	if (rx_len == 1u && rx_frame[0] == RT4D_TAP_START && b != RT4D_TAP_START) {
		rx_len = 0u;
		if (b == RT4D_BB_START || b == RT4D_TAP_START) {
			rx_frame[0] = b;
			rx_len = 1u;
		}
		return;
	}
	rx_frame[rx_len++] = b;
	if (rx_frame[0] == RT4D_TAP_START) {
		if (rx_len >= 3u) {
			take_frame();
		}
	} else if (rx_len == 7u && b > (RT4D_BB_MAX_PAYLOAD >> 8)) {
		// RX32: the high length byte alone rules out a valid frame. Keep
		// an overlapping controller header, or the first byte of a tap.
		diag_rx_reject++;
		unsigned i = 1u;
		while (i < 7u && rx_frame[i] != RT4D_BB_START) ++i;
		if (i == 7u && b == RT4D_TAP_START) {
			--i;
			// Only the fresh tap prefix survives the bad command.
#if CONFIG_DSTAR_D107 || CONFIG_RT4D_VFO_DUAL12
			stale_tap.both = 0u;
#else
			stale_sync_bytes = 0u;
#endif
		}
		rx_len = 7u - i;
		memmove(rx_frame, rx_frame + i, rx_len);
	} else if (rx_len >= RT4D_BB_OVERHEAD) {
		take_frame();
	}
#endif
}

void rt4d_baseband_sim_feed(const uint8_t *data, uint16_t len)
{
	if (data == NULL) {
		return;
	}
	for (uint16_t i = 0; i < len; i++) {
		feed(data[i]);
	}
}

bool rt4d_baseband_sms_pop(rt4d_bb_sms_t *out)
{
	if (out == NULL || sms_upload_age == 0u) {
		return false;
	}
	*out = sms_upload;
	sms_upload_age = 0u;
	return true;
}

uint32_t rt4d_baseband_sms_dropped_count(void)
{
	return sms_upload_dropped;
}

void rt4d_baseband_rx_flush(void)
{
	// Finish framing an in-flight tap so its tail cannot be mistaken for a
	// command. Only suppress D1 06 delivery, keeping replies and audio intact.
	stale_sync_bytes = rx_len;
	tap_head = tap_tail = tap_count = 0u;
	tap_lost = false;
#if RT4D_P25_PAIRED_DIAG
	paired_next = 1u;
#endif
}

uint8_t rt4d_baseband_rx_pending(void) { return tap_count; }

rt4d_d106_result_t rt4d_baseband_rx_pop(uint8_t out[RT4D_TAP_BYTES])
{
	if (tap_count == 0u) {
		return RT4D_D106_EMPTY;
	}
	uint8_t slot = tap_tail;
	memcpy(out, tap_frames[slot], RT4D_TAP_BYTES);
	rt4d_d106_result_t result = tap_result[slot];
	tap_tail = (uint8_t)((slot + 1u) % TAP_FRAMES);
	tap_count--;
	return result;
}

#if CONFIG_DSTAR_D107
bool rt4d_d107_owned(void)
{
#if RT4D_R2_SHARED_RX
	return sample_pool != NULL;
#else
	return claimed;
#endif
}

#if RT4D_MIXED_CHANNEL_RX
// The radio task consumed the lock record. Keep the FIFO, including
// its expected sequence so a missing first voice record is visible.
bool rt4d_d107_takeover(void)
{
	if (claimed) return false;
	claimed = true;
	return true;
}
#endif

bool rt4d_d107_claim(void)
{
	if (rt4d_d107_owned()) return false;
#if RT4D_R2_SHARED_RX
	size_t size = 0;
	void *loan = radio_p25_borrow_idle_mem(&size);
	if (!loan) return false;
	if (size < sizeof(*sample_pool) || (uintptr_t)loan % _Alignof(rt4d_sample_mem_t)) {
		radio_p25_return_idle_mem();
		return false;
	}
	memset(loan, 0, sizeof(*sample_pool));
	uint32_t mask = stage_lock();
	sample_pool = loan;
#else
	rt4d_baseband_sample_flush();
	claimed = true;
#endif
	sample_pool->next_seq = sample_seq + 1u;
#if RT4D_R2_SHARED_RX
	stage_unlock(mask);
#endif
	return true;
}

const uint8_t *rt4d_d107_peek(uint32_t *missing)
{
	rt4d_sample_mem_t *q = sample_pool;
	if (!rt4d_d107_owned() || !q->count || !missing) return NULL;
	// A dropped newest record belongs after all older records still in the FIFO.
	*missing = q->seq[q->tail] - q->next_seq;
	q->next_seq = q->seq[q->tail];
	return q->frames[q->tail];
}

void rt4d_d107_consume(void)
{
	rt4d_sample_mem_t *q = sample_pool;
	if (!rt4d_d107_owned() || !q->count) return;
	q->next_seq = q->seq[q->tail] + 1u;
	q->tail = (uint8_t)((q->tail + 1u) % RT4D_D107_FRAMES);
	q->count--;
}
#endif

#if CONFIG_RT4D_VFO_DUAL12
// Radio task only. Consume before any blocking command can re-enter the parser.
const uint8_t *rt4d_vfo_sample_peek(bool *gap)
{
	rt4d_sample_mem_t *q = sample_pool;
#if RT4D_MIXED_CHANNEL_RX
	if (rt4d_d107_owned()) return NULL;
#endif
	if (!q->count) return NULL;
	*gap = q->seq[q->tail] != q->next_seq;
	return q->frames[q->tail];
}

void rt4d_vfo_sample_consume(void)
{
#if RT4D_MIXED_CHANNEL_RX
	if (rt4d_d107_owned()) return;
#endif
	rt4d_sample_mem_t *q = sample_pool;
	q->next_seq = q->seq[q->tail] + 1u;
	q->tail = (uint8_t)((q->tail + 1u) % RT4D_D107_FRAMES);
	q->count--;
}
#endif

bool rt4d_baseband_sample_pop(uint8_t out[RT4D_D107_BYTES])
{
#if RT4D_D107_QUEUE && !RT4D_R2_SHARED_RX
#if CONFIG_DSTAR_D107
	if (claimed) return false;
#endif
	rt4d_sample_mem_t *q = sample_pool;
	if (!q->count) return false;
	memcpy(out, q->frames[q->tail], RT4D_D107_BYTES);
	q->tail = (uint8_t)((q->tail + 1u) % RT4D_D107_FRAMES);
	q->count--;
	return true;
#else
	(void)out;
	return false;
#endif
}

void rt4d_baseband_sample_flush(void)
{
#if CONFIG_DSTAR_D107 || CONFIG_RT4D_VFO_DUAL12
	stale_sample_sync = rx_len;
#endif
#if RT4D_R2_SHARED_RX
	uint32_t mask = stage_lock();
	if (sample_pool) {
		sample_pool = NULL;
		radio_p25_return_idle_mem();
	}
	stage_unlock(mask);
#elif RT4D_D107_QUEUE
#if CONFIG_DSTAR_D107
	claimed = false;
#endif
#if CONFIG_RT4D_VFO_DUAL12
	sample_pool->next_seq = sample_seq + 1u;
#endif
	sample_pool->head = sample_pool->tail = sample_pool->count = 0u;
#endif
}

bool rt4d_baseband_audio_pop(uint8_t out[RT4D_AUDIO_SAMPLES])
{
	if (audio_count == 0u) {
		return false;
	}
	memcpy(out, audio_frames[audio_tail], RT4D_AUDIO_SAMPLES);
	audio_tail = (uint8_t)((audio_tail + 1u) % AUDIO_FRAMES);
	audio_count--;
	return true;
}

bool rt4d_baseband_voice_pop(uint8_t out[RT4D_VOICE_FRAME_BYTES])
{
	if (voice_count == 0u || out == NULL) {
		return false;
	}
	memcpy(out, voice_frames[voice_tail], RT4D_VOICE_FRAME_BYTES);
	voice_tail = (uint8_t)((voice_tail + 1u) % VOICE_FRAMES);
	voice_count--;
	return true;
}

bool rt4d_baseband_monitor_pop(rt4d_bb_monitor_t *out)
{
	if (!monitor_upload_ready || out == NULL) {
		return false;
	}
	*out = monitor_upload;
	monitor_upload_ready = false;
	return true;
}

uint32_t rt4d_baseband_monitor_dropped_count(void)
{
	return monitor_upload_dropped;
}

void rt4d_baseband_monitor_flush(void)
{
	monitor_upload_reset();
}

uint32_t rt4d_baseband_tap_magic_count(void) { return diag_tap_magic; }
uint32_t rt4d_baseband_d106_count(void) { return diag_d106; }
uint32_t rt4d_baseband_d107_count(void) { return diag_d107; }
uint32_t rt4d_baseband_d108_count(void) { return diag_d108; }
uint32_t rt4d_baseband_tap_bad_count(void) { return diag_tap_bad; }
uint32_t rt4d_baseband_replies_count(void) { return replies; }
uint32_t rt4d_baseband_tap_seen_count(void) { return tap_seen; }
uint32_t rt4d_baseband_rx_overflow_count(void) { return diag_rx_overflow; }
uint32_t rt4d_baseband_rx_reject_count(void) { return diag_rx_reject; }
bool rt4d_baseband_dmr_rx_active(void) { return stage_is_active(); }
bool rt4d_baseband_dmr_rx_call_active(void) { return stage_is_call_active(); }
bool rt4d_baseband_dmr_rx_call(rt4d_bb_monitor_t *out)
{
	uint32_t primask = stage_lock();
	bool active = stage_is_call_active();
	if (active && out) *out = native_call;
	stage_unlock(primask);
	return active;
}
void rt4d_baseband_dmr_rx_reset(void)
{
	stage_active(false, NULL);
	rt4d_baseband_sms_address(0u, 0u);
}
#if defined(RT4D_REFW_DMR_RX01) && RT4D_REFW_DMR_RX01
bool rt4d_baseband_refw_dmr_notification_pop(rt4d_refw_dmr_notification_t *out)
{
	if (out == NULL || !refw_ctx_ensure() || refw_ctx->notification_count == 0u) {
		return false;
	}
	*out = refw_ctx->notifications[refw_ctx->notification_tail];
	memset(&refw_ctx->notifications[refw_ctx->notification_tail], 0,
	       sizeof(refw_ctx->notifications[0]));
	refw_ctx->notification_tail =
		(uint8_t)((refw_ctx->notification_tail + 1u) % RT4D_REFW_PENDING_SLOTS);
	refw_ctx->notification_count--;
	return true;
}

uint32_t rt4d_baseband_refw_dmr_notification_dropped_count(void)
{
	return refw_ctx_ensure() ? refw_ctx->notification_dropped : 0u;
}

bool rt4d_baseband_refw_dmr_last_status(uint8_t identifier, uint8_t *status_out)
{
	if (!refw_ctx_ensure()) {
		return false;
	}
	return refw_dmr_get_last_status(&refw_ctx->rx, identifier, status_out);
}

bool rt4d_baseband_refw_dmr_has_pending(void)
{
	return refw_ctx_ensure() &&
	       (refw_ctx->pending_count != 0u || refw_dmr_has_pending(&refw_ctx->rx));
}

bool rt4d_baseband_refw_dmr_service_data(uint8_t *descriptor_out,
					 uint8_t block_out[RT4D_REFW_DMR_BLOCK_BYTES])
{
	if (!refw_ctx_ensure()) {
		return false;
	}
	if (refw_ctx->pending_count != 0u) {
		const uint8_t descriptor = refw_ctx->pending_desc[refw_ctx->pending_tail];
		if (descriptor_out != NULL) {
			*descriptor_out = descriptor;
		}
		if (block_out != NULL) {
			memcpy(block_out, refw_ctx->pending_block[refw_ctx->pending_tail], RT4D_REFW_DMR_BLOCK_BYTES);
		}
		refw_ctx->last_descriptor = descriptor;
		refw_ctx->pending_desc[refw_ctx->pending_tail] = 0u;
		memset(refw_ctx->pending_block[refw_ctx->pending_tail], 0, RT4D_REFW_DMR_BLOCK_BYTES);
		refw_ctx->pending_tail = (uint8_t)((refw_ctx->pending_tail + 1u) % RT4D_REFW_PENDING_SLOTS);
		refw_ctx->pending_count--;
		refw_ctx->delivered_count++;
		return true;
	}
	if (refw_dmr_service_data(&refw_ctx->rx, descriptor_out, block_out)) {
		refw_ctx->delivered_count++;
		return true;
	}
	return false;
}

void rt4d_baseband_refw_dmr_cleanup(void)
{
	if (!refw_ctx_ensure()) {
		return;
	}
	refw_ctx->notification_head = refw_ctx->notification_tail =
		refw_ctx->notification_count = 0u;
	memset(refw_ctx->notifications, 0, sizeof(refw_ctx->notifications));
	refw_ctx->pending_head = refw_ctx->pending_tail = refw_ctx->pending_count = 0u;
	memset(refw_ctx->pending_desc, 0, sizeof(refw_ctx->pending_desc));
	memset(refw_ctx->pending_block, 0, sizeof(refw_ctx->pending_block));
	refw_dmr_cleanup(&refw_ctx->rx);
}

uint32_t rt4d_baseband_refw_dmr_accepted_count(void)
{
	return refw_ctx_ensure() ? refw_ctx->rx.frames_accepted : 0u;
}

uint32_t rt4d_baseband_refw_dmr_rejected_count(void)
{
	return refw_ctx_ensure() ? refw_ctx->rx.frames_rejected : 0u;
}

uint32_t rt4d_baseband_refw_dmr_rx60_count(void)
{
	return refw_ctx_ensure() ? refw_ctx->rx60_count : 0u;
}

uint32_t rt4d_baseband_refw_dmr_pending60_count(void)
{
	return refw_ctx_ensure() ? refw_ctx->pending60_count : 0u;
}

uint32_t rt4d_baseband_refw_dmr_delivered_count(void)
{
	return refw_ctx_ensure() ? refw_ctx->delivered_count : 0u;
}

uint8_t rt4d_baseband_refw_dmr_last_delivered_descriptor(void)
{
	return refw_ctx_ensure() ? refw_ctx->last_descriptor : 0u;
}

uint32_t rt4d_baseband_refw_dmr_pending_count(void)
{
	if (!refw_ctx_ensure()) {
		return 0u;
	}
	return (uint32_t)refw_ctx->pending_count + (refw_dmr_has_pending(&refw_ctx->rx) ? 1u : 0u);
}

uint32_t rt4d_baseband_refw_dmr_pending_dropped_count(void)
{
	return refw_ctx_ensure() ? refw_ctx->pending_dropped : 0u;
}

void rt4d_baseband_refw_dmr_reset(void)
{
	(void)refw_ctx_ensure();
	refw_state_reset();
	rx_len = 0u;
}
#endif
uint8_t rt4d_baseband_n59_count(void) { return stage_get(0u); }
uint8_t rt4d_baseband_n06_count(void) { return stage_get(4u); }
uint8_t rt4d_baseband_n07_count(void) { return stage_get(8u); }
uint8_t rt4d_baseband_n54_count(void) { return stage_get(12u); }
uint8_t rt4d_baseband_n62_count(void) { return stage_get(16u); }
uint8_t rt4d_baseband_n3e_count(void) { return stage_get(20u); }
uint8_t rt4d_baseband_sniff_drop_count(void) { return stage_get(24u); }

bool rt4d_baseband_boot_seen(void) { return boot_notify_seen; }
void rt4d_baseband_boot_reset(void) { boot_notify_seen = false; }

#if defined(RT4D_HOST_TEST)
void rt4d_host_reply_wait_arm(uint8_t cmd)
{
	const uint8_t frame[] = { RT4D_BB_START, cmd };
	(void)arm_reply_wait(frame, sizeof frame);
}

void rt4d_host_reply_wait_arm_frame(const uint8_t *frame, uint16_t len)
{
	arm_reply_wait(frame, len);
}

bool rt4d_host_reply_wait_hit(void) { return reply_wait_hit; }
bool rt4d_host_reply_wait_rejected(void) { return reply_wait_reject; }
void rt4d_host_reply_wait_clear(void)
{
	end_reply_wait();
}

bool rt4d_baseband_wait_boot(uint32_t timeout_ms)
{
	(void)timeout_ms;
	bool seen = boot_notify_seen;
	boot_notify_seen = false;
	return seen;
}

static void baseband_rx_ring_reset(void) {}
#endif

// ---------------------------------------------------------------------------------------------------------------
#if defined(RT4D_PCM_RX_ONLY) && !defined(RT4D_HOST_TEST_TRANSPORT)
#if CONFIG_VFO_DMR_DISCOVERY
extern bool rt4d_discovery_open_pending(void);
#endif
#if RT4D_FIELD_P25_RX
#if RT4D_FIELD_P25_TX
extern bool rt4d_p25_tx_command(const uint8_t *,uint16_t);
#endif
extern bool rt4d_p25_rx_command(uint8_t cmd, const uint8_t *p, uint16_t n);
#endif
// The recorder and normal RX setup use the same allowlist on target and in the host transport.
static bool restricted_frame_allowed(const uint8_t *frame, uint16_t len)
{
	if (!frame || len < RT4D_BB_OVERHEAD) return false;
#if RT4D_FIELD_P25_RX
 if (frame[1]==0xb0 || frame[1]==0xb1 || frame[1]==0xbe ||
     (frame[1]==0xb5 && len>RT4D_BB_OVERHEAD && frame[8]!=9)) {
  uint8_t cmd, tag, status;
  uint16_t n;
  const uint8_t *p;
  return rt4d_baseband_parse(frame,len,&cmd,&tag,&status,&p,&n) &&
         tag==1 && status==1 && (rt4d_p25_rx_command(cmd,p,n)
#if RT4D_FIELD_P25_TX
          || (cmd==0xb5 && rt4d_p25_tx_command(p,n))
#endif
         );
 }
#endif
 switch (frame[1]) {
	#if RT4D_FAST
 case 0x42: {
  uint8_t cmd,tag,status; uint16_t n; const uint8_t *p;
  return len==RT4D_BB_OVERHEAD+1u && rt4d_baseband_parse(frame,len,&cmd,&tag,&status,&p,&n)
    && tag==1 && status==1 && n==1 && p[0]==0xff;
 }
#endif
 case 0x25: case 0x45: case 0x48: case 0x4c: case 0x0d: case 0x82: case 0x2a:
		return true;
	case 0x57: case 0x81:
		return len == RT4D_BB_OVERHEAD + 2u && !frame[8] && !frame[9];
	case 0x62: {
		// Exactly the two-byte close, filtered reports or authorized VFO discovery request.
		uint8_t cmd, tag, status;
		uint16_t n;
		const uint8_t *p;
		if (len != RT4D_BB_OVERHEAD + 2u ||
		    !rt4d_baseband_parse(frame, len, &cmd, &tag, &status, &p, &n) ||
		    n != 2u || tag != 1u || status != 1u || p[1] > 1u) return false;
		if (!p[0]) return true;
#if CONFIG_VFO_DMR_DISCOVERY
		return p[0] == 1u && p[1] == 1u && rt4d_discovery_open_pending();
#else
		return false;
#endif
	}
	case 0xb5:
		return len >= RT4D_BB_OVERHEAD + 2u && frame[8] == 9u;
#if RT4D_LOCAL_PTT
	case 0x06: {
		if (len != RT4D_BB_OVERHEAD + 5u || frame[0] != RT4D_BB_START || frame[2] != 1u ||
		    frame[6] || frame[7] != 5u || frame[13] != RT4D_BB_END ||
		    (frame[8] != 1u && frame[8] != 2u)) return false;
		if (frame[3] == 0xffu) return true;	// release works even after K1 wakes
		uint32_t id = (uint32_t)frame[10] << 16 | (uint32_t)frame[11] << 8 | frame[12];
		return frame[3] == 1u && !frame[9] && rt4d_local_dmr_start_allowed(frame[8], id);
	}
#endif
	default: return false;
	}
}
#endif

// The link (hardware only; the host test compiles the frame code, D1 07 helpers and parser/queues above)

#if !defined(RT4D_HOST_TEST)

#if RT4D_IDLE_WATCH && CONFIG_RT4D_VFO_DUAL12
// Four D107 frames can be waiting after a delayed radio poll. Keep a
// power-of-two byte ring so the USART3 ISR still wraps with a mask.
#define RX_RING 1024u
#else
#define RX_RING 512u
#endif

static volatile uint8_t rx_ring[RX_RING];
static volatile uint16_t rx_head, rx_tail;

bool rt4d_baseband_between_frames(void)
{
	return !rx_len && rx_head == rx_tail;
}

static volatile uint32_t diag_rx_bytes, diag_rx_errors;
static volatile bool diag_sniff;
static volatile uint32_t diag_sniff_bytes;
static volatile bool pt_active;
static volatile bool pt_clean;
static volatile bool pt_ready;	// false while the HF6853 is held in reset: drop host bytes, keep pacing
static volatile uint32_t pt_last_ms;
// Raw bridge queues: the interrupts only push bytes, so neither side can overrun the other when a
// burst of back-to-back bytes arrives. The K1 host task drains both through rt4d_baseband_bridge_pump().
#define PT_RING 512u
static volatile uint8_t pt_host_ring[PT_RING];
static volatile uint16_t pt_host_head, pt_host_tail;
static volatile uint8_t pt_mod_ring[PT_RING];
static volatile uint16_t pt_mod_head, pt_mod_tail;
static bool baseband_ready;

static void baseband_rx_ring_reset(void)
{
	uint32_t primask = stage_lock();
	rx_head = rx_tail = 0u;
	stage_unlock(primask);
}

#if defined(RT4D_BB_TRACE)
// Diagnostic only: mirror every HF6853 0x68 frame to the K1 port (USART6 TX, PA11, 115200 8N1) as
// "T/R <ms> <hex>". Build with BB_TRACE=y; the normal image does not compile this in.
// Trace storage reuses the idle pt_host_ring (PT_RING=512 B, 511 usable) while passthrough is off;
// sniff has its own module ring. Whole lines are enqueued atomically (a line that does not fit is
// dropped and counted, never split), so the bounded ring is lossy under sustained back-to-back control
// traffic. The status loop drains at most TRACE_PUMP_MAX bytes per call to stay bounded.
#define TRACE_PUMP_MAX	256u
static rt4d_trace_ring_t trace_ring;

static void trace_init(void)
{
	at32_pin_af(GPIOA, AT32_PIN(11), RT4D_AF_USART6, false);
	at32_uart_start(USART6, 115200, true);
	rt4d_trace_ring_init(&trace_ring, pt_host_ring, PT_RING);
	for (const char *m = "#TRACE\r\n"; *m != 0; m++) {
		at32_uart_put(USART6, (uint8_t)*m);
	}
}

static void trace_hex(char dir, const uint8_t *f, uint16_t n)
{
	if (pt_active || diag_sniff) {
		return;
	}
	(void)rt4d_trace_ring_put_line(&trace_ring, dir, hal_millis(), f, n);
}

void rt4d_baseband_trace_pump(void)
{
	if (pt_active || diag_sniff) {
		return;
	}
	for (uint16_t n = 0u; n < TRACE_PUMP_MAX; n++) {
		uint8_t b;
		if (!rt4d_trace_ring_get(&trace_ring, &b)) {
			break;
		}
		at32_uart_put(USART6, b);
	}
}

uint32_t rt4d_baseband_trace_dropped_count(void)
{
	return trace_ring.dropped;
}
#endif

bool rt4d_baseband_wait_boot(uint32_t timeout_ms)
{
	if (!baseband_ready) {
		return false;
	}
	if (boot_notify_seen) {
		boot_notify_seen = false;
		return true;
	}
	uint32_t start = hal_millis();
	while ((uint32_t)(hal_millis() - start) < timeout_ms) {
		rt4d_baseband_poll();
		if (boot_notify_seen) {
			boot_notify_seen = false;
			return true;
		}
		hal_watchdog_feed();
		hal_delay_ms(1);
	}
	boot_notify_seen = false;
	return false;
}

// Park the module and release the shared BK4819 bus: PB1 is the DIG_POWER-EN gate, held low by the stock
// analog FM path, while the HF6853's own SPI pins reach BK4819 through 100R resistors (schematic sheets DIG/RF).
void rt4d_baseband_power_off(void)
{
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	baseband_ready = false;
#if RT4D_FAST
 sleeping=false;
#endif
 boot_notify_seen = false;
	NVIC_DisableIRQ(USART3_IRQn);
	at32_pin_write(GPIOB, AT32_PIN(1), false);
	power_park(&modem_hold, hal_millis());
	reply_wait = false;
	reply_wait_hit = false;
	reply_wait_reject = false;
	reply_wait_be_stop = false;
	rx_head = rx_tail = 0u;
	rx_len = 0u;
#if defined(RT4D_REFW_DMR_RX01) && RT4D_REFW_DMR_RX01
	refw_state_reset();
#endif
	tap_head = tap_tail = tap_count = 0u;
	tap_lost = false;
#if RT4D_D107_QUEUE
	rt4d_baseband_sample_flush();
#endif
	audio_head = audio_tail = audio_count = 0u;
	voice_head = voice_tail = voice_count = 0u;
	monitor_upload_reset();
	rt4d_baseband_sms_address(0u, 0u);
	stage_active(false, NULL);
	__set_PRIMASK(primask);
	rt4d_rf_reclaim();
}

bool rt4d_baseband_hw_ready(void)
{
	return baseband_ready;
}

#if RT4D_FAST
// HF6853 V5.2 sections 3.48 and 3.44. Only enter from idle DMR,
// and only wake after the controller has relinquished all three lines.
bool rt4d_bb_sleeping(void) { return sleeping; }

bool rt4d_bb_sleep(void)
{
 uint8_t f[RT4D_BB_OVERHEAD+1], ff=0xff;
 if (!baseband_ready || !rt4d_rf_hf_owned() || pt_active || reply_wait) return false;
 uint16_t n=rt4d_baseband_build(f,0x42,1,1,&ff,1);
 if (!rt4d_baseband_send(f,n,90) || !baseband_ready || boot_notify_seen) return false;
 sleeping=true;
 baseband_ready=false;
 return true;
}

bool rt4d_bb_resume(void)
{
 if (!sleeping || pt_active || !rt4d_rf_hf_owned()) return false;
 uint8_t f[RT4D_BB_OVERHEAD+15], pad[15];
 memset(pad,0x0f,sizeof pad);
 uint16_t n=rt4d_baseband_build(f,0x3e,1,1,pad,sizeof pad);
 awake_notice=false;
 sleeping=false;
 for (unsigned i=0;i<n;i++) at32_uart_put(USART3,f[i]);
 uint32_t start=hal_millis();
 while (hal_millis()-start<130u) {
  rt4d_baseband_poll();
  if (boot_notify_seen) return false;
  if (awake_notice) {
   baseband_ready=true;
   return true;
  }
  hal_watchdog_feed();
  hal_delay_ms(1);
 }
 return false;
}
#endif

void USART3_IRQHandler(void)
{
	int32_t c = at32_uart_take(USART3);
	if (c == AT32_UART_ERROR) {
		diag_rx_errors++;
		return;
	}
	if (c < 0) {
		return;
	}
	diag_rx_bytes++;
	if (pt_active) {
		// Raw bridge: queue the HF6853's byte for the K1 host (pt_last_ms tracks host traffic only,
		// so a babbling module cannot keep the AT32 stuck in the bridge).
		uint16_t next = (uint16_t)((pt_mod_head + 1u) % PT_RING);
		if (next != pt_mod_tail) {
			pt_mod_ring[pt_mod_head] = (uint8_t)c;
			pt_mod_head = next;
		}
		return;
	}
	if (diag_sniff) {
		uint16_t next = (uint16_t)((pt_mod_head + 1u) % PT_RING);
		if (next != pt_mod_tail) {
			pt_mod_ring[pt_mod_head] = (uint8_t)c;
			pt_mod_head = next;
			diag_sniff_bytes++;
#if CONFIG_RT4D_VFO_DUAL12
			USART6->CTRL1 |= USART_CTRL1_TDBEIEN;
#endif
		} else {
			stage_inc(24u);
		}
	}
	uint16_t next = (uint16_t)((rx_head + 1u) % RX_RING);
	if (next != rx_tail) {
		rx_ring[rx_head] = (uint8_t)c;
		rx_head = next;
	} else {
		diag_rx_overflow++;
	}
}

void rt4d_baseband_init(void)
{
#if RT4D_FAST
 if (sleeping) rt4d_baseband_power_off();
#endif
 trace_init();
	boot_notify_seen = false;
	reply_wait = false;
	reply_wait_hit = false;
	reply_wait_reject = false;
	reply_wait_be_stop = false;
	uint32_t wait_ms = power_remaining(&modem_hold, hal_millis(), !at32_pin_read(GPIOB, AT32_PIN(1)));
	at32_pin_out(GPIOB, AT32_PIN(1), false, false);
	if (wait_ms) hal_delay_ms(wait_ms);
	at32_pin_write(GPIOB, AT32_PIN(1), true);
	// The HF6853 bootloader/application needs a few hundred ms after PB1 rises before it services 0x68
	// frames. Keep the initial settle, then enable USART3 and wait boundedly for the application boot
	// notification (68 1A ...) so a cold module (~1.5 s) is ready before B0/B1/air or direct DMR entry.
	hal_delay_ms(250);
	at32_pin_af(GPIOA, AT32_PIN(7), RT4D_AF_USART3_TX, false);
	at32_pin_rx(GPIOA, AT32_PIN(6), RT4D_AF_USART3_RX, AT32_PULL_UP);
	at32_uart_start(USART3, 115200, true);
	rx_head = rx_tail = 0u;
	rx_len = 0u;
#if defined(RT4D_REFW_DMR_RX01) && RT4D_REFW_DMR_RX01
	refw_state_reset();
#endif
	replies = 0u;
	tap_head = tap_tail = tap_count = 0u;
	tap_lost = false;
#if RT4D_D107_QUEUE
	rt4d_baseband_sample_flush();
#endif
	audio_head = audio_tail = audio_count = 0u;
	voice_head = voice_tail = voice_count = 0u;
	monitor_upload_reset();
	rt4d_baseband_sms_address(0u, 0u);
	diag_stage = 0u;
#if defined(RT4D_BB_TRACE)
	if (!pt_active) {
		pt_mod_head = pt_mod_tail = 0u;
	}
#endif
	baseband_ready = true;
	NVIC_EnableIRQ(USART3_IRQn);
	if (!rt4d_baseband_wait_boot(RT4D_BB_BOOT_WAIT_MS)) {
		// Missing boot acknowledgment: fail closed instead of leaving stale ready state behind.
		rt4d_baseband_power_off();
	}
}

bool rt4d_baseband_ensure_init(void)
{
	if (baseband_ready) {
		return false;
	}
	rt4d_baseband_init();
	return baseband_ready;
}

static void passthrough_start(bool clean)
{
	static const uint8_t connect[5] = { 0x01u, 0xE0u, 0xFCu, 0x01u, 0x00u };
	pt_clean = clean;
	pt_ready = false;
	diag_sniff = false;
#if CONFIG_RT4D_VFO_DUAL12
	USART6->CTRL1 &= ~USART_CTRL1_TDBEIEN;
#endif
	pt_active = true;
#if RT4D_FAST
 sleeping=false;
#endif
 pt_last_ms = hal_millis();	// the bridge is live during the connect burst too; polling must not time it out
	pt_host_head = pt_host_tail = 0u;
	pt_mod_head = pt_mod_tail = 0u;
#if defined(RT4D_BB_TRACE)
	rt4d_trace_ring_init(&trace_ring, pt_host_ring, PT_RING);
#endif
	rx_head = rx_tail = 0u;
	rx_len = 0u;
	// The BK7252 bootloader samples UART1 only briefly after reset, so have USART3 ready *before*
	// the PB1 release, then send the Beken connect frame immediately. The host may send it again;
	// the bootloader tolerates repeats (the OEM tool retries it too).
	if (!clean) {
		for (const char *m = "#PT\r\n"; *m != 0; m++) {
			at32_uart_put(USART6, (uint8_t)*m);
		}
	}
	at32_pin_af(GPIOA, AT32_PIN(7), RT4D_AF_USART3_TX, false);
	at32_pin_rx(GPIOA, AT32_PIN(6), RT4D_AF_USART3_RX, AT32_PULL_UP);
	at32_uart_start(USART3, 115200, true);
	NVIC_EnableIRQ(USART3_IRQn);
	rt4d_baseband_power_on();
	// The bootloader in the HF6853 samples UART1 for only a short window. In raw recovery mode the
	// AT32 sends the connect frame for ~1 s. In the clean DMR bridge the OEM tool is already retrying
	// its own connect frames (~4 ms apart); those are forwarded straight through by USART6_IRQHandler
	// (also during the 200 ms PB1 pulse), so do not write USART3 from this context as well: two
	// writers would interleave bytes in the transmit data register.
	if (!clean) {
		for (uint16_t n = 0; n < 100u; n++) {
			for (uint8_t i = 0; i < sizeof(connect); i++) {
				at32_uart_put(USART3, connect[i]);
			}
			hal_delay_ms(10);
		}
	}
	pt_ready = true;	// PB1 has been released; host bytes now pass through at their own pace
	if (!clean) {
		for (const char *m = "#PD\r\n"; *m != 0; m++) {
			at32_uart_put(USART6, (uint8_t)*m);
		}
	} else {
		at32_pin_write(GPIOA, AT32_PIN(13), true);	// red LED: DMR update bridge
		at32_pin_write(GPIOA, AT32_PIN(14), false);
	}
	pt_last_ms = hal_millis();
}

static void passthrough_stop(void)
{
	pt_active = false;
	pt_clean = false;
	pt_ready = false;
	pt_host_head = pt_host_tail = 0u;
	pt_mod_head = pt_mod_tail = 0u;
#if defined(RT4D_BB_TRACE)
	rt4d_trace_ring_init(&trace_ring, pt_host_ring, PT_RING);
#endif
	rx_head = rx_tail = 0u;
	rx_len = 0u;
	rt4d_baseband_power_off();	// leave the HF6853 parked and off the shared BK4819 bus
}

void rt4d_baseband_passthrough(bool on)
{
	if (on) {
		passthrough_start(false);
	} else {
		passthrough_stop();
	}
}

void rt4d_baseband_dmr_update_enter(void)
{
	passthrough_start(true);
}

void rt4d_baseband_dmr_update_exit(void)
{
	passthrough_stop();
}

// Called from the USART6 interrupt for each host byte while the bridge is active.
void rt4d_baseband_passthrough_host_byte(uint8_t b)
{
	if (!pt_active) {
		return;
	}
	pt_last_ms = hal_millis();
	if (!pt_ready) {
		// The HF6853 is still in reset (PB1 low): discard, so the frames that were queued during
		// the pulse do not flush back-to-back and overrun the bootloader's paced UART receiver.
		return;
	}
	uint16_t next = (uint16_t)((pt_host_head + 1u) % PT_RING);
	if (next != pt_host_tail) {
		pt_host_ring[pt_host_head] = b;
		pt_host_head = next;
	}
}

// Drain both bridge queues from the host task. USART TX is polled at line rate, interleaving the
// directions one byte at a time; a short grace wait picks up the next byte of a continuous stream.
void rt4d_baseband_bridge_pump(void)
{
	if (!pt_active) {
		return;
	}
	for (;;) {
		bool moved = false;
		if (pt_host_tail != pt_host_head) {
			uint8_t b = pt_host_ring[pt_host_tail];
			pt_host_tail = (uint16_t)((pt_host_tail + 1u) % PT_RING);
			at32_uart_put(USART3, b);
			moved = true;
		}
		if (pt_mod_tail != pt_mod_head) {
			uint8_t b = pt_mod_ring[pt_mod_tail];
			pt_mod_tail = (uint16_t)((pt_mod_tail + 1u) % PT_RING);
			at32_uart_put(USART6, b);
			moved = true;
		}
		if (moved) {
			continue;
		}
		uint32_t start = hal_micros();
		bool got = false;
		while ((uint32_t)(hal_micros() - start) < 300u) {
			if (pt_host_tail != pt_host_head || pt_mod_tail != pt_mod_head) {
				got = true;
				break;
			}
		}
		if (!got) {
			break;
		}
	}
}

bool rt4d_baseband_passthrough_active(void)
{
	return pt_active;
}

bool rt4d_baseband_passthrough_clean(void)
{
	return pt_active && pt_clean;
}

__attribute__((noinline)) void rt4d_baseband_poll(void)
{
	if (pt_active) {
		if (pt_clean) {
			at32_pin_write(GPIOA, AT32_PIN(13), true);
			at32_pin_write(GPIOA, AT32_PIN(14), false);
		}
		// Safety net: a host that walks away (or a finished flash) must not leave the link in raw mode.
		// The clean DMR update bridge reboots the radio on idle after a completed flash, leaving the
		// HF6853 bootloader timeout to reboot the module.
		uint32_t idle = (uint32_t)(hal_millis() - pt_last_ms);
		if (pt_clean ? (idle > 6000u) : (idle > 30000u)) {
			if (pt_clean) {
				NVIC_SystemReset();
			}
			passthrough_stop();
		}
		return;	// the USART3 interrupt forwards to USART6
	}
	while (rx_tail != rx_head) {
		uint8_t b = rx_ring[rx_tail];
		rx_tail = (uint16_t)((rx_tail + 1u) % RX_RING);
		feed(b);
	}
	rt4d_baseband_dmr_service(hal_millis());
}

bool rt4d_baseband_send(const uint8_t *frame, uint16_t len, uint16_t timeout_ms)
{
#ifdef RT4D_PCM_RX_ONLY
	if (!restricted_frame_allowed(frame, len)) return false;
#endif
	if (!baseband_ready) {
		return false;	// HF6853 is parked (PB1 low / USART3 off): fail fast instead of blocking on a reply
	}
	uint32_t start = hal_millis();

	// Wait for a reply carrying this command with response a1=0 and success status a2=0. An
	// unsolicited frame (for example the HF6853 boot notification 68 1A) or a matching command with a
	// nonzero status must not satisfy the wait; B1 26-byte status 1 is rejected. The 06 call transition is handled separately. Another
	// exception is the .24 BE stop request (payload 01 01 00 00), whose reply is a1=0/a2=1; BE start
	// still requires status 0. A rejected status fails this command immediately.
	if (!arm_reply_wait(frame, len)) return false;
#if RT4D_LOCAL_PTT || defined(RT4D_K1_MAINTENANCE_ONLY)
	// Release during call construction must cancel before the first UART byte.
	bool start_call = frame[1] == 0x06u && frame[3] == 1u;
	if (start_call && !rt4d_local_ptt_held()) {
		end_reply_wait();
		return false;
	}
#endif
	trace_hex('T', frame, len);
	for (uint16_t i = 0; i < len; i++) {
		at32_uart_put(USART3, frame[i]);
	}
	while ((uint32_t)(hal_millis() - start) < timeout_ms) {
		rt4d_baseband_poll();
#if RT4D_LOCAL_PTT || defined(RT4D_K1_MAINTENANCE_ONLY)
		// Release wins even when an ACK arrived in this poll. A start
		// with uncertain outcome must park the modem. Never block stop.
		if (start_call && !rt4d_local_ptt_held()) break;
#endif
		// A boot notification cancels the transaction. Do not wait out
		// the old timeout while the new modem session is already running.
		if (!reply_wait) break;
		if (reply_wait_hit || reply_wait_reject) {
			bool ok = reply_wait_hit;
			end_reply_wait();
			return ok;
		}
		hal_watchdog_feed();
		hal_delay_ms(1);
	}
	end_reply_wait();
	return false;
}

bool rt4d_baseband_send_noack(const uint8_t *frame, uint16_t len)
{
#ifdef RT4D_PCM_RX_ONLY
	return false;
#endif
	if (!baseband_ready || frame == NULL || len == 0u) {
		return false;	// parked link or malformed frame: fail closed, write nothing
	}
	trace_hex('T', frame, len);
	for (uint16_t i = 0; i < len; i++) {
		at32_uart_put(USART3, frame[i]);
	}
	return true;
}

bool rt4d_baseband_last_reply(uint8_t *cmd, const uint8_t **payload, uint16_t *len)
{
	if (replies == 0u) {
		return false;
	}
	if (cmd != NULL) {
		*cmd = last_cmd;
	}
	if (payload != NULL) {
		*payload = last_payload;
	}
	if (len != NULL) {
		*len = last_len;
	}
	return true;
}

// Raw baseband sniff for bench work: mirror USART3 bytes to K1 (no framing, diag text muted
// by the radio task) while the normal parser keeps running. Uses the bridge's module ring.
void rt4d_baseband_sniff(bool on)
{
	if (on == diag_sniff) {
		return;
	}
	if (on) {
		if (pt_active) {
			return;
		}
		pt_mod_head = pt_mod_tail = 0u;
		diag_sniff_bytes = 0;
		diag_sniff = true;
	} else {
		diag_sniff = false;
#if CONFIG_RT4D_VFO_DUAL12
	USART6->CTRL1 &= ~USART_CTRL1_TDBEIEN;
#endif
		pt_mod_head = pt_mod_tail = 0u;
	}
}

bool rt4d_baseband_sniff_active(void)
{
	return diag_sniff;
}

uint32_t rt4d_baseband_sniff_bytes_count(void)
{
	return diag_sniff_bytes;
}

#if CONFIG_RT4D_VFO_DUAL12
// USART3 produces bytes. Only the USART6 ISR consumes them while sniffing.
// Let the radio task classify D107 without blocking K1 behind the scheduler.
void rt4d_sniff_tx_irq(void)
{
	if (!(USART6->CTRL1 & USART_CTRL1_TDBEIEN) || !(USART6->STS & USART_STS_TDBE)) return;
	if (diag_sniff && pt_mod_tail != pt_mod_head) {
		USART6->DT = pt_mod_ring[pt_mod_tail];
		pt_mod_tail = (uint16_t)((pt_mod_tail + 1u) % PT_RING);
	} else {
		USART6->CTRL1 &= ~USART_CTRL1_TDBEIEN;
		if (diag_sniff && pt_mod_tail != pt_mod_head) USART6->CTRL1 |= USART_CTRL1_TDBEIEN;
	}
}
#endif

// Drain at most 64 sniff bytes to K1; true when any were sent.
bool rt4d_baseband_sniff_pump(void)
{
	if (!diag_sniff) {
		return false;
	}
	bool moved = false;
	for (uint16_t n = 0; n < 64u && pt_mod_tail != pt_mod_head; n++) {
		uint8_t b = pt_mod_ring[pt_mod_tail];
		pt_mod_tail = (uint16_t)((pt_mod_tail + 1u) % PT_RING);
		at32_uart_put(USART6, b);
		moved = true;
	}
	return moved;
}

uint32_t rt4d_baseband_rx_bytes_count(void) { return diag_rx_bytes; }
uint32_t rt4d_baseband_rx_errors_count(void) { return diag_rx_errors; }

#else

// Host tests that exercise the parser and the air provider together supply their own transport stubs
// (e.g. boards/rt4d/tests/p25AirRxTest.c) by defining RT4D_HOST_TEST_TRANSPORT.
#ifndef RT4D_HOST_TEST_TRANSPORT
void rt4d_baseband_power_off(void)
{
	monitor_upload_reset();
	rt4d_baseband_sms_address(0u, 0u);
}
bool rt4d_baseband_hw_ready(void) { return false; }
void rt4d_baseband_init(void)
{
	monitor_upload_reset();
	rt4d_baseband_sms_address(0u, 0u);
}
// Host-only seam so actual-board harnesses can exercise cold (true) vs warm (false) ensure_init
// without changing target behavior; NULL keeps legacy host-stub behavior (false).
bool (*rt4d_host_baseband_ensure_init)(void);
bool rt4d_baseband_ensure_init(void)
{
	return rt4d_host_baseband_ensure_init != NULL ? rt4d_host_baseband_ensure_init() : false;
}
void rt4d_baseband_poll(void) {}
void rt4d_baseband_passthrough(bool on) { (void)on; }
bool rt4d_baseband_passthrough_active(void) { return false; }
bool rt4d_baseband_passthrough_clean(void) { return false; }
void rt4d_baseband_dmr_update_enter(void) {}
void rt4d_baseband_dmr_update_exit(void) {}
void rt4d_baseband_passthrough_host_byte(uint8_t b) { (void)b; }
void rt4d_baseband_bridge_pump(void) {}
uint32_t rt4d_baseband_rx_bytes_count(void) { return 0u; }
uint32_t rt4d_baseband_rx_errors_count(void) { return 0u; }
void rt4d_baseband_sniff(bool on) { (void)on; }
bool rt4d_baseband_sniff_active(void) { return false; }
uint32_t rt4d_baseband_sniff_bytes_count(void) { return 0u; }
bool rt4d_baseband_sniff_pump(void) { return false; }
bool (*rt4d_host_baseband_tx)(const uint8_t *frame, uint16_t len, bool wait_ack, uint16_t timeout_ms);
bool (*rt4d_host_baseband_reply)(uint8_t *cmd, const uint8_t **payload, uint16_t *len);

bool rt4d_baseband_send(const uint8_t *frame, uint16_t len, uint16_t timeout_ms)
{
#ifdef RT4D_PCM_RX_ONLY
	if (!restricted_frame_allowed(frame, len)) return false;
#endif
	return rt4d_host_baseband_tx != NULL && rt4d_host_baseband_tx(frame, len, true, timeout_ms);
}

bool rt4d_baseband_send_noack(const uint8_t *frame, uint16_t len)
{
#ifdef RT4D_PCM_RX_ONLY
	return false;
#endif
	return rt4d_host_baseband_tx != NULL && rt4d_host_baseband_tx(frame, len, false, 0u);
}
bool rt4d_baseband_last_reply(uint8_t *cmd, const uint8_t **payload, uint16_t *len)
{
	if (rt4d_host_baseband_reply != NULL) {
		return rt4d_host_baseband_reply(cmd, payload, len);
	}
	if (replies == 0u) {
		return false;
	}
	if (cmd != NULL) {
		*cmd = last_cmd;
	}
	if (payload != NULL) {
		*payload = last_payload;
	}
	if (len != NULL) {
		*len = last_len;
	}
	return true;
}
#endif

#endif
