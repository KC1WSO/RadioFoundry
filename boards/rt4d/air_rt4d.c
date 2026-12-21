// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// RT-4D air interface provider (hal_air.h): P25/NXDN symbol streams through the patched HF6853 baseband.
//
// RX: the HF6853 cave emits 5F5F frames carrying one 30 ms block of packed hard dibits (D1 06: 144 symbols at 4800
// sym/s, 72 at 2400 sym/s) or, for B5 opt 6 mode 2, 360 4-bit signed discriminator samples (D1 07, 12 kSa/s). The
// baseband parser queues each record; the hard-symbol path turns D1 06 into AIR_EV_RX chunks, while the generic
// sample path feeds D1 07 through the core soft modem (air_softmodem_rx) and hands its chunks to the session.
// TX: air transmit chunks (144 symbols = 36 bytes) are fed to the HF6853 0xB5 symbol feeder, paced by its extended
// free-space ACK and the 4-level LUT/mode commands. The D1 07 sample path is receive only.
#include "config.h"
#if CONFIG_AIR
#include "air_rt4d.h"

#include <stddef.h>
#include <string.h>

#include "air/air_softmodem.h"
#include "air/air_syms.h"
#include "baseband_rt4d.h"
#include "disc_rt4d.h"
#include "dmr_rt4d.h"
#include "audio_hal.h"
#include "sim_rt4d.h"
#include "hal_time.h"
#ifdef RT4D_K1_MAINTENANCE_ONLY
#include "local_ptt.h"
#endif
#include "rf_rt4d.h"
#include "rt4d.h"
#if CONFIG_P25_PHASE2
#include "radio/radio_p25.h"
#endif

#define TX_CHUNK_SYMS	144u
#define TX_CHUNK_BYTES	(TX_CHUNK_SYMS / 4u)
#define TX_DEPTH	3u

#define B5_SIZE		46u
// B1 application init payload: 27 bytes (the stock .24 table ends with the repeated 0xd8). The older
// 26-byte form returns status 01 (error) and is not a successful init; 27 bytes returns a1=0/a2=0.
#define B5_B1_LEN	27u
#define RX_RECORD_US	30000u // D106 hard symbols and D107 discriminator samples
#define SM_CHUNK_SAMPLES	60u	// 5 ms at 12 kSa/s: six chunks per 30 ms D1 07 block

static const uint8_t b1_payload[B5_B1_LEN] = {
	0x01, 0x01, 0x03, 0x17, 0xd9, 0x6c, 0x48, 0x17, 0xd9, 0x6c, 0x48, 0x19, 0xef,
	0x7b, 0x08, 0x19, 0xef, 0x7b, 0x08, 0x1c, 0x03, 0x3f, 0xd8, 0x1c, 0x03, 0x3f, 0xd8,
};

typedef struct {
	bool open;
	bool mode2400;
	bool cal_mode2400;
#if CONFIG_RT4D_VFO_DUAL12
	bool cal_samples;
	uint8_t cal_native; // 0 none, 1 P25 with PCM, 2 NXDN without PCM
#endif
	bool cal_stream_active;
	bool sample_mode;	// D1 07 discriminator samples -> soft modem (receive only)
	bool suppress_audio;	// B5 opt 6 4-byte form: D1 08 audio capture off (NXDN voice uses 0x53/0x54)
	bool lost;		// survives queue cleanup until the core closes this session
	air_event_cb_t cb;
	void *ctx;
	uint32_t rx_next_us; // Valid only while rx_have_next is set.
	bool rx_have_next;

	// Transmit queue
	uint8_t tx_data[TX_DEPTH][1u + TX_CHUNK_BYTES]; // B5 option plus packed symbols
	uint8_t tx_len[TX_DEPTH];
	uint8_t tx_head, tx_count;
	bool tx_ending;
	uint8_t tx_space_due;
	bool tx_started_pending;
	bool tx_running;
	uint8_t tx_free;
	bool tx_abort_pending;
	bool tx_rebooted;
	uint32_t tx_idle_ms; // last nonempty FIFO observation
	uint32_t tx_progress_ms; // last successful symbol upload
} rt4d_air_t;

static rt4d_air_t s;
#if CONFIG_P25_PHASE2
static air_softmodem_t s_sm;
static int16_t s_sm_buf[SM_CHUNK_SAMPLES];
#endif
static uint32_t s_rx_frames;
static rt4d_air_rx_tap_fn s_rx_tap;
static void *s_rx_tap_ctx;

void rt4d_air_set_rx_tap(rt4d_air_rx_tap_fn fn, void *ctx)
{
	s_rx_tap = fn;
	s_rx_tap_ctx = ctx;
}

#if RT4D_AIR_TX_STAGE_DIAG
volatile uint8_t rt4d_air_tx_stage;
#define AIR_TX_STAGE(value) (rt4d_air_tx_stage = (value))
#else
#define AIR_TX_STAGE(value) ((void)0)
#endif

bool rt4d_air_open(void)
{
	return s.open;
}

bool rt4d_air_session_lost(void)
{
	return s.open && s.lost;
}

bool rt4d_air_tx_primed(void)
{
	// LAST seals input, but the queued final chunk still needs a start.
	return s.open && !s.lost && !s.tx_rebooted && s.tx_count && !s.sample_mode && !s.tx_running && !s.tx_abort_pending;
}

uint32_t rt4d_air_rx_frames(void)
{
	return s_rx_frames;
}

static void air_event(uint8_t kind, uint32_t t_us, uint32_t arg, const air_chunk_t *chunk)
{
	air_event_t ev = { .kind = kind, .t_us = t_us, .arg = arg, .chunk = chunk };

	if (s.cb != NULL) {
		s.cb(&ev, s.ctx);
	}
}

#if CONFIG_P25_PHASE2
static void sm_out(const air_chunk_t *c, void *ctx)
{
	(void)ctx;
	air_event(AIR_EV_RX, c->t_us, 0u, c);
}
#endif

static uint32_t now_us(void)
{
	return hal_micros();
}

#include "hard_profile.h"

static uint32_t fit(const air_profile_t *p)
{
	if (p == NULL) {
		return 0;
	}
	if (hard_profile(p)) {
		// The HF6853 demodulator slices hard dibits and its modulator uses its own shaping/LUT.
		return AIR_FIT_RX | AIR_FIT_TX | AIR_FIT_SHAPE_APPROX;
	}
#if CONFIG_P25_PHASE2
	// Generic discriminator sample path: any profile the core soft modem fits on the 12 kSa/s D1 07 stream
	// (P25 Phase 2 H-DQPSK 6000 sym/s; receive only, the HF6853 has no matching sample TX feeder).
	return rt4d_disc_rx_fit(p);
#else
	// No sample-mode consumer in this build: keep the soft-modem state (380 B) out of RAM.
	return 0u;
#endif
}

// D1 08 capture feeds the MCU PCM voice bridge (P25 IMBE). NXDN's RRC+sinc-shaper profile carries its 72-bit
// voice frames through the HF6853 modem hook (0x52/0x53/0x54), not the PCM bridge. Its 88-byte / 10 ms D1 08
// stream beside the 38-byte / 30 ms D1 06 symbol records would consume 10067 B/s of the 11520 B/s USART3 link
// and corrupt received symbols (live diag: rxe/fbad growth in NXDN mode). NXDN therefore uses the optional
// 4th B5 opt 6 byte to suppress D1 08; P25 keeps the 3-byte form and audio capture.
static bool profile_uses_pcm_capture(const air_profile_t *p)
{
	return p != NULL && p->shaper == 0u;
}

#if RT4D_FIELD_P25_TX
extern bool rt4d_p25_local_start(void);
// Only authorize the exact command being sent synchronously by this provider.
static const uint8_t *pending_tx;
static uint16_t pending_len;
bool rt4d_p25_tx_command(const uint8_t *p,uint16_t n)
{
    if (!p || !n || !pending_tx || n!=pending_len || memcmp(p,pending_tx,n)) return false;
    if (p[0]==4) return n==1; // cleanup must work after release
    if (p[0]<=1) {
        if (n!=4 || p[1]!=1 || p[2]!=0 || p[3]!=2) return false;
        if (!p[0]) return true;
        return s.open && s.tx_running && rt4d_p25_local_start();
    }
    return p[0]==2 && n>=2 && n<=1+TX_CHUNK_BYTES && s.open &&
        !s.sample_mode && !s.mode2400 && !s.suppress_audio &&
        (s.tx_running || rt4d_p25_local_start());
}
#endif
static bool send_payload(uint8_t cmd, const void *payload, uint16_t len, uint16_t timeout_ms)
{
	uint8_t f[64];
	uint16_t n = rt4d_baseband_build(f, cmd, 1u, 1u, payload, len);
	#if RT4D_FIELD_P25_TX
    if (cmd==0xb5 && len && ((const uint8_t *)payload)[0]<=4) {
        if (pending_tx || rt4d_sim_hf_quiet(hal_millis())) return false;
        pending_tx=payload;
        pending_len=len;
        bool ok=n && rt4d_baseband_send(f,n,timeout_ms);
        pending_tx=NULL;
        pending_len=0;
        return ok;
    }
#endif
    return n != 0u && rt4d_baseband_send(f, n, timeout_ms);
}

static bool send_b5(const uint8_t *payload, uint16_t len, uint16_t timeout_ms)
{
	if (!send_payload(0xB5u, payload, len, timeout_ms) || s.tx_rebooted) {
		return false;
	}
	uint8_t cmd = 0;
	uint16_t plen = 0;
	const uint8_t *cp = NULL;
	// Options 2..7 must return the extended ACK with the free FIFO count. A stock-style zero-byte or short
	// ACK has no free count and must not let open() claim a patched RX stream is running. (A zero-byte B5
	// status-0 frame is a valid generic command ACK, but it is not this extended ACK.)
	if (!rt4d_baseband_last_reply(&cmd, &cp, &plen) || cmd != 0xB5u || plen < 1u || cp == NULL || cp[0] > 127u) {
		return false;
	}
	s.tx_free = cp[0];
	return true;
}

static bool send_b5_opt(uint8_t opt, uint8_t a, uint8_t b, bool has_b)
{
	uint8_t p[3] = { opt, a, b };
	return send_b5(p, has_b ? 3u : 2u, 40u);
}

// Use the same RX stream format on open and after a feeder reset.
static bool enable_rx(uint8_t mode, bool suppress_audio)
{
	uint8_t rx_on[4] = { 6u, 1u, mode, 1u };
	return send_b5(rx_on, suppress_audio ? 4u : 3u, 40u);
}

static bool hf_be(bool start)
{
	uint8_t p[4] = { 0x01u, 0x01u, 0x00u, start ? 0x01u : 0x00u };
	return send_payload(0xBEu, p, sizeof(p), 40u);
}

static bool hf_b5_stock(bool start)
{
	uint8_t p[4] = { start ? 0x01u : 0x00u, 0x01u, 0x00u, 0x02u };
	return send_payload(0xB5u, p, sizeof(p), 40u);
}

#if CONFIG_P25_PHASE2
// ── P25 Phase 2 H-CPM TX provider (B5 opt 5 mode 2 / opt 2 45-byte bursts) ──
// The cave's B5 opt 6 RX mode is independent of the B5 opt 5 TX mode, so an active D1 06/D1 07 receive stream
// stays enabled across Phase 2 transmissions; only an aborted TX that may leave FIFO bytes forces an opt 4 clear
// (and re-enables the RX stream afterwards). Slot pacing is driven from the baseband provider state machine.
static rt4d_p2_tx_provider_t s_p2;
static uint8_t s_p2_burst[RT4D_P2_TX_BURST_BYTES];
static bool s_p2_have_burst;

static bool p2_b5(const uint8_t *payload, uint16_t len, uint8_t *free_out, void *ctx)
{
	(void)ctx;
	if (!send_b5(payload, len, 40u)) {
		return false;
	}
	if (free_out != NULL) {
		*free_out = s.tx_free;
	}
	return true;
}

static bool p2_stock(bool start, void *ctx)
{
	(void)ctx;
	return hf_b5_stock(start);
}

static void p2_sink_burst(const p25p2_tx_burst_t *b, void *ctx)
{
	(void)ctx;
	memcpy(s_p2_burst, b->burst, RT4D_P2_TX_BURST_BYTES);
	s_p2_have_burst = true;
}

static bool p2_slot(uint8_t pos, uint8_t burst[RT4D_P2_TX_BURST_BYTES], void *ctx)
{
	(void)ctx;
	s_p2_have_burst = false;
	if (!radio_p25_p2_tx_slot(pos, NULL) || !s_p2_have_burst) {
		return false;
	}
	memcpy(burst, s_p2_burst, RT4D_P2_TX_BURST_BYTES);
	return true;
}

static bool p2_rx_restore(void *ctx)
{
	(void)ctx;
	if (!s.open || rt4d_sim_hf_quiet(hal_millis())) {
		return true;
	}
	uint8_t rx_mode = s.sample_mode ? 0x02u : (s.mode2400 ? 0x01u : 0x00u);
	return enable_rx(rx_mode, s.suppress_audio);
}

static bool p2_sink_busy(void *ctx)
{
	(void)ctx;
	return rt4d_p2_tx_provider_active(&s_p2);
}

static const rt4d_p2_tx_ops_t s_p2_ops = {
	.b5 = p2_b5,
	.stock = p2_stock,
	.slot = p2_slot,
	.rx_restore = p2_rx_restore,
};

static const p25p2_tx_sink_t s_p2_sink = {
	.burst = p2_sink_burst,
	.voice = NULL,
	.busy = p2_sink_busy,
};

bool rt4d_air_p2_tx_bind(void)
{
	rt4d_p2_tx_provider_init(&s_p2, &s_p2_ops, NULL);
	s_p2_have_burst = false;
	radio_p25_p2_tx_bind(&s_p2_sink, NULL);
	return true;
}

static void p2_tx_service(void)
{
	uint32_t now_us = hal_micros();
	const p25p2_tx_t *tx = radio_p25_p2_tx();

	if (!rt4d_p2_tx_provider_active(&s_p2)) {
		if (tx == NULL || radio_p25_tx_state() != AIR_TX_ON ||
		    p25p2_tx_state(tx) == P25P2_TX_IDLE) {
			return;
		}
		uint8_t cfg = rt4d_p2_tx_cfg_select(tx->cfg.slot, true, true);
		if (!rt4d_p2_tx_provider_begin(&s_p2, cfg, now_us)) {
			radio_p25_tx_abort();
			return;
		}
	}
	if (tx == NULL || p25p2_tx_state(tx) == P25P2_TX_IDLE) {
		rt4d_p2_tx_provider_abort(&s_p2);
		return;
	}
	bool core_active = p25p2_tx_state(tx) != P25P2_TX_DONE;
	(void)rt4d_p2_tx_provider_service(&s_p2, now_us, core_active);
	if (s_p2.failed) {
		radio_p25_tx_abort();
	}
}
#endif

#if RT4D_FIELD_P25_RX
// Manual P25 Phase 1 receive only. No symbol transmission or startup of a TX stream.
bool rt4d_p25_rx_command(uint8_t cmd, const uint8_t *p, uint16_t n)
{
 if (!p || !n) return false;
 if (cmd == 0xb0) return n == 1 && p[0] == 1;
 if (cmd == 0xb1) return n == sizeof b1_payload && !memcmp(p,b1_payload,n);
 if (cmd == 0xbe) return n == 4 && p[0] == 1 && p[1] == 1 && !p[2] && p[3] <= 1;
 if (cmd != 0xb5) return false;
 switch (p[0]) {
 case 5: return n == 2 && !p[1];
 case 6: return n == 3 && p[1] <= 1 && !p[2];
 case 7: return n >= 2 && n <= 121;
 default: return false;
 }
}
#endif

static bool hf_init_once(bool mode2400)
{
	uint8_t v = 1u;
	if (!send_payload(0xB0u, &v, 1u, 60u)) {
		return false;
	}
	if (!send_payload(0xB1u, b1_payload, sizeof(b1_payload), 60u)) {
		return false;
	}
	if (!send_b5_opt(5u, mode2400 ? 1u : 0u, 0u, false)) {
		return false;
	}
	return true;
}

static bool hf_init(bool mode2400)
{
	// Retry across the HF6853 boot window instead of giving up after the first 60 ms timeout. A failed
	// init used to leave VFO auto-detect in ACQUIRE forever while the UI had already fallen back to FM.
	for (uint8_t attempt = 0; attempt < 12u; attempt++) {
		if (hf_init_once(mode2400)) {
			return true;
		}
		hal_delay_ms(50);
	}
	return false;
}

static void txq_reset(void)
{
	// FIFO discard cannot restore the RX session behind a modem reboot.
	s.lost |= s.tx_rebooted;
	s.tx_head = 0u;
	s.tx_count = 0u;
	s.tx_ending = false;
	s.tx_space_due = 0u;
	s.tx_started_pending = false;
	s.tx_running = false;
	s.tx_abort_pending = false;
	s.tx_rebooted = false;
	s.tx_free = 127u;
}

// Abort completes on the service tick. Do not accept a new header
// into a queue that is about to be discarded.
static uint8_t tx_space(void)
{
	return s.open && !s.lost && !s.tx_rebooted && !s.tx_abort_pending && !s.tx_ending && !s.sample_mode &&
	       s.tx_count < TX_DEPTH ? (uint8_t)(TX_DEPTH - s.tx_count) : 0u;
}

static bool txq_push(const air_tx_chunk_t *c)
{
	if (!tx_space() || c == NULL || !c->nsyms || c->nsyms > TX_CHUNK_SYMS)
		return false;
	uint8_t slot = (uint8_t)((s.tx_head + s.tx_count) % TX_DEPTH);
	uint8_t bytes = (uint8_t)((c->nsyms + 3u) / 4u);
	s.tx_data[slot][0] = 2u;
	memcpy(s.tx_data[slot] + 1, c->syms, bytes);
	s.tx_len[slot] = 1u + bytes;
	s.tx_count++;
	if (c->flags & AIR_TX_LAST) {
		s.tx_ending = true;
	}
	return true;
}

static bool txq_send_one(void)
{
	uint8_t slot = s.tx_head;
	if (!send_b5(s.tx_data[slot], s.tx_len[slot], 20u)) {
		return false;
	}
	s.tx_head = (uint8_t)((s.tx_head + 1u) % TX_DEPTH);
	s.tx_count--;
	s.tx_space_due++;
	return true;
}

static void tx_abort_cleanup(bool clear);

static __attribute__((noinline)) bool tx_fifo_query(void)
{
	bool ok = send_b5_opt(5u, s.mode2400, 0u, false);
	if (!ok && !s.tx_running) s.lost = true;
	return ok;
}

bool rt4d_air_tx_preflight(void)
{
	AIR_TX_STAGE(RT4D_AIR_TX_PREFLIGHT);
	if (!rt4d_air_tx_primed() || rt4d_sim_hf_quiet(hal_millis())) return false;
	if (!hf_init_once(s.mode2400)) {
		s.lost = true;
		return false;
	}
#ifdef RT4D_K1_MAINTENANCE_ONLY
	// Playback can leave bytes in the shared FIFO. Give its consumer two
	// bounded chances to drain before keying. A released key cancels the wait.
	for (unsigned tries = 2u; s.tx_free != 127u; --tries) {
		if (!tries || !rt4d_local_ptt_held()) return false;
		hal_delay_ms(30);
		if (!tx_fifo_query()) return false;
	}
	if (!rt4d_local_ptt_held()) return false;
	AIR_TX_STAGE(RT4D_AIR_TX_BOARD_AFTER_PREFLIGHT);
	return true;
#else
	if (s.tx_free == 127u) return true;
	// Drain playback before PA keying, without clearing unknown FIFO contents.
	hal_delay_ms(30);
	return tx_fifo_query() && s.tx_free == 127u;
#endif
}

static bool tx_begin(void)
{
	AIR_TX_STAGE(RT4D_AIR_TX_PROVIDER_GATE);
	if (!rt4d_air_tx_primed()) return false;
	// A primed queue must contain real symbols. RX already initialized
	// the modem, so never repeat the cold-boot retry loop while keyed.
	if (rt4d_sim_hf_quiet(hal_millis()) ||
#if defined(RT4D_K1_MAINTENANCE_ONLY) && !RT4D_FIELD_P25_TX
	    !tx_fifo_query() || s.tx_free != 127u
#else
	    !hf_init_once(s.mode2400) || s.tx_free != 127u
#endif
	    ) {
		txq_reset();
		return false;
	}
	// Fill up to the FIFO's initial capacity, then start the digital calibration transmitter.
	AIR_TX_STAGE(RT4D_AIR_TX_UPLOAD);
	for (uint8_t i = 0; ; ++i) {
#ifdef RT4D_K1_MAINTENANCE_ONLY
		// The FIFO query and each upload can block. Check again
		// after the last wait, before START. Never inhibit cleanup.
		if (!rt4d_local_ptt_held()) {
			AIR_TX_STAGE(RT4D_AIR_TX_RELEASED);
			tx_abort_cleanup(i != 0);
			return false;
		}
#endif
		if (i == TX_DEPTH || !s.tx_count) break;
		if (s.tx_free < TX_CHUNK_BYTES || !txq_send_one()) {
			tx_abort_cleanup(true);
			return false;
		}
	}
	AIR_TX_STAGE(RT4D_AIR_TX_START);
	s.tx_running = true; // start may have landed even if the reply was lost
	if (!hf_b5_stock(true)) {
		tx_abort_cleanup(true);
		return false;
	}
#ifdef RT4D_K1_MAINTENANCE_ONLY
	// A release during START's blocking reply wins over a successful ACK.
	if (!rt4d_local_ptt_held()) {
		AIR_TX_STAGE(RT4D_AIR_TX_RELEASED);
		tx_abort_cleanup(true);
		return false;
	}
#endif
	AIR_TX_STAGE(RT4D_AIR_TX_STARTED);
	s.tx_started_pending = true;
	s.tx_idle_ms = s.tx_progress_ms = hal_millis();
	return true;
}

static void tx_abort(void)
{
	if (!s.open) {
		return;
	}
	s.tx_abort_pending = true;
	s.tx_started_pending = false;
	s.tx_ending = false;
	s.tx_count = 0u;
	// Keep tx_running until the service (or close) has stopped the module's transmitter and cleared the FIFO.
}

static void tx_end(void)
{
	// Only a queued or running call can drain. Ignore duplicate end after DONE.
	if (s.tx_count || s.tx_running) s.tx_ending = true;
}

static bool tx_close_radio(void)
{
	bool ok = !s.tx_running || (hf_b5_stock(false) && !s.tx_rebooted);
	if (!ok) s.lost = true;
	txq_reset(); // release the LAST latch before reporting DONE
	return ok;
}

// Abort cleanup: stop the custom transmitter, drop anything left in its symbol FIFO, and restore the RX stream
// (B5 opt 4 clears the shared feeder state; the air session keeps receiving after e.g. a time-out).
static void cancel_tx(bool dirty, bool restore_rx)
{
	tx_close_radio();
	if (!dirty || rt4d_sim_hf_quiet(hal_millis())) {
		return;
	}
	uint8_t clear[1] = { 4u };
	bool cleared = send_payload(0xB5u, clear, sizeof(clear), 40u);
	uint8_t rx_mode = s.sample_mode ? 0x02u : (s.mode2400 ? 0x01u : 0x00u);
	if (!cleared || (restore_rx && !enable_rx(rx_mode, s.suppress_audio))) s.lost = true;
}

static void tx_abort_cleanup(bool dirty)
{
	cancel_tx(dirty, true);
}

static void stop_rx_stream(void);

static bool open_air(const air_profile_t *p, air_event_cb_t cb, void *ctx)
{
#if CONFIG_DSTAR_D107
	if (rt4d_d107_owned()) return false;
#endif
#if CONFIG_RT4D_VFO_DUAL12
	if (s.cal_samples) return false;
#endif
	if (s.open || cb == NULL || fit(p) == 0u) {
		return false;
	}
	s.lost = false;
	// Another air mode takes the HF6853: drop any stock-DMR channel/monitor state left from the previous channel.
	rt4d_radio_leave_dmr();
#if CONFIG_P25_PHASE2
	bool sample = !hard_profile(p);
	if (sample) {
		if (rt4d_disc_rx_fit(p) == 0u ||
		    !air_softmodem_rx_open(&s_sm, p, RT4D_DISC_RATE_HZ, RT4D_DISC_COUNTS_PER_KHZ, 0u, sm_out, NULL)) {
			return false;
		}
		hal_baseband_t tap;

		rt4d_disc_fill_tap(&tap);
		tap.rx_start = NULL;	// (path stage has no hp/eq; fill_tap clears callbacks)
		if (!air_softmodem_rx_path(&s_sm, &tap)) {
			return false;
		}
	}
#else
	bool sample = false;
#endif
	s.sample_mode = sample;
	s.mode2400 = p->sym_rate == 2400u;
	s.suppress_audio = !profile_uses_pcm_capture(p);
#if RT4D_P25_PAIRED_DIAG
	// The D109 source runs only with the microphone stream disabled.
	s.suppress_audio = true;
#endif
	rt4d_audio_hal_set_mode(s.mode2400);
	s.cb = cb;
	s.ctx = ctx;
	s.rx_have_next = false;
	txq_reset();
	rt4d_baseband_sample_flush();
	if (rt4d_sim_hf_quiet(hal_millis())) {
		// On-chip receive simulation: AT32 parser/VFO/P25/NXDN/audio paths run on synthetic frames; keep the
		// real HF6853 powered down and off the shared BK4819 bus while the simulator supplies frames.
		rt4d_audio_set(true);
		s.open = true;
		return true;
	}
#if CONFIG_RT4D_VFO_DUAL12
	// The confirmed P25/NXDN handoff already enabled this exact D106
	// stream. Repeating B5/BE risks losing the queued start of the call.
	if (s.cal_native) {
		bool match = s.cal_native == (s.suppress_audio ? 2u : 1u);
		s.cal_native = 0u;
		if (match && s.cal_stream_active && !sample && s.cal_mode2400 == s.mode2400 &&
		    rt4d_baseband_hw_ready()) {
			s.cal_stream_active = false;
			rt4d_audio_set(true);
			s.open = true;
			return true;
		}
		rt4d_air_calibration_stop();
	}
#endif
	// An NXDN lock already has the matching calibration stream. A cold
	// restart here would flush records queued behind the confirming sync.
	bool reuse = false;
#if RT4D_NXDN_VFO_HISTORY
	if (s.cal_stream_active && !sample && s.suppress_audio && s.cal_mode2400 == s.mode2400) {
		reuse = !rt4d_baseband_ensure_init();
	} else
#endif
	{
		rt4d_baseband_init();
	}
	rt4d_audio_set(true);
	if (!reuse) {
		hal_delay_ms(60);	// baseband boot after PB1 release
		if (!hf_init(s.mode2400)) {
			return false;
		}
	}
	uint8_t rx_mode = s.sample_mode ? 0x02u : (s.mode2400 ? 0x01u : 0x00u);
	if (!enable_rx(rx_mode, s.suppress_audio) || !hf_be(true)) {
		// A failed or lost acknowledgement can leave RX enabled. Retire
		// the partial modem stream before an idle retry tries to arm it.
		s.cal_stream_active = false;
		stop_rx_stream();
		return false;
	}
#if RT4D_NXDN_VFO_HISTORY
	if (reuse) {
		s.cal_stream_active = false;
	}
#endif
	s.open = true;
	return true;
}

static void stop_rx_stream(void)
{
#if !defined(RT4D_HOST_TEST)
	if (!rt4d_sim_hf_quiet(hal_millis()) && rt4d_baseband_hw_ready())
#else
	if (!rt4d_sim_hf_quiet(hal_millis()))
#endif
	{
		uint8_t off[3] = { 6u, 0u, 0u };
		(void)send_b5(off, 3u, 30u);
		(void)hf_be(false);
	}
	// Drop queued and in-flight symbols after the last stop reply. The
	// live calibration-to-NXDN handoff does not stop the stream.
	rt4d_baseband_rx_flush();
}

static void close_air(void)
{
	if (!s.open) {
		return;
	}
	// Close may race the deferred abort tick. Drop modem symbols before
	// another owner opens the FIFO, without rearming a retiring receiver.
	cancel_tx(s.tx_running, false);
	stop_rx_stream();
	s.open = false;
	s.cb = NULL;
	s.ctx = NULL;
	s.rx_have_next = false;
	rt4d_baseband_sample_flush();
	rt4d_audio_set(false);
}

static void rx_restart(void)
{
#if RT4D_P25_D106_RX
	rt4d_audio_hal_set_mode(s.mode2400);
#endif
	s.rx_have_next = false;
	rt4d_baseband_rx_flush();	// queued records belong to the old frequency
#if CONFIG_P25_PHASE2
	if (s.sample_mode) {
		rt4d_baseband_sample_flush();
		air_softmodem_rx_reset(&s_sm);
	}
#endif
}

// Strong hook called by baseband on a valid module boot/reboot notification: discard RX timing base and
// soft-modem state so the next block starts with one discontinuity instead of continuing a stale timeline.
void rt4d_air_on_baseband_boot(void)
{
	// Boot can arrive inside a command callback. Defer teardown to service.
	if (s.tx_running || s.tx_count) s.tx_rebooted = true;
	else if (s.open) s.lost = true; // no TX callback will retire an RX-only stream
	// Native open can only reuse an acknowledged, active stream.
	s.cal_stream_active = false;
#if CONFIG_RT4D_VFO_DUAL12
	s.cal_samples = false;
#endif
	s.rx_have_next = false;
#if CONFIG_P25_PHASE2
	if (s.sample_mode) {
		air_softmodem_rx_reset(&s_sm);
	}
#endif
}

// Standalone calibration RX stream for VFO auto-detect (not an air session: s.open stays false, so
// rt4d_air_service only drains baseband frames and the VFO service consumes the 5F5F symbol records).
static bool standalone_start(uint8_t rx_mode, bool suppress_audio)
{
	bool mode2400 = rx_mode == 1u;
	bool samples = rx_mode == 2u;
#if CONFIG_DSTAR_D107
	if (rt4d_d107_owned() || (samples && (s.open || s.cal_stream_active))) return false;
#endif
#if CONFIG_RT4D_VFO_DUAL12
	if (s.open) return false;
	rt4d_air_calibration_stop();
	rt4d_baseband_sample_flush();
#endif
	// A fresh acquisition must not lock to the previous frequency's queue.
	// Same-frequency NXDN handoff reuses calibration in open_air instead.
	rt4d_baseband_rx_flush();
	if (rt4d_sim_hf_quiet(hal_millis())) {
		// Simulator: the synthetic frames feed the parser directly, so leave PB1 low and the HF6853 off the
		// BK4819 bus instead of powering the module just to keep a quiet link.
		rt4d_audio_hal_set_mode(mode2400);
		rt4d_rx_audio();
		return true;
	}
	bool booted = rt4d_baseband_ensure_init();
	rt4d_audio_set(true);	// recovered D1 06/D1 08 calibration ownership (PF8 low, PB10 DIG-AFIN)
	if (booted) {
		hal_delay_ms(60);	// conditional first-boot settle; ensure_init must be called once
	}
	for (uint8_t attempt = 0; attempt < 3u; attempt++) {
		if (samples ? !hf_init_once(false) : !hf_init(mode2400)) {
			hal_delay_ms(50);
			continue;
		}
		// Recovered standalone calibration stream: 3-byte B5 opt6 keeps D1 08 enabled alongside D1 06
		// (historical comparator 121 D106 / 363 D108); real air sessions choose their own form.
		// D1 07 + D1 08 exceed 115200 baud. Use the existing capture-off form.
		if (enable_rx(rx_mode, suppress_audio) && hf_be(true)) {
#if CONFIG_RT4D_VFO_DUAL12
			s.cal_samples = samples;
#endif
			// PCM FIFO queries send B5 option 5 again. Discard a previous
			// slow NXDN rate before the first M17 playback query.
			rt4d_audio_hal_set_mode(mode2400);
			s.cal_mode2400 = mode2400;
			s.cal_stream_active = true;
			return true;
		}
#if CONFIG_RT4D_VFO_DUAL12
		if (samples) {
			stop_rx_stream();
			rt4d_baseband_sample_flush();
			return false;
		}
#endif
		hal_delay_ms(50);
	}
	return false;
}

bool rt4d_air_calibration_start(bool mode2400)
{
	return standalone_start(mode2400 ? 1u : 0u, false);
}

#if CONFIG_M17_VFO_RX
bool rt4d_air_m17_start(void)
{
	// M17 derives the PCM cadence from received D106 records. Its decoder
	// ignores microphone audio, so keep D108 off while playout uses the link.
	return standalone_start(0u, true);
}
#endif

#if CONFIG_DSTAR_D107
bool rt4d_air_dstar_start(void)
{
	if (!standalone_start(2u, true)) return false;
	return rt4d_d107_claim();
}
#endif

#if CONFIG_RT4D_VFO_DUAL12
bool rt4d_air_calibration_samples_start(void)
{
	return standalone_start(2u, true);
}

bool rt4d_air_calibration_dibits(void)
{
	return s.cal_stream_active && !s.cal_samples && !s.cal_mode2400 && !s.open;
}

bool rt4d_air_calibration_native(bool slow, bool dmr, bool nxdn, bool p25)
{
	if (!s.cal_stream_active || !s.cal_samples || s.open) return false;
	// A normal extended ACK is required before transferring ownership.
	if (!send_b5_opt(6u, 0u, 0u, true)) {
		// The modem may have stopped while the ACK was lost. Retire
		// our old stream before Auto attempts to reacquire D107.
		rt4d_air_calibration_stop();
		return false;
	}
	s.cal_stream_active = s.cal_samples = false;
	bool calibration_stopped = hf_be(false);
	rt4d_baseband_rx_flush();
	rt4d_baseband_sample_flush();
	// Require the old stream to stop before entering any native mode.
	// The controller rearms D107 after a failed handoff.
	if (!calibration_stopped || dmr) return calibration_stopped;
	if (!send_b5_opt(5u, slow, 0u, false) || !enable_rx(slow, nxdn) || !hf_be(true)) {
		stop_rx_stream();
		return false;
	}
	s.cal_native = nxdn ? 2u : p25 && !slow ? 1u : 0u;
	rt4d_audio_hal_set_mode(slow);
	s.cal_mode2400 = slow;
	s.cal_stream_active = true;
	return true;
}
#endif

void rt4d_air_calibration_stop(void)
{
#if CONFIG_RT4D_VFO_DUAL12
	s.cal_samples = false;
	s.cal_native = 0u;
#endif
#if CONFIG_DSTAR_D107
	if (rt4d_d107_owned()) rt4d_baseband_sample_flush();
#endif
	// No calibration stream was opened: send nothing. Clean direct DMR entry must not emit an unrelated
	// B5 opt-6/BE prelude (on the pinned .24 emulator BE off returns status 1, and the prelude is not part
	// of stock DMR mode entry).
	if (!s.cal_stream_active) {
		return;
	}
	s.cal_stream_active = false;
	stop_rx_stream();
}

bool rt4d_air_calibration_audio_capture(bool on)
{
#if CONFIG_DSTAR_D107
	if (rt4d_d107_owned()) return false;
#endif
#if CONFIG_RT4D_VFO_DUAL12
	// D107 already suppresses audio. Rewriting RX with cal_mode2400
	// would change its wire format to native D106 without transferring ownership.
	if (s.cal_samples) return !on;
#endif
	if (rt4d_sim_hf_quiet(hal_millis())) {
		return true;	// simulator injects frames directly; no D1 08 link to switch
	}
	if (!s.cal_stream_active || !rt4d_baseband_hw_ready()) {
		return false;
	}
	return enable_rx(s.cal_mode2400, !on);
}

// One timing policy for hard symbol chunks and soft discriminator blocks.
// First block after open/reset/retune is a discontinuity; a late/early block
// outside the jitter window rebases to now - duration and flags a discontinuity
// once; the next contiguous block recovers on the rebased timeline. Unsigned
// clock wrap is handled by the signed difference (late) under the 31-bit window.
static uint32_t rx_timing_next(uint32_t now, bool *discontinuity)
{
	int32_t late = (int32_t)(now - s.rx_next_us);
	bool gap = !s.rx_have_next || late >= (int32_t)(2u * RX_RECORD_US) || late < -(int32_t)RX_RECORD_US;
	uint32_t t = gap ? now - RX_RECORD_US : s.rx_next_us;

	s.rx_next_us = t + RX_RECORD_US;
	s.rx_have_next = true;
	*discontinuity = gap;
	return t;
}

// Timestamp the oldest queued D106 record first so a full queue does not look like a timing gap.
static uint32_t record_end_us(void)
{
	return now_us() - rt4d_baseband_rx_pending() * RX_RECORD_US;
}

static void rx_record(const uint8_t *frame, uint32_t now, bool live)
{
	if (!s.open) {
		return;
	}
#if RT4D_P25_D106_RX
	if (live && !s.mode2400 && !s.suppress_audio && !s.tx_running)
		rt4d_audio_hal_p25_record();
#endif
	s_rx_frames++;
	uint16_t nsyms = s.mode2400 ? 72u : 144u;
	bool disc = false;
	uint32_t t = rx_timing_next(now, &disc);
	air_chunk_t c = { .t_us = t, .nsyms = nsyms, .sync_at = -1,
			  .flags = disc ? AIR_CHUNK_GAP : 0u, .hard = frame };
	if (live && s_rx_tap != NULL) {
		s_rx_tap(frame, nsyms, s_rx_tap_ctx);
	}
	air_event(AIR_EV_RX, t, 0u, &c);
}

#if CONFIG_P25_PHASE2
// Feed one 30 ms D1 07 block through the soft modem; t is the block's first sample time
static void rx_sample_block(const uint8_t frame[RT4D_D107_BYTES], uint32_t t)
{
	for (uint16_t off = 0u; off < RT4D_D107_SAMPLES; off = (uint16_t)(off + SM_CHUNK_SAMPLES)) {
		uint16_t n = (uint16_t)(RT4D_D107_SAMPLES - off < SM_CHUNK_SAMPLES ? RT4D_D107_SAMPLES - off
										: SM_CHUNK_SAMPLES);
		rt4d_d107_unpack_range(frame, off, n, s_sm_buf);
		air_softmodem_rx(&s_sm, s_sm_buf, n, t + (uint32_t)(((uint64_t)off * 1000000u) / RT4D_D107_RATE_HZ));
	}
}
#endif

#if RT4D_NXDN_VFO_HISTORY
void rt4d_air_nxdn_history(const uint8_t *data, uint8_t bytes, bool mode2400)
{
	uint8_t stride = mode2400 ? RT4D_TAP_BYTES / 2u : RT4D_TAP_BYTES;
	if (data == NULL || !s.open || s.rx_have_next || s.sample_mode ||
	    !s.suppress_audio || s.mode2400 != mode2400 || bytes % stride != 0u) {
		return;
	}
	// These 30 ms records precede the next live record. Rebase at the
	// session clock and never present the same symbols to the detector twice.
	uint32_t now = record_end_us();
	while (bytes != 0u) {
		rx_record(data, now - (bytes / stride - 1u) * RX_RECORD_US, false);
		bytes -= stride;
		data += stride;
	}
}
#endif

__attribute__((noinline)) void rt4d_air_service(void)
{
	rt4d_baseband_poll();
#if CONFIG_P25_PHASE2
	p2_tx_service();
#endif
	if (!s.open || (s.lost && !s.tx_abort_pending && !s.tx_rebooted && !s.tx_running)) {
		return;
	}
#if CONFIG_P25_PHASE2
	if (s.sample_mode) {
		uint8_t frame[RT4D_D107_BYTES];

		while (rt4d_baseband_sample_pop(frame)) {
			uint32_t now = now_us();
			bool disc = false;
			uint32_t t = rx_timing_next(now, &disc);

			s_rx_frames++;
			if (disc) {
				// Same timing discontinuity policy as the hard path: reset the soft
				// modem once and continue from the rebased block on the next chunk.
				air_softmodem_rx_reset(&s_sm);
			}
			rx_sample_block(frame, t);
		}
	} else
#endif
	{
		uint8_t frame[RT4D_TAP_BYTES];
		rt4d_d106_result_t rec;
		while ((rec = rt4d_baseband_rx_pop(frame)) != RT4D_D106_EMPTY) {
			if (rec == RT4D_D106_GAP) s.rx_have_next = false;
			rx_record(frame, record_end_us(), true);
		}
	}
	if (s.tx_rebooted) goto failed;
	if (s.tx_abort_pending) {
		tx_abort_cleanup(s.tx_running);
		air_event(AIR_EV_TX_DONE, now_us(), s.lost, NULL);
		return;
	}
	if (!s.tx_running) {
		// A missing hard-symbol record is a transport gap, independent of RF
		// carrier. Notify once so a UART stall cannot leave the framer locked.
		if (!s.sample_mode && s.rx_have_next && !s.tx_count &&
		    (int32_t)(now_us() - s.rx_next_us) >= 250000) {
			static const air_chunk_t gap = {.flags = AIR_CHUNK_GAP};
			s.rx_have_next = false;
			air_event(AIR_EV_RX, s.rx_next_us, 0u, &gap);
		}
		return;
	}
	if (s.tx_started_pending) {
		s.tx_started_pending = false;
		air_event(AIR_EV_TX_STARTED, now_us(), 0u, NULL);
	}
	// A callback can refill the queue. Bound one service to a FIFO fill.
	for (uint8_t i = 0; ; ++i) {
		while (s.tx_space_due > 0u) {
			s.tx_space_due--;
			air_event(AIR_EV_TX_SPACE, now_us(), 0u, NULL);
		}
		if (!s.tx_count || i == TX_DEPTH) break;
		if (s.tx_free < TX_CHUNK_BYTES) {
			if (!tx_fifo_query()) goto failed;
			if (s.tx_free < TX_CHUNK_BYTES) break;
		}
		// No retry of a possibly accepted upload after a lost ACK.
		if (!txq_send_one()) goto failed;
		s.tx_idle_ms = s.tx_progress_ms = hal_millis();
	}
	// Stop an abandoned producer as well as a blocked FIFO or drain.
	if (hal_millis() - s.tx_progress_ms >= 1000u) goto failed;
	if (s.tx_ending && !s.tx_count) {
		if (!tx_fifo_query()) goto failed;
		uint32_t now = hal_millis();
		if (s.tx_free != 127u) {
			s.tx_idle_ms = now;
		} else if (now - s.tx_idle_ms >= 30u) {
			if (!tx_close_radio()) goto failed;
			air_event(AIR_EV_TX_DONE, now_us(), 0u, NULL);
		}
	}
	return;
failed:
	tx_abort_cleanup(true);
	air_event(AIR_EV_TX_DONE, now_us(), 1u, NULL);
}

const hal_air_t rt4d_air = {
	.fit = fit,
	.open = open_air,
	.close = close_air,
	.rx_restart = rx_restart,
	.tx_begin = tx_begin,
	.tx_queue = txq_push,
	.tx_space = tx_space,
	.tx_end = tx_end,
	.tx_abort = tx_abort,
	.now_us = now_us,
	.slot_clock = NULL,
	.slot_slew = NULL,
	.rx_load = NULL,
	.rx_counts = NULL,
	.tx_chunk_syms = TX_CHUNK_SYMS,
	.tx_queue_depth = TX_DEPTH,
	.tx_lead_ms = 20u,
	.time_accuracy_us = 2000u,
};
#endif

#if RT4D_RX_WITNESS
uint8_t rt4d_air_rx_witness(void)
{
	return s.open ? 1u | (s.mode2400 << 1) | (s.suppress_audio << 2) | (s.sample_mode << 3) : 0;
}
#endif
