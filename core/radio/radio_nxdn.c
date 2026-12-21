// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// NXDN conventional on a channel, the radio core's side (radio_nxdn.h)
#include "config.h"
#if CONFIG_NXDN	// the whole file
#include <stddef.h>
#include <string.h>
#include "board.h"
#include "hal_time.h"
#include "radio/radio_nxdn.h"
#include "radio/radio_bands.h"
#include "nxdn/nxdn_engine.h"
#include "nxdn/nxdn_codeplug.h"
#include "codeplug/codeplug_modes.h"
#include "codeplug/codeplug_records.h"
#include "codeplug/codeplug_tag.h"
#include "dmr/ambe/ambeVoice.h"
#include "radio/voice_play.h"
#include "dmr/call/dmr_call.h"
#if CONFIG_P25 && !defined(HAL_VOCODER_LEND_BYTES)
#include "radio/radio_p25.h"
#endif

// The 72-bit voice frame NXDN carries is the one the DMR side's voice path takes and gives (nxdn.md 5): the
// standard's second FEC test frame (7.2.1) is the DMR side's AMBE+2 silence frame
_Static_assert(NXDN_EHR_BYTES == DMR_AMBE_FRAME_BYTES, "one voice frame size");

#if CONFIG_P25 && !defined(HAL_VOCODER_LEND_BYTES)
// P25's memory is idle while NXDN runs (one air mode at a time): no copy of our own
#define NXDN_MEM_SHARED	1
#else
#define NXDN_MEM_SHARED	0
static nxdn_engine_t own_mem;
#endif

static const radio_nxdn_settings_t defaults = {
	.rate9600 = true, .rx_ran = NXDN_RAN_ANY, .tx_ran = 1, .rx_gid = 0, .unit_id = 1, .unit_call = false,
	.tx_dst = 1, .emergency = false,
};
static radio_nxdn_settings_t set;
static nxdn_engine_t *eng;		// while running
static radio_nxdn_stats_t stats;
static nxdn_call_stats_t call_base;	// the call layer's counters already counted (they restart with the engine)
static air_session_stats_t air_base;
static uint32_t rx_calls_base, tx_calls_base, filler_base, rejects_base;
// Opening the decoder only reserves it. Publish speaker activity after the
// first voice word reaches the sink, including calls acquired mid-stream.
enum { RX_CLOSED, RX_OPEN, RX_PLAYING };
static volatile uint8_t rx_voice_state;
static volatile bool modem_recording;	// set by the radio task, read by the provider's
static volatile bool tx_voice_ready;	// ... the encoder/source is started for this transmission

void radio_nxdn_init(void)
{
	set = defaults;
	eng = NULL;
	rx_voice_state = RX_CLOSED;
	modem_recording = false;
	tx_voice_ready = false;
}

void radio_nxdn_settings(radio_nxdn_settings_t *out)
{
	*out = set;
}

void radio_nxdn_set_settings(const radio_nxdn_settings_t *s)
{
	set = *s;
	if (set.rx_ran > RADIO_NXDN_RAN_MAX)
		set.rx_ran = NXDN_RAN_ANY;
	if (set.tx_ran > RADIO_NXDN_RAN_MAX)
		set.tx_ran = 1;
	if (set.unit_id == 0 || set.unit_id > RADIO_NXDN_UNIT_MAX)
		set.unit_id = defaults.unit_id;
}

uint32_t radio_nxdn_fit(bool rate9600)
{
	return board.air != NULL ? nxdn_engine_fit(board.air, rate9600) : 0;
}

bool radio_nxdn_fits(void)
{
	return ((radio_nxdn_fit(false) | radio_nxdn_fit(true)) & (AIR_FIT_RX | AIR_FIT_TX)) != 0;
}

bool radio_nxdn_take(channel_t *ch)
{
	if (ch->kind != CODEPLUG_KIND_NXDN || !radio_nxdn_fits() || radio_listen_band(ch->rx_hz))
		return false;
	ch->mode = RADIO_MODE_NXDN;
	ch->bw = RADIO_BW_12K5;
	return true;
}

bool radio_nxdn_receives(const channel_t *ch, uint16_t number)
{
	uint32_t slow = radio_nxdn_fit(false) & AIR_FIT_RX, fast = radio_nxdn_fit(true) & AIR_FIT_RX;
	nxdn_conv_cfg_t cc;

	if (slow == fast)
		return slow != 0;	// the rate doesn't matter: no channel record to read
	return (number != 0 && nxdn_conv_load(number, ch, &cc) ? cc.conv.rate9600 : set.rate9600) ? fast != 0 : slow != 0;
}

// The engine's configuration for channel ch at number (0: the VFO): the one place NXDN parameters come from. A live
// stored NXDN channel's tag and record give them (docs/spec/nxdn-codeplug.md 2), else the settings
static void params(const channel_t *ch, uint16_t number, nxdn_engine_cfg_t *c)
{
	nxdn_conv_cfg_t cc;

	memset(c, 0, sizeof(*c));
	c->silence = dmr_ambe_silence;
	c->system = CODEPLUG_SYSTEM_NONE;
	if (number != 0 && nxdn_conv_load(number, ch, &cc)) {
		// Selective: the channel's group, all and unit calls to us; a channel that calls a unit or all keeps the
		// last two
		c->rate9600 = cc.conv.rate9600;
		c->rx_ran = cc.conv.rx_ran;
		c->tx_ran = cc.conv.tx_ran;
		if (cc.conv.squelch == NXDN_SQUELCH_SELECTIVE)
			c->rx_gid = cc.target_unit ? (uint16_t)NXDN_ID_ALL : cc.target;
		c->unit_id = cc.unit_id;
		c->tx_call_type = cc.target_unit ? NXDN_CALL_INDIVIDUAL : NXDN_CALL_GROUP;
		c->tx_dst = cc.target;
		c->tx_cipher = cc.tx_cipher;
		c->tx_key_id = cc.tx_key_id;
		if (ch->system != CODEPLUG_SYSTEM_NONE || c->tx_cipher != NXDN_CIPHER_NONE) {
			uint16_t own_id;

			c->system = ch->system;
			c->tx_inhibit = !nxdn_system_load(ch->system, &own_id);
			if (own_id && (ch->dmr_id == 0 || ch->dmr_id > NXDN_CP_UNIT_MAX))
				c->unit_id = own_id;
		}
		return;
	}
	c->rate9600 = set.rate9600;
	c->rx_ran = set.rx_ran;
	c->tx_ran = set.tx_ran;
	c->rx_gid = set.rx_gid;
	c->unit_id = set.unit_id;
	c->tx_call_type = set.unit_call ? NXDN_CALL_INDIVIDUAL : NXDN_CALL_GROUP;
	c->tx_dst = set.tx_dst;
	c->emergency = set.emergency;
}

// ── Voice: the DMR side's voice path, played on receive by voice_play.h and its source on transmit. The hooks run in
// the provider's task, which is the only one feeding that path while NXDN runs (the DMR stack is stopped); the
// audio stream is started and stopped by the radio task (begin, end) ──
// On transmit the modem's encoder or the MCU's source gives the frames (voice_tx), started with the transmission and
// ended once it is off the air (tx_clear) or at session close (radio_nxdn_end). v_tx stays closed while the engine
// primes the header so it never pulls a stale frame from a previous over before the new source is started.

bool radio_nxdn_modem_voice(void)
{
	return voice_play_modem();
}

static void v_start(const nxdn_call_t *c, void *ctx)
{
	(void)c;
	(void)ctx;
	rx_voice_state = voice_play_begin() ? RX_OPEN : RX_CLOSED;
	if (rx_voice_state == RX_CLOSED)
		stats.modem_refused++;
}

static void v_voice(const uint8_t ehr[NXDN_EHR_BYTES], void *ctx)
{
	(void)ctx;
	if (rx_voice_state == RX_CLOSED)
		return;
	if (voice_play_frame(ehr)) {
		stats.modem_frames++;
	} else if (voice_play_modem()) {
		// A failed modem download ends this playback once. The next
		// admitted call must reopen the route. Never retry stale words.
		rx_voice_state = RX_CLOSED;
		stats.modem_refused++;
		voice_play_end();
		return;
	}
	// The MCU sink consumes the word synchronously and returns false
	// from voice_play_frame because no modem download was needed.
	rx_voice_state = RX_PLAYING;
}

static void v_end(void *ctx)
{
	(void)ctx;
	rx_voice_state = RX_CLOSED;
	voice_play_end();
}

static bool v_tx(uint8_t ehr[NXDN_EHR_BYTES], void *ctx)
{
	const dmr_voice_source_t *s = ambeVoiceSource();

	(void)ctx;
	if (!tx_voice_ready)
		return false;
	if (radio_nxdn_modem_voice()) {
		if (!modem_recording || !voice_play_rec_frame(ehr))
			return false;
		stats.modem_tx_frames++;
		return true;
	}
	return s->next(ehr, s->ctx);
}

#if CONFIG_NXDN_SCRAMBLER
static uint16_t v_key(uint8_t system, uint8_t cipher, uint8_t id, void *ctx)
{
	(void)ctx;
	return nxdn_system_key(system, cipher, id);
}
#endif

static bool v_aes_key(uint8_t system, uint8_t cipher, uint8_t id, uint8_t key[32], void *ctx)
{
	codeplug_system_t s;
	uint8_t header[CODEPLUG_SYS_HDR];

	(void)ctx;
	if (cipher != NXDN_CIPHER_AES) {
		return false;
	}
	if (board.radio != NULL && board.radio->traffic_key != NULL &&
	    board.radio->traffic_key(cipher, id, key)) {
		return true;
	}
	if (system == CODEPLUG_SYSTEM_NONE) {
		return false;
	}
	if (codeplug_system(system, &s, header, 0) < 0 || s.type != CODEPLUG_SYSTYPE_NXDN) {
		return false;
	}
	return codeplug_traffic_key(system, cipher, id, key, 32) == 32;
}

// A fresh 64-bit VCALL_IV for each AES transmission. The platform has no hardware RNG here: a monotonic transmit
// count and the millisecond clock (with the chip's unique ID where one is readable) are mixed into 64 bits
static bool v_tx_iv(uint8_t iv64[8], void *ctx)
{
	static uint32_t seq;
	hal_chip_t chip;
	uint64_t x = ((uint64_t)hal_millis() << 32) | ++seq;

	(void)ctx;
	memset(&chip, 0, sizeof chip);
	if (board.system != NULL && board.system->chip != NULL)
		board.system->chip(&chip);
	x ^= ((uint64_t)chip.uid[0] << 32) | chip.uid[1];
	x ^= (uint64_t)chip.uid[2] * 0x9E3779B97F4A7C15ull;
	// SplitMix64's finalizer
	x ^= x >> 30;
	x *= 0xBF58476D1CE4E5B9ull;
	x ^= x >> 27;
	x *= 0x94D049BB133111EBull;
	x ^= x >> 31;
	if (x == 0)
		x = 1;
	for (unsigned i = 0; i < 8; i++) {
		iv64[7 - i] = (uint8_t)x;
		x >>= 8;
	}
	return true;
}

static const nxdn_engine_hooks_t voice_hooks = {
	.rx_start = v_start,
	.rx_update = NULL,
	.rx_voice = v_voice,
	.rx_end = v_end,
	.tx_voice = v_tx,
#if CONFIG_NXDN_SCRAMBLER
	.traffic_key = v_key,
#endif
	.aes_key = v_aes_key,
	.tx_iv = v_tx_iv,
};

// The encoder runs from the header on, so the first voice frames are ready when the engine asks
static void voice_tx(bool on)
{
	const dmr_voice_source_t *s = ambeVoiceSource();

	if (radio_nxdn_modem_voice()) {
		if (on) {
			modem_recording = voice_play_rec_begin();
			tx_voice_ready = modem_recording;
			if (!modem_recording)
				stats.modem_refused++;
		} else {
			tx_voice_ready = false;
			if (modem_recording) {
				modem_recording = false;
				voice_play_rec_end();
			}
		}
		return;
	}
	if (on) {
		s->begin(s->ctx);
		tx_voice_ready = true;
	} else {
		tx_voice_ready = false;
		s->end(s->ctx);
	}
}

static nxdn_engine_t *mem_get(void)
{
#if NXDN_MEM_SHARED
	size_t len = 0;
	void *m = radio_p25_idle_mem(&len);

	if (m == NULL || len < sizeof(nxdn_engine_t) || ((uintptr_t)m & 7u) != 0)
		return NULL;
	return m;
#else
	return &own_mem;
#endif
}

bool radio_nxdn_begin(const channel_t *ch, uint16_t number)
{
	nxdn_engine_cfg_t cfg;

	radio_nxdn_end();
	stats.begins++;
	params(ch, number, &cfg);
	eng = mem_get();
	if (eng == NULL || board.air == NULL || nxdn_engine_fit(board.air, cfg.rate9600) == 0) {
		eng = NULL;
		stats.begin_fails++;
		return false;
	}
	voice_play_open();	// before the engine: its first call may come at once
	if (!nxdn_engine_begin(eng, board.air, &cfg, &voice_hooks, NULL)) {
		voice_play_close();
		eng = NULL;
		stats.begin_fails++;
		return false;
	}
	memset(&call_base, 0, sizeof(call_base));
	memset(&air_base, 0, sizeof(air_base));
	rx_calls_base = tx_calls_base = filler_base = rejects_base = 0;
	return true;
}

void radio_nxdn_end(void)
{
	if (eng == NULL)
		return;
	nxdn_engine_end(eng);	// the provider closed: no hook runs after this
	voice_tx(false);	// a transmission the session cut ends its encoder with it
	rx_voice_state = RX_CLOSED;
	voice_play_close();
	eng = NULL;
}

bool radio_nxdn_running(void)
{
	return eng != NULL;
}

void radio_nxdn_retuned(void)
{
	if (eng != NULL)
		nxdn_engine_retuned(eng);
}

void radio_nxdn_apply(const channel_t *ch, uint16_t number)
{
	nxdn_engine_cfg_t cfg;

	if (eng == NULL || nxdn_engine_tx_state(eng) != AIR_TX_IDLE)
		return;
	params(ch, number, &cfg);
	if (cfg.rate9600 != eng->cfg.rate9600) {
		radio_nxdn_begin(ch, number);	// the mode is the session's: a new rate is a new session
		return;
	}
	nxdn_engine_set(eng, &cfg);
}

// The engine's counters into ours; they restart with each engine, so ours add what moved since the last look
static void count(const nxdn_engine_view_t *ev)
{
	const nxdn_call_stats_t *c = &eng->rx.stats;
	const air_session_stats_t *a = &eng->session.stats;

	stats.rx_calls += ev->rx_calls - rx_calls_base;
	stats.tx_calls += ev->tx_calls - tx_calls_base;
	stats.tx_filler += ev->tx_filler - filler_base;
	rx_calls_base = ev->rx_calls;
	tx_calls_base = ev->tx_calls;
	filler_base = ev->tx_filler;
	stats.frames += c->frames - call_base.frames;
	stats.lich_fail += c->lich_fail - call_base.lich_fail;
	stats.sacch_fail += c->sacch_fail - call_base.sacch_fail;
	stats.facch_fail += c->facch_fail - call_base.facch_fail;
	stats.voice += c->voice - call_base.voice;
	stats.voice_held += c->voice_held - call_base.voice_held;
	stats.fec_bits += c->fec_bits - call_base.fec_bits;
	call_base = *c;
	stats.ran_rejects += eng->rx.rx.ran_rejects - rejects_base;
	rejects_base = eng->rx.rx.ran_rejects;
	stats.rx_chunks += a->rx_chunks - air_base.rx_chunks;
	stats.tx_underruns += a->tx_underruns - air_base.tx_underruns;
	stats.tx_syms += a->tx_syms - air_base.tx_syms;
	stats.tx_failed += a->tx_failed - air_base.tx_failed;
	air_base = *a;
}

// The engine's configuration as settings: what the screen, the view and the debug link show
static void cfg_settings(const nxdn_engine_cfg_t *c, radio_nxdn_settings_t *out)
{
	out->rate9600 = c->rate9600;
	out->rx_ran = c->rx_ran;
	out->tx_ran = c->tx_ran;
	out->rx_gid = c->rx_gid;
	out->unit_id = c->unit_id;
	out->unit_call = c->tx_call_type == NXDN_CALL_INDIVIDUAL;
	out->tx_dst = c->tx_dst;
	out->emergency = c->emergency;
}

bool radio_nxdn_in_force(radio_nxdn_settings_t *out)
{
	nxdn_engine_t *e = eng;

	if (e == NULL)
		return false;
	cfg_settings(&e->cfg, out);
	return true;
}

// What the screen shows of the parameters: the RANs, the rate and what PTT calls. Those in force while the engine runs
// (a stored channel's own), else the settings
static void settings_view(radio_nxdn_view_t *n)
{
	radio_nxdn_settings_t s = set;

	if (eng != NULL)
		cfg_settings(&eng->cfg, &s);
	n->rx_ran = s.rx_ran;
	n->tx_ran = s.tx_ran;
	n->talk = s.tx_dst;
	n->fit = (uint16_t)radio_nxdn_fit(s.rate9600);
	if (s.unit_call)
		n->flags |= RADIO_NXDN_TALK_UNIT;
	if (s.rate9600)
		n->flags |= RADIO_NXDN_9600;
}

bool radio_nxdn_poll(radio_nxdn_view_t *v)
{
	nxdn_engine_view_t ev;
	radio_nxdn_view_t n;

	if (eng == NULL) {
		n = *v;		// the last call heard stays
		n.flags = 0;
		n.tx = AIR_TX_IDLE;
	} else {
		nxdn_engine_view(eng, &ev);
		count(&ev);
		memset(&n, 0, sizeof(n));
		n.flags = RADIO_NXDN_ON;
		if (ev.rx_active) {
			n.flags |= RADIO_NXDN_RX;
			uint8_t state = rx_voice_state;
			n.audio_failed = ev.rx_played && state == RX_CLOSED;
			if (ev.rx_played && state == RX_PLAYING)
				n.flags |= RADIO_NXDN_PLAYED;
		}
		if (ev.rx.iv || (ev.rx.have_vcall && ev.rx.vcall.cipher != NXDN_CIPHER_NONE))
			n.flags |= RADIO_NXDN_ENC;
		if (ev.rx.late)
			n.flags |= RADIO_NXDN_LATE;
		if (ev.rx.have_vcall && ev.rx.vcall.call_type == NXDN_CALL_INDIVIDUAL)
			n.flags |= RADIO_NXDN_UNIT;
		n.tx = ev.tx;
		n.ran = ev.rx.ran;
		n.src = ev.rx.have_vcall ? ev.rx.vcall.src : 0;
		n.dst = ev.rx.have_vcall ? ev.rx.vcall.dst : 0;
		n.emergency = ev.rx_active && ev.rx.have_vcall && (ev.rx.vcall.cc_opt & NXDN_CC_EMERGENCY) != 0;
	}
	settings_view(&n);
	bool changed = memcmp(&n, v, sizeof(n)) != 0;
	*v = n;
	return changed;
}

static bool nxdn_no_tx(void)
{
	return eng != NULL && (eng->session.fit & AIR_FIT_TX) == 0;
}

static bool nxdn_tx_prepare(void)
{
	if (eng == NULL || !nxdn_engine_tx_prepare(eng))
		return false;
	voice_tx(true);
	return tx_voice_ready;
}

static bool nxdn_tx_go(void)
{
	return eng != NULL && tx_voice_ready && nxdn_engine_tx_go(eng);
}

// The engine fills the frame on air with silence and asks for no more voice. The modem's encoder ends at tx_clear,
// with the transmitter off: ending it may restore codec outputs that share the modulator with the samples still
// queued (on one radio that corrupted the last two frames before the release at 9600 bit/s)
static void nxdn_tx_stop(void)
{
	if (eng != NULL) {
		if (!radio_nxdn_modem_voice())
			voice_tx(false);
		nxdn_engine_tx_stop(eng);
	}
}

static void nxdn_tx_abort(void)
{
	if (eng != NULL) {
		voice_tx(false);
		nxdn_engine_tx_abort(eng);
	}
}

static uint8_t nxdn_tx_state(void)
{
	return eng != NULL ? (uint8_t)nxdn_engine_tx_state(eng) : (uint8_t)AIR_TX_IDLE;
}

static void nxdn_tx_clear(void)
{
	if (eng != NULL) {
		voice_tx(false);
		nxdn_engine_tx_clear(eng);
	}
}

static bool nxdn_tx_failed(void)
{
	return eng != NULL && nxdn_engine_tx_failed(eng);
}

static bool nxdn_air_rx_begin(const channel_t *ch, uint16_t number, uint32_t own_id)
{
	(void)own_id;
	return radio_nxdn_begin(ch, number);
}

static void nxdn_air_rx_end(void)
{
	radio_nxdn_end();
}

static bool nxdn_air_rx_poll(void *view)
{
	return view != NULL && radio_nxdn_poll((radio_nxdn_view_t *)view);
}

static void nxdn_air_rx_apply(const channel_t *ch, uint16_t number, uint32_t own_id)
{
	(void)own_id;
	radio_nxdn_apply(ch, number);
}

static uint8_t nxdn_air_rx_state(const void *view)
{
	if (view == NULL) {
		return 0u;
	}
	const radio_nxdn_view_t *v = view;
	uint8_t s = 0u;

	if ((v->flags & RADIO_NXDN_RX) != 0u) {
		s |= RADIO_AIR_RX_ACTIVE;
	}
	if ((v->flags & RADIO_NXDN_PLAYED) != 0u) {
		s |= RADIO_AIR_RX_PLAYED;
	}
	if ((s & (RADIO_AIR_RX_ACTIVE | RADIO_AIR_RX_PLAYED)) == RADIO_AIR_RX_ACTIVE &&
	    (v->flags & RADIO_NXDN_ENC) == 0u && v->src == 0u) {
		s |= RADIO_AIR_RX_PENDING;
	}
	return s;
}

static bool nxdn_air_rx_speaker(uint8_t aux)
{
	(void)aux;
	return radio_nxdn_modem_voice();
}

const radio_air_ops_t radio_nxdn_air = {
	radio_nxdn_running, nxdn_no_tx, nxdn_tx_prepare, nxdn_tx_go, nxdn_tx_stop, nxdn_tx_abort, nxdn_tx_state,
	nxdn_tx_clear, nxdn_tx_failed,
	nxdn_air_rx_begin, nxdn_air_rx_end, nxdn_air_rx_poll, nxdn_air_rx_apply, nxdn_air_rx_state, nxdn_air_rx_speaker,
};

void radio_nxdn_stats(radio_nxdn_stats_t *out)
{
	*out = stats;
}

void radio_nxdn_reset_stats(void)
{
	memset(&stats, 0, sizeof(stats));
}

#if RT4D_RX_ADMISSION_WITNESS
void radio_nxdn_rx_admission_witness(uint32_t out[10])
{
	out[0] = stats.rx_chunks;
	out[1] = stats.frames;
	out[2] = stats.rx_calls;
	out[3] = stats.voice;
	out[4] = stats.modem_frames;
	out[5] = stats.lich_fail;
	out[6] = stats.sacch_fail;
	out[7] = stats.facch_fail;
	out[8] = stats.ran_rejects;
	out[9] = stats.modem_refused;
}
#endif

#endif	// CONFIG_NXDN
