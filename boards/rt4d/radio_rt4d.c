// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// The MCU controls the BK4819 in FM. The HF6853 owns the RF bus and voice path in stock DMR.
#include <stddef.h>
#include <string.h>
#include "rt4d.h"
#include "rt4d_status.h"
#if RT4D_FIELD_YSF_TX
#include "ysf_ptt_owner.h"
// Only a separately approved board adapter can provide this binding.
__attribute__((weak)) const rt4d_ysf_ptt_ops *rt4d_ysf_board_binding(void)
{
	return NULL;
}
static rt4d_ysf_ptt_owner ysf_ptt;
static int8_t ysf_ptt_status;
static bool ysf_ptt_restore_rx;
#endif
#include "rt4d_math.h"
#include "rf_rt4d.h"
#include "pins.h"
#include "platform.h"
#include "hal_time.h"
#include "hal_watchdog.h"
#include "hal_radio.h"
#include "baseband_rt4d.h"
#include "dmr_rt4d.h"
#include "rt4d_sms.h"
#include "rt4d_sms_bridge.h"
#include "rt4d_tlv.h"
#include "dmr_diag.h"
#include "dmr_rx_route.h"
#include "vfo_auto.h"
#include "vfo_route.h"
#include "rt4d_codeplug.h"
#include "host_link.h"
#if RT4D_LOCAL_PTT
#if !defined(RT4D_PCM_RX_ONLY) || !defined(RT4D_K1_UPDATE)
#error "Local PTT needs the restricted K1 diagnostic profile"
#endif
#endif
#if RT4D_LOCAL_PTT || defined(RT4D_K1_MAINTENANCE_ONLY)
#include "local_ptt.h"
#endif
#include "audio_hal.h"
#include "sim_rt4d.h"
#include "p25p2_diag.h"
#include "voice_overlay.h"
#include "storage/storage.h"
#include "settings/settings.h"
#include "codeplug/codeplug.h"
#include "mode/mode_profile.h"
#include "ui/ui_svc.h"
#include "config.h"
#if CONFIG_MODE_PACK
#include "mode_control.h"
#include "dstar_pack_data.h"
#if YSF_MODEM_SINK
#include "ysf_pack_data.h"
#include "ysf_hf6853_sink.h"
#endif
#if defined(RT4D_M17_LEAN) && RT4D_M17_LEAN
#include "m17_clock.h"
// Real radio-task M17 receive binding in this isolated reduced-profile build.
// The service state lives beside (not inside) mode_ctl so mode_ctl can still
// be borrowed as the decoder's third arena segment while M17 is active.
static radio2_m17_service_t m17_svc;
#include "m17/m17_rx_voice_mem.h"
#endif
#endif
#include "radio/radio.h"
#if CONFIG_AIR
#if CONFIG_RT4D_VFO_DUAL12 || RT4D_FIELD_P25_RX
#include "p25/p25Voice.h"
#endif
#include "air_rt4d.h"
#if RT4D_MIXED_CHANNEL_RX
#include "hf_voice.h"
#endif
#endif
#include "rf/bk4819/bk4819.h"
#if defined(RT4D_DIAG)
#include <stdio.h>
#endif

#if CONFIG_AIR && (CONFIG_P25 || CONFIG_NXDN)
static void vfo_air_tap(const uint8_t *frame, uint16_t nsyms, void *ctx);
#endif

#define RT4D_K1_HOST_IDLE_MS	5000u	// release PA12 (PTT) after 5 s with no K1 host traffic

static bk4819_t dev;
static bool ready;
static uint32_t rx_hz;
static bool rx_on;
#ifdef RT4D_PCM_RX_ONLY
static uint8_t rx3_route;
#endif
static bool tx_keyed;			// between the board tx() key and tx_off()
static bool core_audio_open;		// the core's last hal_radio_t.audio() request
#if defined(RT4D_K1_UPDATE)
static bool diag_dmr_audio_force;	// diag DMR bench hook: keep the speaker path open for module audio
#endif
#if RT4D_FAST
// Only a completed normal DMR setup can populate these two fields.
static bool park_unavailable;
static uint8_t off_signature;
static uint16_t fm_chip;
static uint32_t ack_rx, ack_tx, ack_id;
#ifdef RT4D_FIELD_NO_VECTORS
// No K1 timing reader in the field build. Keep ownership checks, omit timestamps.
static uint8_t elapsed[24];
#define stamp(i, start) ((void)(start))
#else
static volatile uint8_t elapsed[24];
static void stamp(unsigned i, uint32_t start)
{
 uint32_t t=hal_millis()-start;
 elapsed[i]=t; elapsed[i+1]=t>>8;
}
#endif
// Weak pulls only. Never drive the bus while the modem owns it.
// Test CLK and DAT with CS high, then hold clock high while checking CS.
static uint8_t probe_release(void)
{
 const uint16_t cs=AT32_PIN(8), bus=cs|AT32_PIN(7)|AT32_PIN(9);
 if (!rt4d_rf_hf_owned() || tx_keyed) return 0;
 at32_pin_in(GPIOB,bus,AT32_PULL_UP); hal_delay_us(50);
 uint16_t high=GPIOB->IDT & bus, low=bus;
 if (high==bus) {
  at32_pin_in(GPIOB,bus^cs,AT32_PULL_DOWN); hal_delay_us(50);
  low=GPIOB->IDT & (bus^cs);
  at32_pin_in(GPIOB,bus,AT32_PULL_UP); hal_delay_us(50);
  at32_pin_in(GPIOB,cs,AT32_PULL_DOWN); hal_delay_us(50);
  low |= GPIOB->IDT & cs;
  at32_pin_in(GPIOB,cs,AT32_PULL_UP); hal_delay_us(50);
 }
 at32_pin_in(GPIOB,bus,AT32_PULL_NONE);
 return 0x80 | (high>>7) | (low>>4);
}
#endif
static bool dmr_on;			// the HF6853 has a stock-DMR channel or VFO handoff active
static bool dmr_monitor_on;		// HF6853 acknowledged 0x62 RX call reports (programmed or VFO)
static bool hear_all_audio;
bool rt4d_speaker_muted;
static bool dmr_channel_ok;		// the last programmed channel configured; PTT refuses otherwise
static rt4d_dmr_rx_route_t dmr_rx_route;	// normal VFO-auto stock-DMR RX call/audio route state
// Low-risk packed flags: twelve state booleans share two bytes so the SMS
// consumer bridge pointer below adds no static RAM over the exact-fill image.
static struct {
	unsigned char analog_path : 1;		// stock analog FM path still owns BK4819
	unsigned char pcm_speaker_route : 1;	// hal_audio_t.speaker_pcm route active
	unsigned char dmr_channel_encrypted : 1;	// configured AES-256 policy
	unsigned char dmr_setup_failed : 1;	// last channel setup failed; keep speaker shut
	unsigned char vfo_auto_inited : 1;
	unsigned char vfo_auto_started : 1;
	unsigned char vfo_auto_paused : 1;
	unsigned char vfo_rate_2400 : 1;
	unsigned char mode_ctl_inited : 1;
	unsigned char m17_mem_borrowed : 1;
	unsigned char m17_svc_inited : 1;
	unsigned char vfo_air_auto : 1;
} radio_flags = { .analog_path = 1 };
#define analog_path		radio_flags.analog_path
#define pcm_speaker_route	radio_flags.pcm_speaker_route
#define dmr_channel_encrypted	radio_flags.dmr_channel_encrypted
#define dmr_setup_failed	radio_flags.dmr_setup_failed
#define vfo_auto_inited		radio_flags.vfo_auto_inited
#define vfo_auto_started	radio_flags.vfo_auto_started
#define vfo_auto_paused		radio_flags.vfo_auto_paused
#define vfo_rate_2400		radio_flags.vfo_rate_2400
#define mode_ctl_inited		radio_flags.mode_ctl_inited
#define m17_mem_borrowed	radio_flags.m17_mem_borrowed
#define m17_svc_inited		radio_flags.m17_svc_inited
#define vfo_air_auto		radio_flags.vfo_air_auto

// Normal addressed DMR 0x07 data consumer (radio task only). The existing SMS/TNC bridge
// needs ~284 B of reassembly state; the target image is exact-fill, so allocate it once from
// the existing FreeRTOS heap (static RAM unchanged) only when a valid upload reaches this path.
// Fail closed if allocation fails. The key argument stays NULL: sealed traffic is refused
// without activating decrypt/TX paths; clear text and clear TNC frames route to the existing
// UI event and K1 host link paths. Reset on leave/retry/second-mode entry drops stale data.
void *pvPortMalloc(size_t xWantedSize);
static rt4d_sms_bridge_t *sms_bridge;

static void rt4d_sms_consumer_reset(void)
{
	if (sms_bridge != NULL) {
		rt4d_sms_bridge_init(sms_bridge);
	}
}

static void rt4d_sms_text_event(void *ctx, const uint8_t *text, size_t len)
{
	const rt4d_bb_sms_t *up = ctx;
	ui_event_t ev;
	size_t n;

	if (text == NULL || len == 0u) {
		return;
	}
	memset(&ev, 0, sizeof(ev));
	ev.kind = UI_EV_MESSAGE;
	ev.id = up->has_src ? up->src : up->dest;
	n = len < sizeof(ev.text) - 1u ? len : sizeof(ev.text) - 1u;
	memcpy(ev.text, text, n);
	ev.text[n] = '\0';
	(void)ui_notify(&ev);

	// K1 host path: one compact SMS_TEXT TLV on the existing vendor TLV stream.
	if (!rt4d_host_enabled() || rt4d_baseband_passthrough_active() || rt4d_baseband_sniff_active()) {
		return;
	}
	{
		uint8_t tlv[RT4D_SMS_MAX + RT4D_TLV_OVERHEAD];
		uint16_t tl = (uint16_t)(len > RT4D_SMS_MAX ? RT4D_SMS_MAX : len);
		size_t tn = rt4d_tlv_build_fragment(tlv, sizeof(tlv), RT4D_TLV_SMS_TEXT, 0u, text, tl, tl, 0u, 1u);
		if (tn != 0u) {
			(void)rt4d_host_send_tlv(tlv, tn);
		}
	}
}

static void rt4d_sms_frame_event(void *ctx, const uint8_t *frame, size_t len)
{
	(void)ctx;
	if (frame == NULL || len == 0u || !rt4d_host_enabled() ||
	    rt4d_baseband_passthrough_active() || rt4d_baseband_sniff_active()) {
		return;
	}
	// Complete KISS frame from the existing router -> existing host KISS TNC output.
	rt4d_host_send_frame(frame, len);
}

static const rt4d_sms_bridge_callbacks_t rt4d_sms_callbacks = {
	.text_out = rt4d_sms_text_event,
	.tnc_frame = rt4d_sms_frame_event,
};

__attribute__((noinline)) void rt4d_radio_sms_service(void)
{
	rt4d_bb_sms_t up;
	bool dmr = dmr_on;

#if CONFIG_AIR
	if (rt4d_air_open()) {
		dmr = false;
	}
#endif
	if (!dmr) {
		rt4d_sms_consumer_reset();
		return;
	}
	if (rt4d_baseband_sms_pop(&up)) {
		if (sms_bridge == NULL) {
			sms_bridge = (rt4d_sms_bridge_t *)pvPortMalloc(sizeof(*sms_bridge));
			if (sms_bridge == NULL) {
				return;	// fail closed: upload consumed, nothing emitted
			}
			rt4d_sms_bridge_init(sms_bridge);
		}
		(void)rt4d_sms_bridge_receive(sms_bridge, &up, NULL, 0u, &rt4d_sms_callbacks, &up);
	}
}

#if defined(RT4D_HOST_TEST)
// Host-test seam: set the DMR active flag without executing hardware init/DMR setup.
void rt4d_host_test_set_dmr_on(bool on)
{
	dmr_on = on;
	if (!on) rt4d_baseband_dmr_rx_reset();
}

// Model an addressed programmed channel independently of the setup command sequence.
bool rt4d_host_test_set_monitor_on(bool on)
{
	bool previous = dmr_monitor_on;
	dmr_monitor_on = on;
	return previous;
}

void rt4d_host_test_reset_sms_bridge(void)
{
	sms_bridge = NULL;
	dmr_on = false;
}
#endif

// The HF6853 DAC feeds the speaker while DMR or an air session runs; FM uses the BK4819 analog AF.
static bool audio_route_digital(void)
{
	bool digital = dmr_on || rt4d_dmr_rx_route_digital(&dmr_rx_route);
#if CONFIG_AIR
	digital = digital || rt4d_air_open();
#endif
	return digital;
}

// The HAL routes PCM voice to the speaker (P25/NXDN/beeps): select the digital AF route and open PA2 independently of
// the core's cached FM/DMR speaker output. Turning the route off restores the analog FM path (or keeps the digital
// HF6853 path in DMR/P25/NXDN) and re-applies the core's speaker request instead of leaving PA2 muted.
#if YSF_D107_RX
#include "ysf_queue.h"
static bool ysf_samples;
static bool ysf_audible;
#endif

#if RT4D_K1_AUDIO
// Host freezes one chunk or a contiguous 80 ms prefix of the acknowledged
// playback byte stream. No UART I/O or waits under the shared state lock.
static struct {
	uint32_t ms;
	uint16_t used;
	uint8_t busy, nonce, state, lost;
	uint8_t data[640];
} k1_pcm;

enum { K1_EMPTY, K1_SINGLE, K1_LONG, K1_READY };

uint16_t rt4d_audio_pull(uint8_t *p, uint16_t len)
{
	if (len < 2 || (p[0] == 0x52 ? (len != 2 && (len != 3 || p[2] != 254)) :
						 (p[0] != 0x53 || len != 3 || p[2] >= 32)))
		return 0;
	if (__atomic_test_and_set(&k1_pcm.busy, __ATOMIC_ACQUIRE))
		return 0;
	uint32_t now = hal_millis();
	if (p[0] == 0x52) {
		__atomic_clear(&k1_pcm.lost, __ATOMIC_RELAXED);
		k1_pcm.ms = now;
		k1_pcm.nonce = p[1];
		k1_pcm.used = 0;
		k1_pcm.state = len == 3 ? K1_LONG : K1_SINGLE;
		p[2] = 0;
	}
	uint8_t n = 4;
	p[3] = 255;
	if (p[1] == k1_pcm.nonce && now - k1_pcm.ms < 2000u) {
		uint16_t off = 20u * p[2];
		if (k1_pcm.state == K1_READY && off < k1_pcm.used) {
			uint16_t take = k1_pcm.used - off;
			if (take > 20) take = 20;
			p[3] = k1_pcm.used == sizeof k1_pcm.data ? 254 : k1_pcm.used;
			memcpy(p + 4, &k1_pcm.ms, 4);
			memcpy(p + 8, k1_pcm.data + off, take);
			n = 8 + take;
		} else if (k1_pcm.state == K1_SINGLE || k1_pcm.state == K1_LONG) {
			p[3] = 0;
		}
	}
	__atomic_clear(&k1_pcm.busy, __ATOMIC_RELEASE);
	uint16_t crc = rt4d_ax25_fcs(p, n);
	memcpy(p + n, &crc, 2);
	return n + 2;
}
#endif

static uint8_t rx_volume;	// 0 unset, 1 muted, otherwise percent + 1

#if RT4D_MIXED_CHANNEL_RX
// U505 is independent of the modem input on U504. Select the DAC
// only for admitted media. Never pulse the amp on steady playback.
static void media_dac(bool play)
{
	if (dmr_on || rt4d_sim_active()) return;
	if (tx_keyed) {
		// RX playout must not change the mux selected by the TX owner.
		rt4d_af_mute(true);
		return;
	}
	play = play && rx_volume != 1u;
	if (at32_pin_read(GPIOF, AT32_PIN(8)) != play) {
		rt4d_af_mute(true);
		at32_pin_write(GPIOF, AT32_PIN(8), play);
	}
	rt4d_af_mute(!play);
}
#endif

static void audio_hal_speaker_route(bool on)
{
#if RT4D_K1_AUDIO
	if (!on) __atomic_store_n(&k1_pcm.lost, 1, __ATOMIC_RELAXED);
#endif
	pcm_speaker_route = on;
	if (tx_keyed) {
		rt4d_af_mute(true);
		return;
	}
	rt4d_af_mute(true);
	if (on) {
		rt4d_audio_set(true);
#if RT4D_MIXED_CHANNEL_RX
		if (!rt4d_air_open()) return; // standalone setup can still reset the mux
#endif
#if CONFIG_AIR && (RT4D_FIELD_P25_RX || defined(RT4D_FIELD_NO_VECTORS))
		if (rt4d_air_open() && !dmr_on && !rt4d_sim_active())
			at32_pin_write(GPIOF, AT32_PIN(8), true); // U505 from modem DAC
#endif
#if YSF_D107_RX
		if (ysf_samples) {
			rt4d_af_mute(true);
			return;
		}
#endif
		rt4d_af_mute(false);
		return;
	}
	rt4d_audio_set(audio_route_digital());
	rt4d_af_mute(!core_audio_open);
}

// The radio's rated bands (hardware-rt4d.md)
static bool in_band(uint32_t hz)
{
	return (hz >= 136000000u && hz <= 174000000u) || (hz >= 400000000u && hz <= 480000000u);
}

// The RT-4D's analog front end, as the stock's analog-mode entry writes it. The generic BK4819 power-on table
// carries the filter set and some of these, but not the VCO/PA bias words this board uses (0x1E, 0x1F, 0x26) and
// not its front-end switch word (0x33). Without them the receiver is deaf and the PA stays cold.
static void analog_setup(void)
{
	bk4819_write(&dev, 0x00, 0x8000);
	hal_delay_ms(10);
	static const rfbus_regval_t setup[] = {
		{ 0x00, 0x0000 }, { 0x37, 0x1D0F }, { 0x13, 0x03BE }, { 0x12, 0x037B },
		{ 0x11, 0x027B }, { 0x10, 0x007A }, { 0x14, 0x0019 }, { 0x49, 0x2A38 },
		{ 0x7B, 0x8420 }, { 0x33, 0x0100 }, { 0x34, 0x0000 }, { 0x35, 0x0000 },
		{ 0x1E, 0x4C58 }, { 0x1F, 0xA656 }, { 0x3E, 0xA037 }, { 0x7D, 0xE950 },
		{ 0x26, 0x13A0 },
	};
	for (unsigned i = 0; i < sizeof setup / sizeof setup[0]; i++)
		bk4819_write(&dev, setup[i].reg, setup[i].val);
}

#if defined(RT4D_BB_TRACE)
static void k1_text(const char *s)
{
	for (; *s != 0; s++) {
		at32_uart_put(USART6, (uint8_t)*s);
	}
}
#endif

#if defined(RT4D_BB_PROBE)
static uint32_t probe_at_ms;

static bool bb_ready;

static void probe_once(void)
{
	if (!bb_ready) {
		rt4d_baseband_init();	// lazy: after the UI is up, so a baseband stall cannot block boot
		bb_ready = true;
	}
#if defined(RT4D_BB_TRACE)
	k1_text("#PROBE\r\n");
#endif
	uint8_t f[32];
	uint16_t n = rt4d_dmr_build_simple(f, sizeof(f), 0x25u, 1u);
	if (n != 0u) {
		(void)rt4d_baseband_send(f, n, 100u);
	}
	n = rt4d_dmr_build_key(f, sizeof(f), 0u, 0u);
	if (n != 0u) {
		(void)rt4d_baseband_send(f, n, 100u);
	}
}
#endif

#if CONFIG_DSTAR_D107
#include "dstar_queue.h"
static rt4d_dstar_queue_t ds_queue;
#if RT4D_MIXED_CHANNEL_RX
// Single radio-task call to vfo_auto_handoff only. Never retain a loan.
static dstar_d107_probe *ds_probe;
typedef struct {
	dstar_d107_probe dstar;
	rt4d_fast_window_t fast;
} rt4d_auto_probe_t;
static uint16_t ds_offset;
#endif
#if CONFIG_M17_VFO_RX
static bool m17_manual;
#endif
static bool sample_session(void)
{
#if CONFIG_M17_VFO_RX
	if (m17_manual) return true;
#endif
#if YSF_D107_RX
	return ds_queue.active || ysf_samples;
#else
	return ds_queue.active;
#endif
}
#endif

// PCM audio HAL transport: the HF6853 audio bridge through the baseband link (audio_hal.c).
static bool audio_pop(uint8_t ulaw[RT4D_AUDIO_CAPTURE_LEN])
{
#if CONFIG_DSTAR_D107
	if (ds_queue.active) return rt4d_dstar_clock(&ds_queue, ulaw);
#endif
#if CONFIG_MODE_PACK && defined(RT4D_M17_LEAN) && RT4D_M17_LEAN
	if (m17_svc.active) return rt4d_m17_clock(&m17_svc, ulaw);
#endif
	return rt4d_baseband_audio_pop(ulaw);
}

static bool audio_send(const uint8_t *ulaw, uint8_t len, uint8_t *free_out)
{
#if RT4D_FIELD_P25_RX
 if (tx_keyed || dmr_on || dmr_monitor_on || rx3_route) return false;
#elif defined(RT4D_PCM_RX_ONLY)
 return false;
#endif
 if (rt4d_sim_active()) {
#if RT4D_K1_AUDIO
		__atomic_store_n(&k1_pcm.lost, 1, __ATOMIC_RELAXED);
#endif
		if (free_out != NULL) {
			*free_out = 127u;	// keep the simulated FIFO flowing without touching the quiet HF6853
		}
		(void)ulaw;
		(void)len;
		return true;
	}
	bool ok = rt4d_dmr_audio_send_ex(ulaw, len, free_out);
#if RT4D_MIXED_CHANNEL_RX
	if (pcm_speaker_route && len) media_dac(ok);
#endif
#if RT4D_K1_AUDIO
	if (__atomic_test_and_set(&k1_pcm.busy, __ATOMIC_ACQUIRE)) {
		__atomic_store_n(&k1_pcm.lost, 1, __ATOMIC_RELAXED);
	} else {
		if (k1_pcm.state == K1_SINGLE || k1_pcm.state == K1_LONG) {
			uint32_t now = hal_millis();
			if (!ok || !pcm_speaker_route || tx_keyed || dmr_on || !len ||
			    len > RT4D_AUDIO_OUT_CHUNK || now - k1_pcm.ms >= 2000u ||
			    __atomic_load_n(&k1_pcm.lost, __ATOMIC_RELAXED)) {
				k1_pcm.state = K1_EMPTY;
			} else {
				if (!k1_pcm.used) k1_pcm.ms = now;
				uint16_t take = sizeof k1_pcm.data - k1_pcm.used;
				if (take > len) take = len;
				memcpy(k1_pcm.data + k1_pcm.used, ulaw, take);
				k1_pcm.used += take;
				if (k1_pcm.state == K1_SINGLE || k1_pcm.used == sizeof k1_pcm.data)
					k1_pcm.state = K1_READY;
			}
		}
		__atomic_clear(&k1_pcm.busy, __ATOMIC_RELEASE);
	}
#endif
	return ok;
}

static bool audio_query(bool mode2400, uint8_t *free_out)
{
	if (rt4d_sim_active()) {
		if (free_out != NULL) {
			*free_out = 127u;
		}
		return true;
	}
	return rt4d_dmr_audio_query_free(mode2400, free_out);
}

#if CONFIG_DSTAR_D107
static bool audio_dstar_tail(void)
{
	return ds_queue.active;
}
#endif

static const rt4d_audio_hal_ops_t audio_hal_ops = {
	.pop_capture = audio_pop,
	.send = audio_send,
	.query_free = audio_query,
	.speaker_route = audio_hal_speaker_route,
#if CONFIG_DSTAR_D107
	.drain_speaker = audio_dstar_tail,
#endif
};

// P25 voice memory borrows the 4 KB storage sector buffer while a P25 channel runs (task 09): the board's 48 KB
// SRAM has no room for the IMBE state beside the rest of the radio. The overlay keeps the buffer lent through a
// power-off drain; storage jobs and writes wait (storage_buffer_busy) until P25 ends and releases it.
static rt4d_voice_overlay_t p25_overlay;

static uint8_t *p25_overlay_acquire(void *ctx)
{
	(void)ctx;
	return storage_buffer_acquire();
}

static void p25_overlay_release(void *ctx)
{
	(void)ctx;
	storage_buffer_release();
}

static bool p25_overlay_voice_active(void *ctx)
{
	(void)ctx;
#if CONFIG_P25
	return radio_p25_running();
#else
	return false;
#endif
}

static void p25_overlay_voice_stop(void *ctx)
{
	(void)ctx;
#if CONFIG_P25
	radio_p25_end();
#endif
}

static const rt4d_overlay_ops_t p25_overlay_ops = {
	.acquire = p25_overlay_acquire,
	.release = p25_overlay_release,
	.voice_active = p25_overlay_voice_active,
	.voice_stop = p25_overlay_voice_stop,
};

static void *p25_voice_acquire(size_t *len)
{
	if (!rt4d_overlay_acquire(&p25_overlay)) {
		return NULL;
	}
	if (len != NULL) {
		*len = STORAGE_SECTOR;
	}
	return rt4d_overlay_mem(&p25_overlay);
}

static void p25_voice_release(void)
{
	(void)rt4d_overlay_release(&p25_overlay);
}

// Core power-off gate (radio_sm.c): stop P25 once, wait for its voice drain, then release the buffer for
// settings_flush(); true only when the overlay is idle and the storage sector buffer is free
bool radio_power_off_board_poll(uint32_t now_ms)
{
	// Power-off/reset cleanup: drop any normal DMR RX route/call/speaker hold and stale call data;
	// if the digital route was open, put the analog FM audio path back before shutdown completes.
	hear_all_audio = false;
	rt4d_dmr_rx_route_action_t ra = rt4d_dmr_rx_route_reset(&dmr_rx_route);
	bool was_digital = dmr_on || ra.digital_route || ra.speaker_hold;
	dmr_on = false;
	dmr_monitor_on = false;
	dmr_channel_ok = false;
	dmr_channel_encrypted = false;
	dmr_setup_failed = false;
	rt4d_sms_consumer_reset();
	if (was_digital) {
		rt4d_rx_audio();
		rt4d_af_mute(true);
	}
	return rt4d_overlay_power_off(&p25_overlay, now_ms) == RT4D_OVERLAY_POWER_OFF_READY;
}

static void analog_init(void)
{
	bk4819_attach(&dev, rt4d_bk4819_bus());
	bk4819_init_main(&dev);
	analog_setup();
	// Bench default: PA level 3 of 15 (~0x8C). Was 0xBF (maximum). Not per-transmission.
	bk4819_write(&dev, 0x36, 0x008Cu);
	rt4d_rx_audio();	// analog path (PB10 low, PF8 low)
	rt4d_af_mute(true);
}

static void init(void)
{
	rt4d_dmr_rx_route_init(&dmr_rx_route);
	dmr_on = false;
	dmr_monitor_on = false;
	dmr_channel_ok = false;
	dmr_channel_encrypted = false;
	dmr_setup_failed = false;
	rt4d_sms_consumer_reset();
	rt4d_overlay_init(&p25_overlay, &p25_overlay_ops, NULL);
	rt4d_audio_hal_bind(&audio_hal_ops);
#if CONFIG_AIR && (CONFIG_P25 || CONFIG_NXDN)
	rt4d_air_set_rx_tap(vfo_air_tap, NULL);
#endif
#if CONFIG_AIR && CONFIG_P25_PHASE2
	(void)rt4d_air_p2_tx_bind();
#endif
	rt4d_rf_init();
	analog_init();
#if defined(RT4D_DIAG)
	at32_pin_af(GPIOA, AT32_PIN(11), RT4D_AF_USART6, false);
	at32_uart_start(USART6, 115200, true);
#endif
#if defined(RT4D_BB_TRACE)
	// K1 UART here, after the clock tree and scheduler, so the divisor is valid and TX cannot stall
	// the board init.
	at32_pin_af(GPIOA, AT32_PIN(11), RT4D_AF_USART6, false);
	at32_uart_start(USART6, 115200, true);
	k1_text("#BOOT\r\n");
#endif
	// K1 host link shares PA12 with PTT. Normal builds keep PA12 as PTT. Diagnostic/updater builds enable the link
	// at boot; status() releases it after host idle (and resets squelch 3), so the radio becomes usable again
	// when the cable is unplugged instead of leaving PTT dead forever.
	rt4d_host_init(NULL, NULL, NULL);
#if defined(RT4D_K1_UPDATE)
	rt4d_host_enable(true);
#endif
#if defined(RT4D_K1_ECHO)
	rt4d_k1_echo_boot();
#endif
	ready = true;
#if defined(RT4D_BB_PROBE)
	probe_at_ms = hal_millis() - 25000u;	// first probe ~5 s after boot, then every 30 s
#endif
}

// The core sends only changed volume settings. Remember the last request
// across a BK reset, including changes made while the HF owns the pins.
static void volume(uint8_t percent);
static radio_bw_t rx_bw;
static subtone_t rx_subtone;
static void dmr_bus_leave(void);
static bool rx (uint32_t hz, radio_bw_t bw, const subtone_t *rx_tone);

static void hear_all_stop(void)
{
	if (hear_all_audio) {
		hear_all_audio = false;
		rt4d_af_mute(true);
	}
}

// Leave the stock-DMR HF6853 state before another air mode (P25/NXDN) takes the module. The core keeps its board
// mode in DMR for both stock DMR and the air modes, so set_mode() may not be called on that transition.
void rt4d_radio_leave_dmr(void)
{
#if RT4D_FAST
 uint32_t start=hal_millis();
 bool leaving=dmr_on;
 bool park=!park_unavailable && leaving && dmr_channel_ok && !dmr_channel_encrypted && !tx_keyed &&
           !dmr_setup_failed && !vfo_auto_started && !rt4d_sim_active()
#ifdef RT4D_PCM_RX_ONLY
           && !rx3_route
#endif
           ;
 ack_rx=0;
#endif
	hear_all_stop();
	rt4d_baseband_dmr_rx_reset();
	rt4d_sms_consumer_reset();
 if (dmr_monitor_on) {
  if (!rt4d_dmr_monitor(false,false)) {
#if RT4D_FAST
   park=false;
#endif
  }
  dmr_monitor_on=false;
 }
 if (dmr_on && !rt4d_dmr_key_clear()) {
#if RT4D_FAST
  park=false;
#endif
 }
	dmr_on = false;
	dmr_channel_ok = false;
	dmr_setup_failed = false;
	dmr_channel_encrypted = false;
	(void)rt4d_dmr_rx_route_leave(&dmr_rx_route);
#if RT4D_FAST
 if (leaving) {
  elapsed[18]=0;
  if(park) elapsed[20]=1;
  elapsed[22]=probe_release();
  elapsed[23]=off_signature;
  if (park && rt4d_bb_sleep()) {
   elapsed[20]=2;
   for(unsigned i=0;i<14 && rt4d_bb_sleeping();i++) {
    hal_watchdog_feed();
    hal_delay_ms(5);
    rt4d_baseband_poll();
    if (!rt4d_bb_sleeping()) break;
    elapsed[18]=probe_release();
    // V5.2 3.48 puts the RF pins in high impedance. The board
    // biases them high even with the modem off. Require the ACK,
    // a transition from active, a match to the powered-off board,
    // and two identical observations before returning control.
    if (i>=3 && (off_signature&0x87)==0x87 && elapsed[22]!=off_signature &&
        elapsed[18]==off_signature && probe_release()==off_signature && rt4d_bb_sleeping()) {
     elapsed[20]=3;
     hear_all_audio=false;
     rt4d_rf_reclaim_pins();
     uint16_t id=bk4819_read(&dev,BK4819_REG_ID);
     if (id!=0x4819 && id!=fm_chip) {
      elapsed[20]=4;
      rt4d_rf_handoff();
      break;
     }
     analog_init();
     if (rx_volume) volume(rx_volume-1u);
     if (rx_on) {
      (void)rx(rx_hz,rx_bw,&rx_subtone);
      rt4d_af_mute(true);
      uint32_t hz=bk4819_read(&dev,BK4819_REG_FREQ_LO) |
          ((uint32_t)bk4819_read(&dev,BK4819_REG_FREQ_HI)<<16);
      if (hz!=dev.freq_10hz) {
       elapsed[20]=7;
       rt4d_rf_handoff();
      }
     }
     break;
    }
   }
  }
  if (park && elapsed[20]==2 && rt4d_bb_sleeping()) {
   // A failed pin probe never permits drive. Observe wake response
   // while high impedance, then fall through to the power cut.
   elapsed[20]=rt4d_bb_resume()?5:6;
  }
  if(park && elapsed[20]!=3) park_unavailable=true;
  stamp(14,start);
 }
#endif
 dmr_bus_leave();
#if RT4D_FAST
 if (leaving) stamp(16,start);
#endif
}

// ---------------------------------------------------------------------------------------------------------------
// VFO modulation auto-detect (Task 16a): HF6853 calibration symbol stream -> controller handoff.
// 16a only auto-enters stock DMR; P25/NXDN remain manual channels until their voice/data path lands.
static rt4d_vfo_dmr_hint_t vfo_dmr_hint = { .cc = 1u, .slot = 1u, .talkgroup = 9u };
static rt4d_vfo_auto_config_t vfo_auto_cfg = {
	.hold_ms = RT4D_VFO_HOLD_MS_INFINITE,	// sticky: stay in the detected mode until tune/VFO change
	.dwell_ms = 1000u,
	.rate_hz = RT4D_VFO_AUTO_RATE_DEFAULT,
	.dmr = { .cc = 1u, .slot = 1u, .talkgroup = 9u },
};
static rt4d_vfo_auto_t vfo_auto;
static uint32_t vfo_auto_hz;
static uint32_t vfo_rate_ms;		// last 4800/2400 calibration-rate switch while acquiring
static uint32_t vfo_air_missing_ms;	// locked P25/NXDN with no air session open (failed open/retry)

#if CONFIG_MODE_PACK
// Radio 2 on-demand D-STAR working set: one active engine, loaded from the built-in LZ4 RFMP pack
// (no external flash slot is reserved on this board yet, so the flash slot stays fail-closed and is
// never probed/written). The 3,440 B MBE2400 working set borrows the 4 KB storage sector buffer
// only while D-STAR is active; its audio/callback/decoder are stopped and released on leave or
// profile change, and busy call/TX defers the switch while preserving the old state.
#if defined(RT4D_M17_LEAN) && RT4D_M17_LEAN
static union {
	mode_control_t control;
	uint8_t m17_loan[RADIO2_M17_ARENA3];
#if RT4D_R2_SHARED_RX
	struct { uint8_t codec[RADIO2_M17_ARENA3]; m17_rx_stream_t stream; } m17;
#endif
} radio2_memory __attribute__((aligned(8)));
#define mode_ctl radio2_memory.control
#else
static mode_control_t mode_ctl __attribute__((aligned(8)));	// RX89 lend: 8-byte arena alignment
#endif
// RX89 prototype: M17 voice borrows mode_ctl while D-STAR is not active.  No D-STAR
// init/service runs while borrowed; release invalidates init so the next D-STAR use
// starts from a clean controller.

static bool mode_ctrl_busy(void *ctx)
{
	(void)ctx;
	bool air = false;
#if CONFIG_AIR
	air = rt4d_air_open();
#endif
	// A normal VFO-auto DMR RX route owns the module/audio path and blocks D-STAR's storage-buffer
	// working-set borrow (and any other storage/own_mem borrower) until leave/abort/timeout cleanup.
	return tx_keyed || dmr_on || rt4d_dmr_rx_route_busy(&dmr_rx_route) || air;
}

static dstar_rx_voice_mem_t *mode_ctrl_mem_acquire(void *ctx)
{
	(void)ctx;
	_Static_assert(sizeof(dstar_rx_voice_mem_t) <= STORAGE_SECTOR,
		       "MBE2400 working set fits the shared 4 KB storage sector buffer");
	return (dstar_rx_voice_mem_t *)storage_buffer_acquire();
}

#if YSF_MODEM_SINK
static radio2_ysf_mem_t *ysf_mem_acquire(void *ctx)
{
	(void)ctx;
	_Static_assert(sizeof(radio2_ysf_mem_t) <= STORAGE_SECTOR, "YSF fits the shared sector");
	return (radio2_ysf_mem_t *)storage_buffer_acquire();
}
#endif

static void mode_ctrl_mem_release(void *ctx)
{
	(void)ctx;
	storage_buffer_release();
}

static void mode_ctrl_restore_fm(void *ctx)
{
#if CONFIG_DSTAR_D107
	if (sample_session()) {
#if YSF_D107_RX
		ysf_samples = ysf_audible = false;
#endif
		ds_queue = (rt4d_dstar_queue_t){0};
		rt4d_air_calibration_stop();
		rt4d_baseband_power_off();
	}
#endif
	(void)ctx;
	rt4d_af_mute(true);
	rt4d_rx_audio();	// analog FM AF route back on the BK4819 path
	if (analog_path && core_audio_open && !tx_keyed && !dmr_on)
		rt4d_af_mute(false);
#if CONFIG_AIR
	if (vfo_auto_started) {
		(void)rt4d_air_calibration_audio_capture(false);
	}
#endif
}

static bool mode_ctrl_ensure_init(void)
{
	if (m17_mem_borrowed) {
		return false;
	}
	if (mode_ctl_inited) {
		return mode_ctl.ready;
	}
	mode_ctl_inited = true;
	uint8_t profile = mode_profile_normalize((uint8_t)SETTINGS_FIELD(mode_profile));
	mode_control_config_t cfg = {
		.flash = NULL,		// no reserved external SPI NOR pack slot: fail-closed, no probe/write
		.slot_address = 0u,
		.slot_length = 0u,
		.ram_pack = rt4d_dstar_pack,	// canonical RFMP LZ4 D-STAR ABI descriptor in .rodata
		.ram_pack_len = RT4D_DSTAR_PACK_LEN,
		.installed = MODE_PACK_BIT(MODE_PACK_ID_DSTAR),
		.enabled = MODE_PACK_BIT(MODE_PACK_ID_DSTAR),
		.policy = MODE_PACK_POLICY_AUTO,
		.profile = profile,
		.audio = &rt4d_audio,
		.busy = mode_ctrl_busy,
		.ctx = NULL,
		.mem_acquire = mode_ctrl_mem_acquire,
		.mem_release = mode_ctrl_mem_release,
		.restore_fm = mode_ctrl_restore_fm,
	};
#if YSF_MODEM_SINK
	cfg.installed |= MODE_PACK_BIT(MODE_PACK_ID_YSF);
	cfg.enabled |= MODE_PACK_BIT(MODE_PACK_ID_YSF);
	cfg.ysf_pack = rt4d_ysf_pack;
	cfg.ysf_pack_len = RT4D_YSF_PACK_LEN;
	cfg.ysf_frame_sink = &rt4d_ysf_hf6853_sink;
	cfg.ysf_clock = &rt4d_modem_clock;
	cfg.ysf_acquire = ysf_mem_acquire;
#endif
	return mode_control_init(&mode_ctl, &cfg);
}

#if defined(RT4D_M17_LEAN) && RT4D_M17_LEAN
static bool m17_mem_acquire(m17_rx_voice_mem_t *out, void *ctx)
{
	(void)ctx;
	return m17_rx_voice_mem_acquire(out);
}

static void m17_mem_release(m17_rx_voice_mem_t *mem, void *ctx)
{
	(void)ctx;
	m17_rx_voice_mem_release(mem);
}

static bool m17_operating_busy(void *ctx)
{
	(void)ctx;
	return mode_ctrl_busy(NULL);
}

static void m17_restore_fm(void *ctx)
{
	(void)ctx;
	mode_ctrl_restore_fm(NULL);
#if CONFIG_M17_VFO_RX
	m17_manual = false;
#endif
}

static bool m17_service_ensure_init(void)
{
	if (m17_svc_inited) {
		return m17_svc.ready;
	}
	radio2_m17_config_t cfg = {
		.d106_clock = true,
		.installed = MODE_PACK_BIT(MODE_PACK_ID_M17),
		.enabled = MODE_PACK_BIT(MODE_PACK_ID_M17),
		.policy = MODE_PACK_POLICY_AUTO,
		.profile = mode_profile_normalize((uint8_t)SETTINGS_FIELD(mode_profile)),
		.busy = m17_operating_busy,
		.ctx = NULL,
		.audio = &rt4d_audio,
		.mem_acquire = m17_mem_acquire,
		.mem_release = m17_mem_release,
		.restore_fm = m17_restore_fm,
	};
	m17_svc_inited = true;
	return radio2_m17_init(&m17_svc, &cfg);
}

static void m17_service_poll(void)
{
	if (!m17_svc_inited || !m17_svc.ready) {
		return;
	}
	uint8_t profile = mode_profile_normalize((uint8_t)SETTINGS_FIELD(mode_profile));
	if (profile != m17_svc.cfg.profile) {
		radio2_m17_set_profile(&m17_svc, profile);
	}
#if CONFIG_M17_VFO_RX
	if (m17_manual) {
		uint8_t frame[RT4D_TAP_BYTES];
		uint8_t left = rt4d_baseband_rx_pending();
		rt4d_d106_result_t record;
		while (left-- && (record = rt4d_baseband_rx_pop(frame)) != RT4D_D106_EMPTY) {
			if (record == RT4D_D106_GAP) radio2_m17_gap(&m17_svc);
			rt4d_m17_record(&m17_svc, frame, sizeof(frame) * 4u, hal_millis());
		}
	}
#endif
	(void)radio2_m17_tick(&m17_svc, hal_millis());
}
#endif

#if CONFIG_DSTAR_D107
static void vfo_replace_auto_rx(uint8_t mode);

#if RT4D_MIXED_CHANNEL_RX
static bool vfo_samples_active(uint8_t mode, uint32_t hz)
{
	if (!vfo_auto_started || !vfo_air_auto || vfo_auto.hz != hz || rx_hz != hz) return false;
	// Echoing the mode through rx() would route the already open PCM
	// speaker back to analog AF and retune under the D106 stream.
	if (mode == RADIO_MODE_M17)
		return vfo_auto.state == RT4D_VFO_AUTO_LOCK_M17 && m17_svc.active &&
		       !m17_manual && m17_mem_borrowed && !rt4d_d107_owned();
	if (m17_mem_borrowed || !mode_ctl_inited || !mode_ctl.ready) return false;
	// An alternate lock can inherit the M17 hard-dibit stream. A stale
	// sample session must never silently become a native decoder.
	bool samples = rt4d_d107_owned();
	if (!samples && (sample_session() || !rt4d_air_calibration_dibits())) return false;
	if (mode == RADIO_MODE_DSTAR)
		return vfo_auto.state == RT4D_VFO_AUTO_LOCK_DSTAR &&
		       mode_ctl.active_mode == MODE_PACK_ID_DSTAR && mode_ctl.dstar.rx_active &&
		       mode_ctl.dstar.sample_input == samples && ds_queue.active == samples;
	return mode == RADIO_MODE_YSF && vfo_auto.state == RT4D_VFO_AUTO_LOCK_YSF &&
	       mode_ctl.active_mode == MODE_PACK_ID_YSF && mode_ctl.ysf.rx_active &&
	       mode_ctl.ysf.timed == samples && ysf_samples == samples;
}
#endif

static void vfo_samples_hook(uint8_t mode)
{
	if (mode == RADIO_MODE_FM) {
#if CONFIG_M17_VFO_RX
		if (m17_manual) {
			radio2_m17_abort_rx(&m17_svc);
			return;
		}
#endif
		if (sample_session()) (void)mode_control_abort(&mode_ctl, true);
		return;
	}
	if (!analog_path || rt4d_baseband_passthrough_active() || rt4d_baseband_sniff_active() ||
	    rt4d_d107_owned() || mode_ctrl_busy(NULL)) return;
	if (vfo_auto_started && vfo_air_auto) vfo_replace_auto_rx(mode);
	if (vfo_auto_started || vfo_air_auto || !mode_ctrl_ensure_init() ||
	    mode_ctl.active_mode != MODE_PACK_ID_NONE) return;
#if CONFIG_M17_VFO_RX
	if (mode == RADIO_MODE_M17) {
		if (!m17_service_ensure_init()) return;
		radio2_m17_set_profile(&m17_svc, mode_ctl.profile);
		if (radio2_m17_open(&m17_svc, hal_millis()) != RADIO2_M17_OK) return;
		// M17 owns the controller arena. Use native 4800 dibits plus the
		// audio clock, never the D107 sample queue in the same loan.
		m17_manual = true;
		if (!rt4d_air_m17_start()) radio2_m17_abort_rx(&m17_svc);
		return;
	}
#endif
#if YSF_D107_RX
	if (mode == RADIO_MODE_YSF) {
		if (!mode_profile_allows_extended(mode_ctl.profile)) return;
		ysf_samples = true; // mute before the shared sink opens
		if (mode_control_enter(&mode_ctl, mode) != MODE_CONTROL_OK) {
			ysf_samples = false;
			return;
		}
		if (!rt4d_air_dstar_start() || !rt4d_ysf_listen(&mode_ctl.ysf, hal_millis()))
			(void)mode_control_abort(&mode_ctl, true);
		return;
	}
#endif
	if (mode != RADIO_MODE_DSTAR ||
	    mode_control_enter(&mode_ctl, RADIO_MODE_DSTAR) != MODE_CONTROL_OK) return;
	ds_queue.active = true;
	if (!radio2_dstar_sample_begin(&mode_ctl.dstar) || !rt4d_air_dstar_start())
		(void)mode_control_abort(&mode_ctl, true);
}
#endif

#if RT4D_FIELD_YSF_TX
static void ysf_ptt_resume_rx(void)
{
	if (!ysf_ptt_restore_rx) return;
	ysf_ptt_restore_rx = false;
	vfo_samples_hook(RADIO_MODE_YSF);
}
#endif

// Radio task poll: apply the live stored profile and finish any deferred unload/release.
#if YSF_D107_RX
// Serialized with mode selection, loan release and normal status polling.
bool radio_media_active(void)
{
#if RT4D_FIELD_YSF_TX
	if (ysf_ptt.session) return true;
#endif
	return ysf_samples;
}

void radio_media_service(void)
{
#if RT4D_FIELD_YSF_TX
	if (ysf_ptt.session) {
		ysf_ptt_status = (int8_t)rt4d_ysf_ptt_poll(&ysf_ptt, hal_millis());
		if (!ysf_ptt.session) ysf_ptt_resume_rx();
		return;
	}
#endif
	if (!ysf_samples || m17_mem_borrowed || !mode_ctl_inited || !mode_ctl.ready ||
	    mode_control_active_mode(&mode_ctl) != MODE_PACK_ID_YSF) return;
	rt4d_baseband_poll(); // drain the USART ring on the same task before inspecting gaps
	if (!rt4d_ysf_service(&mode_ctl.ysf, hal_millis())) {
		(void)mode_control_abort(&mode_ctl, true);
		return;
	}
	ysf_audible = mode_ctl.ysf.sink_call && mode_ctl.ysf.slots.delivered;
#if RT4D_MIXED_CHANNEL_RX
	media_dac(ysf_audible);
#else
	rt4d_af_mute(tx_keyed || !ysf_audible);
#endif
}
#endif

__attribute__((noinline)) static void mode_pack_service(void)
{
#if defined(RT4D_M17_LEAN) && RT4D_M17_LEAN
	m17_service_poll();
#endif
	if (m17_mem_borrowed) {
		return;
	}
	uint8_t profile = mode_profile_normalize((uint8_t)SETTINGS_FIELD(mode_profile));
	if (mode_ctrl_ensure_init() && profile != mode_ctl.profile) {
		mode_control_set_profile(&mode_ctl, profile);
	}
	if (mode_ctl.ready) {
		mode_control_tick(&mode_ctl);
#if defined(YSF_D107_PLAYOUT) && YSF_D107_PLAYOUT
		if (mode_control_active_mode(&mode_ctl) == MODE_PACK_ID_YSF) {
#if YSF_D107_RX
			if (ysf_samples) return; // independent radio_media_service deadline
#endif
			(void)radio2_ysf_timed_poll(&mode_ctl.ysf, hal_millis());
		}
#endif
#if CONFIG_DSTAR_D107
		if (ds_queue.active) {
#if RT4D_MIXED_CHANNEL_RX
			uint32_t frames = mode_ctl.dstar.rx.stats.frames_rx;
#endif
			if (!rt4d_dstar_drain(&ds_queue, &mode_ctl.dstar))
				(void)mode_control_abort(&mode_ctl, true);
#if RT4D_MIXED_CHANNEL_RX
			else if (vfo_auto.state == RT4D_VFO_AUTO_LOCK_DSTAR &&
				 mode_ctl.dstar.rx.stats.frames_rx != frames)
				rt4d_vfo_auto_activity(&vfo_auto, hal_millis());
#endif
		}
#endif
	}
}

// Strong MENU-32 profile switch hook: request path before saved preference commit. Busy/active
// calls or a locked VFO defer with old state intact; idle D-STAR exclusive state is stopped,
// audio/memory released, then the new profile's resources are validated. Never writes flash.
uint8_t ui_svc_profile_request(uint8_t profile)
{
	profile = mode_profile_normalize(profile);
#if CONFIG_DSTAR_D107
	// Only the radio task may tear down a retained sample and its audio lease.
	if (sample_session()) return UI_PROFILE_BUSY;
#endif
	if (tx_keyed || dmr_on || rt4d_dmr_rx_route_busy(&dmr_rx_route)) {
		return UI_PROFILE_BUSY;
	}
#if CONFIG_AIR
	if (rt4d_air_open()) {
		return UI_PROFILE_BUSY;
	}
#endif
	if (vfo_auto_started && rt4d_vfo_auto_locked(&vfo_auto)) {
		return UI_PROFILE_BUSY;
	}
#if defined(RT4D_M17_LEAN) && RT4D_M17_LEAN
	if (m17_svc_inited && m17_svc.ready && m17_svc.active) {
		radio2_m17_set_profile(&m17_svc, profile);
		if (m17_svc.active) {
			return UI_PROFILE_BUSY;	// live call/TX or deferred release keeps old state
		}
	}
#endif
	if (!mode_ctrl_ensure_init()) {
		rt4d_rx_audio();
		return UI_PROFILE_FAILED;
	}
	mode_control_set_profile(&mode_ctl, profile);
	if (mode_ctl.active_mode != MODE_PACK_ID_NONE &&
	    !mode_profile_allows_pack(profile, mode_ctl.active_mode)) {
		return UI_PROFILE_BUSY;	// release was deferred; keep old safe state
	}
	if (!mode_ctl.ready) {
		rt4d_rx_audio();
		return UI_PROFILE_FAILED;
	}
	// Shared FM/DMR/P25/NXDN and Radio 2 D-STAR binding validated; keep hot routines resident.
	return UI_PROFILE_OK;
}

// RX89 prototype pool hook: lend the D-STAR controller state (2,000 B) to the M17
// lean decoder only while D-STAR is not active.  D-STAR init/service is refused while
// borrowed; release clears the controller so a later D-STAR enter re-initializes it.
bool rt4d_m17_mode_mem_borrow(void **mem, size_t *len)
{
	if (mem == NULL || len == NULL || m17_mem_borrowed) {
		return false;
	}
	if (mode_ctl_inited && (!mode_ctl.ready || mode_ctl.active_mode != MODE_PACK_ID_NONE)) {
		return false;
	}
	m17_mem_borrowed = true;
	mode_ctl_inited = false; // from this point the controller bytes are decoder storage
	#if defined(RT4D_M17_LEAN) && RT4D_M17_LEAN
	*mem = &radio2_memory;
	*len = sizeof(radio2_memory);
#else
	*mem = &mode_ctl;
	*len = sizeof(mode_ctl);
#endif
	return true;
}

void rt4d_m17_mode_mem_release(void)
{
	if (!m17_mem_borrowed) {
		return;
	}
	m17_mem_borrowed = false;
	memset(&mode_ctl, 0, sizeof(mode_ctl));
	mode_ctl_inited = false;
}
#endif

// Park the HF6853 (PB1 low) when the AT32 owns BK4819: analog FM/analog path, no VFO-auto calibration stream
// and no air session using the module. Releases the shared 3-wire bus instead of leaving the module driving it.
static void baseband_park_if_analog(void)
{
#if RT4D_FAST
 if (rt4d_bb_sleeping() && !rt4d_rf_hf_owned()) return;
#endif
	bool air = false;
#if CONFIG_AIR
	air = rt4d_air_open();
#endif
#if CONFIG_DSTAR_D107
	if (sample_session()) return;
#endif
	if (!analog_path || vfo_auto_started || air) {
		return;
	}
	rt4d_baseband_power_off();
}

// The controller keeps its detector rate across tune/stop, and start_cal_rx() starts the module at
// vfo_auto_cfg.rate_hz. Re-seed the 800 ms alternation flag/timer from that actual rate after every
// acquisition start so an NXDN48 (2400) retune does not restart 2400 again while expecting 4800.
static void vfo_rate_rearm(uint32_t now_ms)
{
	vfo_rate_2400 = vfo_auto_cfg.rate_hz == 2400u;
	vfo_rate_ms = now_ms;
}
// Extended-mode detection notice for the VFO screen (20 s cooldown; independent of the 60 s detector hold).
static uint8_t vfo_notice_mode;
static uint32_t vfo_notice_ms;

static uint8_t vfo_notice_code(uint8_t mode)
{
	switch (mode) {
	case RT4D_VFO_MODE_DMR: return RADIO_VFO_DETECT_DMR;
	case RT4D_VFO_MODE_P25: return RADIO_VFO_DETECT_P25;
	case RT4D_VFO_MODE_NXDN: return RADIO_VFO_DETECT_NXDN;
	case RT4D_VFO_MODE_YSF: return RADIO_VFO_DETECT_YSF;
	case RT4D_VFO_MODE_M17: return RADIO_VFO_DETECT_M17;
	case RT4D_VFO_MODE_DSTAR: return RADIO_VFO_DETECT_DSTAR;
	default: return RADIO_VFO_DETECT_NONE;
	}
}

static void vfo_notice_note(uint8_t mode, uint32_t now)
{
	uint8_t code = vfo_notice_code(mode);
	if (code != RADIO_VFO_DETECT_NONE) {
		vfo_notice_mode = code;
		vfo_notice_ms = now != 0u ? now : 1u;
	}
}

static void vfo_notice_clear(void)
{
	vfo_notice_mode = RADIO_VFO_DETECT_NONE;
	vfo_notice_ms = 0u;
}
#if RT4D_VFO_LEAVE_DEFERRAL
static bool vfo_auto_stop(bool restore_analog);
#else
static void vfo_auto_stop(bool restore_analog);
#endif
// Task 16b/16c: VFO auto-detect locking P25, NXDN, YSF, M17 or D-STAR switches the core's VFO mode (radio_req_mode).
// While that mode runs from auto, the controller stays locked and the still-running HF6853 calibration stream (or the
// air provider's received symbol records) feeds its detector so the re-arm hold follows real syncs; on expiry
// leave_digital asks the core for FM again and auto-detect resumes. Extended modes are clear-protocol swaps: the
// mode/profile and notice are live, while their protocol decoders/audio remain optional packs (stubs here).
#if CONFIG_AIR
#if CONFIG_RT4D_VFO_DUAL12
static uint32_t vfo_quiet_ms;
static uint8_t vfo_resume_mode;
#endif
static uint32_t vfo_air_hz;
#if CONFIG_P25 || CONFIG_NXDN
static void vfo_air_tap(const uint8_t *frame, uint16_t nsyms, void *ctx)
{
	rt4d_vfo_auto_event_t ev;

	(void)ctx;
	if (!vfo_air_auto || !vfo_auto_started) {
		return;
	}
	uint32_t now = hal_millis();
	uint32_t dmask = rt4d_vfo_auto_feed(&vfo_auto, frame, nsyms, now, &ev);
	if ((dmask & (RT4D_VFO_AUTO_EV_DETECT | RT4D_VFO_AUTO_EV_LOCK_DMR | RT4D_VFO_AUTO_EV_LOCK_P25 |
		      RT4D_VFO_AUTO_EV_LOCK_NXDN | RT4D_VFO_AUTO_EV_LOCK_YSF | RT4D_VFO_AUTO_EV_LOCK_M17 |
		      RT4D_VFO_AUTO_EV_LOCK_DSTAR | RT4D_VFO_AUTO_EV_SYNC)) != 0u) {
		vfo_notice_note(ev.mode, now);
	}
}
#endif
#endif
#if defined(RT4D_DIAG)
static uint32_t diag_cal_ok, diag_cal_fail, diag_tap_frames, diag_dmr_locks, diag_fm_fallbacks;
#endif
#if defined(RT4D_K1_UPDATE) && !defined(RT4D_FIELD_NO_VECTORS)
static volatile bool diag_vfo_req, diag_vfo_on;
static volatile uint32_t diag_vfo_hz;
static volatile bool diag_sim_req;
static volatile uint8_t diag_sim_mode, diag_sim_flags;
static volatile uint32_t diag_sim_hz;
static volatile bool diag_dmr_req;
static volatile uint8_t diag_dmr_op, diag_dmr_variant, diag_dmr_cc, diag_dmr_slot, diag_dmr_call_type;
static volatile uint32_t diag_dmr_hz, diag_dmr_call_id;
static bool diag_dmr_on, diag_dmr_txed;

// K1 bench hook: queue a direct stock-HF6853 DMR frame test for the radio task.
// op: 0 = leave/stop, 1 = channel config + RX audio, 2 = call start/TX, 3 = call stop.
void rt4d_diag_dmr(uint8_t op, uint8_t variant, uint32_t hz, uint8_t cc, uint8_t slot,
		   uint8_t call_type, uint32_t call_id)
{
	diag_dmr_hz = hz;
	diag_dmr_cc = cc;
	diag_dmr_slot = slot;
	diag_dmr_call_type = call_type;
	diag_dmr_call_id = call_id;
	diag_dmr_variant = variant;
	diag_dmr_op = op;
	diag_dmr_req = true;
}

// K1 bench hook: queue a VFO auto-detect start/stop for the radio task (status()).
void rt4d_diag_vfo_test(bool on, uint32_t hz)
{
	diag_vfo_hz = hz;
	diag_vfo_on = on;
	diag_vfo_req = true;
}

// K1 bench hook: queue an on-chip receive-simulation start/stop for the radio task.
void rt4d_diag_sim(uint8_t mode, uint8_t flags, uint32_t hz)
{
	diag_sim_mode = mode;
	diag_sim_flags = flags;
	diag_sim_hz = hz;
	diag_sim_req = true;
}

// K1_UPDATE bench control vendor command 0x06 (payload/QUERY reply layout in host_link.h).
// Host task decodes and posts a tiny mailbox executed in the radio task's status(); QUERY replies are
// polled by host_task so send_kiss() stays single-threaded. PTT has a radio-task deadman plus host-idle release.
#define RT4D_BENCH_PTT_DEFAULT_MS	5000u
#define RT4D_BENCH_PTT_MIN_MS		100u
#define RT4D_BENCH_PTT_MAX_MS		15000u

static void diag_dmr_cleanup(void);

static volatile bool diag_bench_req;
#if CONFIG_RT4D_VFO_DUAL12
static uint32_t vfo_samples_consumed, vfo_sample_gaps;
#endif
static volatile uint8_t diag_bench_op, diag_bench_u8;
static volatile uint16_t diag_bench_a, diag_bench_b;
static volatile uint32_t diag_bench_hz;
static bool diag_bench_ptt;
static uint32_t diag_bench_ptt_until;
static uint8_t diag_bench_reply[RT4D_HOST_BENCH_REPLY_LEN];
static volatile uint8_t diag_bench_reply_len;
static channel_t diag_bench_ch;

static void diag_bench_put16(uint8_t *p, uint16_t v)
{
	p[0] = (uint8_t)v;
	p[1] = (uint8_t)(v >> 8);
}

static void diag_bench_put32(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)v;
	p[1] = (uint8_t)(v >> 8);
	p[2] = (uint8_t)(v >> 16);
	p[3] = (uint8_t)(v >> 24);
}

static void diag_bench_build_reply(void)
{
	if (diag_bench_reply_len != 0u) {
		return;	// previous reply still waiting for host_task
	}
	channel_t *ch = &diag_bench_ch;
	radio_get_channel_profile(ch);
	uint16_t zone = 0, pos = 0, size = 0;
	bool zone_ready = radio_get_zone_pos(&zone, &pos, &size);
	uint32_t handled = 0, dropped = 0;
	radio_req_stats(&handled, &dropped);
	uint32_t now = hal_millis();
	uint8_t flags = 0;
	if (strcmp(ch->name, "VFO") == 0) {
		flags |= 0x01u;
	}
	if (diag_bench_ptt) {
		flags |= 0x02u;
	}
	if (zone_ready) {
		flags |= 0x04u;
	}
	if (rt4d_host_enabled()) {
		flags |= 0x08u;
	}
	if (rt4d_sim_active()) {
		flags |= 0x10u;
	}
	if (vfo_auto_started) {
		flags |= 0x20u;
	}
	if (vfo_auto_started && rt4d_vfo_auto_fm_fallback(&vfo_auto)) {
		flags |= 0x40u;
	}
	uint16_t remain = 0;
	if (diag_bench_ptt) {
		int32_t left = (int32_t)(diag_bench_ptt_until - now);
		if (left > 0) {
			remain = left > 0xFFFF ? 0xFFFFu : (uint16_t)left;
		}
	}
	uint8_t *r = diag_bench_reply;
	memset(r, 0, RT4D_HOST_BENCH_REPLY_LEN);
	r[0] = 0x05u;	// QUERY subop echo
	r[1] = (uint8_t)radio_get_state();
	r[2] = ch->mode;
	r[3] = flags;
	r[4] = (uint8_t)ch->bw;
	r[5] = ch->color_code;
	r[6] = ch->timeslot;
	diag_bench_put16(r + 7, zone);
	diag_bench_put16(r + 9, pos);
	diag_bench_put16(r + 11, size);
	diag_bench_put32(r + 13, ch->rx_hz);
	diag_bench_put32(r + 17, ch->tx_hz);
	diag_bench_put32(r + 21, handled);
	diag_bench_put32(r + 25, dropped);
	diag_bench_put16(r + 29, remain);
	diag_bench_reply_len = RT4D_HOST_BENCH_REPLY_LEN;
}

bool rt4d_diag_bench_reply_take(uint8_t *out, uint16_t *len)
{
	uint8_t n = diag_bench_reply_len;
	if (n == 0u) {
		return false;
	}
	if (out == NULL || len == NULL || *len < n) {
		return false;
	}
	for (uint8_t i = 0; i < n; i++) {
		out[i] = diag_bench_reply[i];
	}
	*len = n;
	diag_bench_reply_len = 0u;
	return true;
}

#ifdef RT4D_PCM_RX_ONLY
#include "rx3_bridge.h"

static bool rx3_speaker;
static uint8_t rx3_select(uint16_t, uint16_t);
static void rx3_report(uint8_t out[12]);
static void rx3_query(uint8_t op, uint16_t a, uint16_t b);
#if RT4D_FIELD_P25_RX
#include "p25_ram.h"
static bool replay_idle(void)
{
 radio_get_channel_profile(&diag_bench_ch);
 return rt4d_bench_locked() && rt4d_host_enabled() && radio_get_state()==RS_IDLE &&
        diag_bench_ch.mode==RADIO_MODE_FM && analog_path && rx_on && !vfo_auto_started &&
        !tx_keyed && !dmr_on && !dmr_monitor_on && !rt4d_sim_active() && !rt4d_air_open() &&
        !rt4d_audio_hal_streaming() && !rt4d_baseband_passthrough_active() &&
        !rt4d_baseband_sniff_active();
}
static void replay_step(void)
{
 if (!p25_ram_busy()) return;
 if (!replay_idle()) p25_ram_abort(); else p25_ram_poll(hal_millis());
 if (!p25_ram_busy()) storage_buffer_release();
}
#endif
#endif
static void diag_bench_apply(uint8_t op, uint8_t u8, uint16_t a, uint16_t b, uint32_t hz, uint32_t now)
{
#ifdef RT4D_PCM_RX_ONLY
	if (op == 10) rx3_query(u8, a, b);
	else if (op == 5) diag_bench_build_reply();
	return;
#endif
	switch (op) {
	case 0x00u:	// STOP/CANCEL
		diag_bench_ptt = false;
		diag_bench_ptt_until = 0u;
		radio_req_ptt(false);
#ifndef RT4D_FIELD_NO_VECTORS
		diag_dmr_cleanup();
#endif	// also cancel a direct 0x07 DMR bench key/audio hijack
		break;
	case 0x01u:	// SELECT CHANNEL
		if (b != 0xFFFFu) {
			radio_req_zone(b);
		}
		radio_req_zone_pos(a);
		break;
	case 0x02u:	// SET MODE
#if CONFIG_DMR || CONFIG_P25 || CONFIG_NXDN
		radio_req_mode(u8);
#else
		(void)u8;
#endif
		break;
	case 0x03u:	// VFO TUNE
		radio_req_vfo_set(hz);
		break;
	case 0x04u:	// PTT with deadman timeout
		if (u8 != 0u) {
			uint32_t ms = a != 0u ? a : RT4D_BENCH_PTT_DEFAULT_MS;
			if (ms < RT4D_BENCH_PTT_MIN_MS) {
				ms = RT4D_BENCH_PTT_MIN_MS;
			}
			if (ms > RT4D_BENCH_PTT_MAX_MS) {
				ms = RT4D_BENCH_PTT_MAX_MS;
			}
			diag_bench_ptt = true;
			diag_bench_ptt_until = now + ms;
			radio_req_ptt(true);
		} else {
			diag_bench_ptt = false;
			diag_bench_ptt_until = 0u;
			radio_req_ptt(false);
		}
		break;
	#if CONFIG_RT4D_VFO_DUAL12
	case 0x51u: { // snapshot in radio task, using the existing K1 reply buffer
		if (diag_bench_reply_len) break;
		uint8_t *r = diag_bench_reply;
		r[0] = op;
		r[1] = vfo_auto_started;
		r[2] = vfo_auto.state;
		r[3] = vfo_auto.profile;
		r[4] = vfo_auto.pending_native;
		r[5] = vfo_auto.dmr_watch;
		r[6] = rt4d_sim_active() | (tx_keyed << 1) | (dmr_on << 2) |
			(rt4d_air_open() << 3) | (vfo_auto.fm_fallback << 4);
		diag_bench_put32(r+7, rt4d_baseband_d107_count());
		diag_bench_put32(r+11, vfo_samples_consumed);
		diag_bench_put32(r+15, vfo_sample_gaps);
		diag_bench_put32(r+19, rt4d_baseband_d106_count());
		diag_bench_put32(r+23, rt4d_baseband_rx_errors_count());
		diag_bench_put32(r+27, rt4d_baseband_sniff_drop_count());
		diag_bench_reply_len = 31;
		break;
	}
#endif
	case 0x05u:	// QUERY
		diag_bench_build_reply();
		break;
	default:
		break;
	}
}

static void diag_bench_service(void)
{
	uint32_t now = hal_millis();
	if (diag_bench_ptt && (int32_t)(now - diag_bench_ptt_until) >= 0) {
		diag_bench_ptt = false;
		diag_bench_ptt_until = 0u;
		radio_req_ptt(false);	// bench deadman: never leave the radio keyed
	}
	if (diag_bench_req) {
		uint8_t op = diag_bench_op;
		uint8_t u8 = diag_bench_u8;
		uint16_t a = diag_bench_a;
		uint16_t b = diag_bench_b;
		uint32_t hz = diag_bench_hz;
		diag_bench_req = false;
		diag_bench_apply(op, u8, a, b, hz, now);
	}
}

static void diag_bench_cleanup(void)
{
	diag_bench_req = false;
	if (diag_bench_ptt) {
		diag_bench_ptt = false;
		diag_bench_ptt_until = 0u;
		radio_req_ptt(false);
	}
}

// Called from host_task when the KISS command 0x06 payload decoded. Never drop an explicit release.
void rt4d_diag_bench(const rt4d_host_bench_cmd_t *cmd)
{
	if (cmd == NULL) {
		return;
	}
	if (diag_bench_req) {
		bool release = cmd->op == 0x00u || (cmd->op == 0x04u && cmd->u8 == 0u);
		if (!release) {
			return;
		}
	}
	diag_bench_op = cmd->op;
	diag_bench_u8 = cmd->u8;
	diag_bench_a = cmd->a;
	diag_bench_b = cmd->b;
	diag_bench_hz = cmd->hz;
	diag_bench_req = true;
}

static uint8_t sim_out[RT4D_D107_FRAME_BYTES];

static void diag_sim_apply(uint8_t mode, uint8_t flags, uint32_t hz)
{
	// Stop whatever simulation/VFO-auto lock was running before changing the synthetic source or rate.
	if (vfo_auto_started) {
		vfo_auto_stop(true);
	}
#if defined(RT4D_K1_UPDATE) && CONFIG_AIR && CONFIG_P25_PHASE2 && CONFIG_P25_TRUNK
	rt4d_p25p2_diag_stop();	// close the diagnostic Phase 2 session while the synthetic source still holds the HF6853 quiet
#endif
	rt4d_sim_stop();
	rt4d_sim_holdoff(hal_millis() + 5000u);
	vfo_auto_cfg.rate_hz = mode == RT4D_SIM_NXDN48 ? 2400u : RT4D_VFO_AUTO_RATE_DEFAULT;
	vfo_auto_inited = false;
	if (mode == RT4D_SIM_OFF) {
		// The synthetic source never needed the module: keep HF6853 parked so it cannot hold the shared
		// BK4819 SPI bus when the radio returns to analog FM.
		rt4d_baseband_power_off();
		radio_req_vfo(false);	// return to the programmed channel if there is one
		return;
	}
	rt4d_sim_start(mode, flags);
	if (mode == RT4D_SIM_P25P2) {
		// Sample-mode synthetic test: parser/sample queue needs only the synthetic byte feed, no VFO symbol
		// lock and no HF6853 hardware. Open the diagnostic p25p2_rx session on the D1 07 path so the generated
		// call is decoded end to end and its voice/MAC/ESS counters show in the diagnostic status line.
#if CONFIG_AIR && CONFIG_P25_PHASE2 && CONFIG_P25_TRUNK
		(void)rt4d_p25p2_diag_start();
#endif
	}
	radio_req_vfo(true);
	radio_req_vfo_set(hz != 0u ? hz : 145500000u);
	radio_req_retune();
}

static void sim_service(void)
{
	if (!rt4d_sim_active() || (!vfo_auto_started && rt4d_sim_mode() != RT4D_SIM_P25P2)) {
		return;
	}
	uint32_t now = hal_millis();
	for (uint8_t n = 0; n < 8u; n++) {
		uint16_t len = rt4d_sim_frame(now, sim_out, (uint16_t)sizeof(sim_out));
		if (len == 0u) {
			break;
		}
		rt4d_baseband_sim_feed(sim_out, len);
	}
}
#endif

static bool vfo_start_cal_rx(void *ctx)
{
	(void)ctx;
	if (rt4d_baseband_passthrough_active()) {
		return false;
	}
#if CONFIG_AIR
	// A P25/NXDN hold re-arm asks for calibration from leave_digital()/start_cal while the core's air
	// session can still own the HF6853 stream (the queued FM mode request closes it on the next core
	// turn). Do not re-initialise the module under an open air session: the from-air tune callback
	// restarts calibration once that queued switch has closed the session.
	if (rt4d_air_open()) {
		return true;
	}
#if CONFIG_RT4D_VFO_DUAL12
	if (!rt4d_sim_active() && mode_profile_allows_baseline(vfo_auto.profile))
		return rt4d_air_calibration_samples_start();
#endif
	bool ok = rt4d_air_calibration_start(vfo_auto_cfg.rate_hz == 2400u);
	if (ok && vfo_auto_started && rt4d_vfo_auto_fm_fallback(&vfo_auto)) {
		// The 800 ms 4800/2400 calibration-rate restart reclaims the digital HF6853 AF route;
		// keep the active analog FM fallback path restored while acquisition continues in background.
		rt4d_rx_audio();
	}
#else
	bool ok = false;
#endif
#if defined(RT4D_DIAG)
	if (ok) {
		diag_cal_ok++;
	} else {
		diag_cal_fail++;
	}
#endif
	return ok;
}

static void vfo_stop_cal_rx(void *ctx)
{
	(void)ctx;
#if CONFIG_AIR
	rt4d_air_calibration_stop();
#endif
}

// Shared validated DMR baseband entry for diag, VFO handoff and programmed channel paths.
// Single lazy init: cold init (true) gets the RX56/RX69-proven 60 ms post-boot settle; warm
// already-ready returns false with no extra delay. No B5/air-calibration prelude here.
static bool dmr_baseband_start(void)
{
	bool cold = rt4d_baseband_ensure_init();
	if (cold) {
		hal_delay_ms(60);
	}
	return cold;
}

// Cold and warm programmed/VFO entries share the RX-lab bus transfer. Ownership
// survives 1A notifications and retunes, independent of transient call state.
static bool dmr_baseband_enter_shared(void)
{
	bool reclaim = !rt4d_rf_hf_owned();
	if (reclaim) {
#if RT4D_FAST
  elapsed[21]=rt4d_bb_sleeping();
#endif
  rt4d_af_mute(true);
		rt4d_rx_audio();
		if (!rt4d_baseband_hw_ready()) {
#if RT4D_FAST
   if (!rt4d_bb_sleeping()) fm_chip=bk4819_read(&dev,BK4819_REG_ID);
#endif
   bk4819_write(&dev, 0, 0x8000);
			hal_delay_ms(10);
		}
		rt4d_rf_handoff();
  rt4d_audio_set(true);
#if RT4D_FAST
  if (!rt4d_bb_sleeping() && !rt4d_baseband_hw_ready() && !at32_pin_read(GPIOB,AT32_PIN(1)))
   off_signature=probe_release();
  if (rt4d_bb_sleeping()) {
   if (rt4d_bb_resume()) { elapsed[21]=2; return true; }
   park_unavailable=true;
   // Reinitialize the full bus after uncertain wake.
   rt4d_baseband_power_off();
   rt4d_rf_handoff();
   rt4d_audio_set(true);
  }
#endif
	}
	return dmr_baseband_start() || reclaim || !rt4d_baseband_hw_ready();
}

// Called only after PB1 is low, outside the baseband critical section.
void rt4d_rf_reclaim(void)
{
	if (rt4d_rf_hf_owned()) {
		hear_all_audio = false;
		hal_delay_ms(50);
#if RT4D_FAST
  off_signature=elapsed[23]=probe_release();
#endif
  rt4d_rf_reclaim_pins();
		analog_init();
		if (rx_volume) volume(rx_volume - 1u);
	}
}

// Abort a failed/partial stock-DMR VFO handoff: close the monitor if one may have been
// requested (best effort), drop all board DMR/route state, and restore analog FM if a
// digital route or speaker hold was actually open.
static void vfo_dmr_handoff_abort(bool close_monitor)
{
	if (close_monitor) {
		(void)rt4d_dmr_monitor(false, false);
	}
	bool was_digital = dmr_on || rt4d_dmr_rx_route_digital(&dmr_rx_route) ||
			   rt4d_dmr_rx_route_speaker_hold(&dmr_rx_route);
	dmr_on = false;
	dmr_monitor_on = false;
	dmr_channel_ok = false;
	dmr_channel_encrypted = false;
	rt4d_sms_consumer_reset();
	(void)rt4d_dmr_rx_route_leave(&dmr_rx_route);
	if (was_digital) {
		rt4d_rx_audio();
	}
	dmr_bus_leave();
}

static bool vfo_enter_dmr(uint32_t hz, const rt4d_vfo_dmr_hint_t *hint, void *ctx)
{
	(void)ctx;
	if (rt4d_sim_active()) {
		// On-chip simulator: the synthetic DMR stream detected the lock; keep the real HF6853 quiet
		// instead of sending stock-DMR 0x25/0x45/0x48/0x4C/B5 commands (which block status() for
		// 100 ms each when the module is quiet and fail the handoff in a lock/rearm loop).
		dmr_on = false;
		dmr_monitor_on = false;
		(void)rt4d_dmr_rx_route_leave(&dmr_rx_route);
		return true;
	}
	if (dmr_monitor_on) {
		// Close and open both reply with 62. A late close must not arm RX.
		if (!rt4d_dmr_monitor(false, false)) {
			vfo_dmr_handoff_abort(false);
			return false;
		}
		dmr_monitor_on = false;
	}
	uint8_t cc = hint != NULL && hint->cc != 0u ? hint->cc : vfo_dmr_hint.cc;
	uint8_t slot = hint != NULL && hint->slot != 0u ? hint->slot : vfo_dmr_hint.slot;
	uint16_t tg = hint != NULL && hint->talkgroup != 0u ? hint->talkgroup : vfo_dmr_hint.talkgroup;
	if (cc > 15u) {
		cc = 15u;
	}
	(void)dmr_baseband_enter_shared();
	// Stock DMR needs its manual mode-enter sequence before any V5.2 channel setup; without it the
	// module acknowledges the commands but does not leave its boot state for DMR RX/call reports.
	if (!rt4d_dmr_enter(0u, 0u)) {
		vfo_dmr_handoff_abort(false);
		return false;
	}
	rt4d_dmr_channel_v52_t ch = {
		.slot = (uint8_t)(slot == 2u ? 2u : 1u),
		.rx_cc = cc,
		.tx_cc = cc,
		.chdcdm = 0u,
		.rx_hz = hz,
		.tx_hz = hz,
		.call_type = 2u,
		.call_id = rt4d_dmr_pack_address_v52(tg != 0u ? tg : 9u, true),
		.rx_group_list = 0u,
		.power = 0u,
		.polite = 0u,
		.voice_encryption = 0u,
	};
	// Any failed setup step aborts the handoff cleanly: no VFO DMR state or monitor flag is left set.
	// Each write needs its own acknowledgement. A reply to a later command cannot prove the retune.
	#ifdef RT4D_PCM_RX_ONLY
	vfo_dmr_handoff_abort(false); return false;
#endif
	if (!rt4d_dmr_program_freq_v52(hz, hz) || !rt4d_dmr_program_channel_v52(&ch)) {
		vfo_dmr_handoff_abort(false);
		return false;
	}
	uint32_t own = (uint32_t)codeplug_dmr_id();
	if (own == 0u) {
		own = 3216746u;
	}
	own = rt4d_dmr_pack_address_v52(own, false);
	if (!own || !rt4d_dmr_send_own_id_v52(own)) {
		vfo_dmr_handoff_abort(false);
		return false;
	}
	// VFO handoff is clear: never inherit a key/channel from the previous DMR channel. A failed
	// clear also fails the handoff closed before opening monitor/audio/route state.
	if (!rt4d_dmr_key_clear()) {
		vfo_dmr_handoff_abort(false);
		return false;
	}
	// Hint is unknown (fixed CC/TS/TG fallback): enable the module's digital monitor so the stock HF6853
	// reports/joins calls on any CC/contact. Monitor open is a real ACK gate: a NACK/timeout closes
	// any partially applied monitor and fails the handoff without opening the route/speaker hold.
#if RT4D_IDLE_WATCH
	rt4d_watch_reset();
	rt4d_baseband_monitor_flush();
#endif
	#ifdef RT4D_PCM_RX_ONLY
	if (!rt4d_dmr_monitor(false, true)) {
#else
	if (!rt4d_dmr_monitor(true, true)) {
#endif
		vfo_dmr_handoff_abort(true);
		return false;
	}
#if RT4D_IDLE_WATCH
	rt4d_af_mute(true);
#endif
	dmr_monitor_on = true;
	dmr_on = true;
	dmr_channel_ok = false;	// VFO handoff is not a programmed channel setup
	dmr_setup_failed = false;
	dmr_channel_encrypted = false;
	(void)rt4d_dmr_rx_route_enter(&dmr_rx_route, hal_millis());
	rt4d_audio_set(rt4d_dmr_rx_route_digital(&dmr_rx_route));	// PB10 DIG-AFIN + PF8 low only while route active
	return true;
}

static void vfo_leave_dmr(void *ctx)
{
	(void)ctx;
	if (!rt4d_sim_active()) {
		if (dmr_monitor_on) {
			(void)rt4d_dmr_monitor(false, false);
		}
		if (dmr_on) {
			(void)rt4d_dmr_key_clear();
		}
	}
	bool was_digital = dmr_on || rt4d_dmr_rx_route_digital(&dmr_rx_route) ||
			   rt4d_dmr_rx_route_speaker_hold(&dmr_rx_route);
	(void)rt4d_dmr_rx_route_leave(&dmr_rx_route);
	if (was_digital) {
#if RT4D_IDLE_WATCH
		rt4d_af_mute(true);
#endif
		rt4d_rx_audio();	// explicit analog FM AF route restore before calibration/FM acquire
	}
	dmr_on = false;
	dmr_monitor_on = false;
	dmr_channel_ok = false;
	dmr_channel_encrypted = false;
	rt4d_sms_consumer_reset();
	dmr_bus_leave();
}

// Task 16b: P25 Phase 1 / NXDN auto-start. The core's VFO mode is switched (radio_req_mode); while the air mode runs
// the calibration stream stays up and the air provider supplies received symbol records to the detector above, with
// the voice path (P25 IMBE from the HF6853 audio bridge / NXDN frames) on the AT32. The request is asynchronous: the
// core processes it at its next loop turn (mode_request -> tune -> air_begin), while the controller remains locked.
static bool vfo_enter_p25(uint32_t hz, uint32_t rate_hz, void *ctx)
{
#if CONFIG_RT4D_VFO_DUAL12
	vfo_quiet_ms = 0;
#endif
	(void)rate_hz;
	(void)ctx;
	if (rt4d_dmr_rx_route_busy(&dmr_rx_route)) {
		return false;	// fail closed: do not borrow storage/own_mem while a DMR RX route is live
	}
#if CONFIG_P25
#if CONFIG_AIR
	vfo_air_auto = true;
	vfo_air_hz = hz;
#endif
	radio_req_mode(RADIO_MODE_P25);
	return true;
#else
	(void)hz;
	return false;
#endif
}

static bool vfo_enter_nxdn(uint32_t hz, uint32_t rate_hz, void *ctx)
{
#if CONFIG_RT4D_VFO_DUAL12
	vfo_quiet_ms = 0;
#endif
	(void)ctx;
	if (rt4d_dmr_rx_route_busy(&dmr_rx_route)) {
		return false;	// fail closed: do not borrow storage/own_mem while a DMR RX route is live
	}
#if CONFIG_NXDN
#if CONFIG_AIR
	vfo_air_auto = true;
	vfo_air_hz = hz;
#endif
	// The detector rate picks NXDN48 (2400 sym/s) vs NXDN96 (4800 sym/s); the engine's VFO settings take the
	// rate. Post the settings before the mode so the radio task applies them in order.
	{
		radio_nxdn_settings_t s;

		radio_nxdn_settings(&s);
		bool r9600 = rate_hz != 2400u;
		if (s.rate9600 != r9600) {
			s.rate9600 = r9600;
			radio_req_nxdn_settings(&s);
		}
	}
	radio_req_mode(RADIO_MODE_NXDN);
	return true;
#else
	(void)hz;
	(void)rate_hz;
	return false;
#endif
}

// Extended mode handoff retains the acquisition stream. A mode-pack build
// requires a working decoder binding before selecting the core mode.
static bool vfo_enter_extended(uint8_t mode, uint32_t hz)
{
#if CONFIG_MODE_PACK
#if defined(RT4D_M17_LEAN) && RT4D_M17_LEAN
	// A different extended mode takes over only after an idle M17 call/audio release.
	if (m17_svc_inited && m17_svc.ready && m17_svc.active &&
	    radio2_m17_release(&m17_svc, false) == RADIO2_M17_BUSY) {
		return false;
	}
#endif
#if RT4D_MIXED_CHANNEL_RX
	bool samples = mode == RADIO_MODE_YSF && vfo_auto.ysf_scan.prefix.hits == 3;
	if (samples) ysf_samples = true; // keep AF muted while opening the sink
#endif
	mode_control_result_t r = mode_ctrl_ensure_init() ?
		mode_control_enter(&mode_ctl, mode) : MODE_CONTROL_UNAVAILABLE;
	if (r != MODE_CONTROL_OK) {
#if RT4D_MIXED_CHANNEL_RX
		if (samples) ysf_samples = false;
#endif
		return false;
	}
#if RT4D_MIXED_CHANNEL_RX
	if (mode == RADIO_MODE_DSTAR && ds_offset) {
		if (!rt4d_dstar_adopt(&ds_queue, &mode_ctl.dstar, ds_probe, ds_offset)) {
			(void)mode_control_abort(&mode_ctl, true);
			return false;
		}
	}
	if (samples && (!rt4d_d107_takeover() ||
	    !rt4d_ysf_adopt(&mode_ctl.ysf, &vfo_auto.ysf_scan.prefix, vfo_auto.last_samples_ms))) {
		(void)mode_control_abort(&mode_ctl, true);
		return false;
	}
#endif
#endif
#if CONFIG_AIR
	vfo_air_auto = true;
	vfo_air_hz = hz;
#if CONFIG_MODE_PACK
	if (mode == RADIO_MODE_DSTAR || mode == RADIO_MODE_YSF) {
		// D1 08 capture provides the 20 ms playback clock.
		(void)rt4d_air_calibration_audio_capture(true);
	}
#endif
	rt4d_vfo_auto_activity(&vfo_auto, hal_millis());
#else
	(void)hz;
#endif
	radio_req_mode(mode);
	return true;
}

static bool vfo_enter_ysf(uint32_t hz, uint32_t rate_hz, void *ctx)
{
	(void)ctx;
	(void)rate_hz;
	return vfo_enter_extended(RADIO_MODE_YSF, hz);
}

static bool vfo_enter_m17(uint32_t hz, uint32_t rate_hz, void *ctx)
{
	(void)ctx;
	(void)rate_hz;
#if defined(RT4D_M17_LEAN) && RT4D_M17_LEAN
	if (!m17_service_ensure_init()) {
		return false;
	}
#if CONFIG_DSTAR_D107
	if (sample_session()) return false;
#endif
	// Stop an idle D-STAR engine before lending mode_ctl to the M17 decoder.
	if (mode_ctl_inited && mode_ctl.ready &&
	    mode_control_active_mode(&mode_ctl) != MODE_PACK_ID_NONE &&
	    mode_control_release(&mode_ctl, false) != MODE_CONTROL_OK) {
		return false;
	}
	if (radio2_m17_open(&m17_svc, hal_millis()) != RADIO2_M17_OK) {
		return false;
	}
#if RT4D_MIXED_CHANNEL_RX && RT4D_VFO_R2_WATCH
	rt4d_m17_setup(&m17_svc, vfo_auto.history, vfo_auto.history_bytes, hal_millis());
#endif
#if CONFIG_AIR
	vfo_air_auto = true;
	vfo_air_hz = hz;
	// Mixed Auto already required an acknowledged D106+D108 start in
	// vfo_start_native. Do not issue a second stream start over its backlog.
#if RT4D_MIXED_CHANNEL_RX
	if (!mode_profile_allows_baseline(vfo_auto.profile))
#endif
		(void)rt4d_air_calibration_audio_capture(true);
	rt4d_vfo_auto_activity(&vfo_auto, hal_millis());
#endif
	radio_req_mode(RADIO_MODE_M17);
	return true;
#else
	return vfo_enter_extended(RADIO_MODE_M17, hz);
#endif
}

static bool vfo_enter_dstar(uint32_t hz, uint32_t rate_hz, void *ctx)
{
	(void)ctx;
	(void)rate_hz;
	return vfo_enter_extended(RADIO_MODE_DSTAR, hz);
}

// Restore the analog FM AF path before requesting FM when a non-extended digital lock
// (P25/NXDN/YSF) leaves. The extended services restore FM inside their own release; this
// covers the ordered leave helper's non-extended branch so FM is never requested while
// the HF6853 digital route is still selected.
static void vfo_leave_restore_fm(void *ctx)
{
	(void)ctx;
	rt4d_rx_audio();
}

#if RT4D_VFO_LEAVE_DEFERRAL
#if CONFIG_MODE_PACK
static bool vfo_leave_release_m17(void *ctx)
{
	(void)ctx;
	return radio2_m17_release(&m17_svc, true) == RADIO2_M17_OK;
}

static bool vfo_leave_release_dstar(void *ctx)
{
	(void)ctx;
	// Explicit VFO retune/leave aborts an active/stuck D-STAR call, releases audio/callback
	// and lent memory, and restores FM; normal mode_control_release() busy deferral remains
	// unchanged for profile/service unload paths.
	return mode_control_abort(&mode_ctl, true) == MODE_CONTROL_OK;
}
#endif

static void vfo_leave_request_fm(void *ctx)
{
	(void)ctx;
	// Clear the packed board flag before publishing the request to the radio core.
#if CONFIG_AIR
	vfo_air_auto = false;
#endif
	radio_req_mode(RADIO_MODE_FM);
}

static bool vfo_leave_digital(void *ctx)
{
	(void)ctx;
	bool m17_active = false;
	bool dstar_ready = false;

#if CONFIG_MODE_PACK
	m17_active = m17_svc_inited && m17_svc.ready && m17_svc.active;
	// Only an active D-STAR engine needs the D-STAR abort path. An initialized but idle
	// mode_ctl must not claim P25/NXDN/YSF leaves: those need the analog FM restore first.
	if (!m17_active && mode_ctl_inited && mode_ctl.ready &&
	    mode_control_active_mode(&mode_ctl) != MODE_PACK_ID_NONE) {
		dstar_ready = true;
	}
#endif
	// Release the active extended engine/audio/callback and its lent memory before
	// touching the air-auto flag or requesting FM. Explicit VFO leave aborts an active/stuck
	// D-STAR call; a live M17 call/TX defers and keeps the old route/radio mode, and the VFO
	// controller retries from tick() while mode_pack_service() finishes the service release.
	rt4d_vfo_leave_ops_t ops = {
#if CONFIG_MODE_PACK
		.release_m17 = vfo_leave_release_m17,
		.release_dstar = vfo_leave_release_dstar,
#endif
		.restore_fm = vfo_leave_restore_fm,
		.request_fm = vfo_leave_request_fm,
		.ctx = NULL,
	};
#if CONFIG_AIR
	bool air_auto = vfo_air_auto;
	return rt4d_vfo_leave_digital_ordered(m17_active, dstar_ready, &ops, &air_auto);
#else
	return rt4d_vfo_leave_digital_ordered(m17_active, dstar_ready, &ops, NULL);
#endif
}
#else
static void vfo_leave_digital(void *ctx)
{
	(void)ctx;
	bool extended_released = false;
#if CONFIG_MODE_PACK
	// Explicit VFO retune/leave aborts an active/stuck D-STAR call and releases
	// audio/callback/lent memory; normal mode_control_release()/profile busy
	// deferral remains unchanged for live calls.
#if defined(RT4D_M17_LEAN) && RT4D_M17_LEAN
	if (m17_svc_inited && m17_svc.ready && m17_svc.active) {
		(void)radio2_m17_release(&m17_svc, true);
		extended_released = true;
	} else if (mode_ctl_inited && mode_ctl.ready) {
		(void)mode_control_abort(&mode_ctl, true);
		extended_released = true;
	}
#else
	if (mode_ctl_inited && mode_ctl.ready &&
	    mode_control_active_mode(&mode_ctl) != MODE_PACK_ID_NONE) {
		(void)mode_control_abort(&mode_ctl, true);
		extended_released = true;
	}
#endif
#endif
	if (!extended_released) {
		vfo_leave_restore_fm(NULL);
	}
#if CONFIG_AIR
	if (vfo_air_auto) {
		vfo_air_auto = false;
		radio_req_mode(RADIO_MODE_FM);	// hold expired or leaving: core returns the VFO to FM (auto-detect restarts)
	}
#endif
}
#endif

#if RT4D_VFO_R2_WATCH
static bool vfo_decoder_idle(void *ctx)
{
	if (!vfo_air_auto || vfo_auto_paused || mode_ctrl_busy(ctx) ||
	    rt4d_baseband_passthrough_active() || rt4d_baseband_sniff_active()) return false;
	// The controller union is codec memory until M17 returns its loan.
	if (m17_mem_borrowed)
		// The last PCM block is still playing after its EOS payload drains the queue.
		return m17_svc.active && !m17_svc.pending_release && !m17_svc.playing &&
		       !radio2_m17_call_active(&m17_svc);
	if (!mode_ctl_inited || !mode_ctl.ready || mode_ctl.pending_unload ||
	    mode_control_active_call(&mode_ctl)) return false;
	if (mode_ctl.active_mode == MODE_PACK_ID_DSTAR)
		return !mode_ctl.dstar.playing && !mode_ctl.dstar.rx.q_count;
	if (mode_ctl.active_mode != MODE_PACK_ID_YSF || mode_ctl.ysf.sink_call ||
	    !mode_ctl.ysf.mem || mode_ctl.ysf.mem->q_count) return false;
#if YSF_D107_RX
	if (ysf_samples && (mode_ctl.ysf.mem->samples.running || mode_ctl.ysf.mem->samples.pending))
		return false;
#endif
	return true;
}

static bool vfo_receiver_idle(void *ctx)
{
	// The alternate hard-symbol detector must never inspect a sample session.
	return !sample_session() && vfo_decoder_idle(ctx);
}
#endif

static void vfo_fm_listen(bool on, void *ctx)
{
	(void)ctx;
	if (on) {
		rt4d_rx_audio();	// analog FM AF; the core opens PA2 only when the squelch opens
	}
	// Off: keep the analog route too. Standalone calibration only needs USART3 symbols; routing the HF6853
	// DAC to the amp during VFO scan would only inject its idle noise. The core keeps PA2 muted meanwhile.
}

#if CONFIG_RT4D_VFO_DUAL12
static bool vfo_start_native(bool slow, uint8_t mode, void *ctx)
{
	(void)ctx;
#if RT4D_MIXED_CHANNEL_RX
	// A shape-qualified YSF call stays on D107 with audio capture off.
	if (mode == RT4D_VFO_MODE_YSF && vfo_auto.ysf_scan.prefix.hits == 3) return true;
	if (mode == RT4D_VFO_MODE_DSTAR && ds_offset) return true;
#endif
	if (!rt4d_air_calibration_native(slow, mode == RT4D_VFO_MODE_DMR, mode == RT4D_VFO_MODE_NXDN,
					 mode == RT4D_VFO_MODE_P25))
		return false;
	vfo_rate_2400 = slow;
	vfo_auto_cfg.rate_hz = slow ? 2400u : 4800u;
	return true;
}
#endif

static const rt4d_vfo_auto_ops_t vfo_auto_ops = {
#if CONFIG_RT4D_VFO_DUAL12
	.start_native = vfo_start_native,
#endif
	.start_cal_rx = vfo_start_cal_rx,
	.stop_cal_rx = vfo_stop_cal_rx,
	.enter_dmr = vfo_enter_dmr,
	.leave_dmr = vfo_leave_dmr,
	.enter_p25 = vfo_enter_p25,
	.enter_nxdn = vfo_enter_nxdn,
	.enter_ysf = vfo_enter_ysf,
	.enter_m17 = vfo_enter_m17,
#if RT4D_VFO_R2_WATCH
	.receiver_idle = vfo_receiver_idle,
#endif
	.enter_dstar = vfo_enter_dstar,
	.leave_digital = vfo_leave_digital,
	.fm_listen = vfo_fm_listen,
};

static bool vfo_auto_ensure_init(void)
{
	if (!vfo_auto_inited) {
		// Radio mode profile: Auto (0, default), Radio 1 baseline, Radio 2 extended modes.
		vfo_auto_cfg.profile = mode_profile_normalize((uint8_t)SETTINGS_FIELD(mode_profile));
		vfo_auto_inited = rt4d_vfo_auto_init(&vfo_auto, &vfo_auto_ops, NULL, &vfo_auto_cfg);
	}
	return vfo_auto_inited;
}

#if RT4D_VFO_LEAVE_DEFERRAL
static bool vfo_stop_restore_analog;

static bool vfo_auto_stop(bool restore_analog)
{
	vfo_notice_clear();
	if (vfo_auto_started) {
		if (!rt4d_vfo_auto_stop(&vfo_auto)) {
			// A live M17 call/TX deferred the leave: keep the controller lock,
			// air-auto flag, core mode and route until tick() completes it.
			vfo_stop_restore_analog = vfo_stop_restore_analog || restore_analog;
			return false;
		}
		vfo_auto_started = false;
		vfo_auto_paused = false;
	}
	bool restore = restore_analog || vfo_stop_restore_analog;
	vfo_stop_restore_analog = false;
	if (restore) {
		rt4d_rx_audio();
	}
	return true;
}
#else
static void vfo_auto_stop(bool restore_analog)
{
	vfo_notice_clear();
	if (vfo_auto_started) {
		rt4d_vfo_auto_stop(&vfo_auto);
		vfo_auto_started = false;
		vfo_auto_paused = false;
	}
	if (restore_analog) {
		rt4d_rx_audio();
	}
}
#endif

#if CONFIG_DSTAR_D107
static void vfo_replace_auto_rx(uint8_t mode)
{
	// The core echoes a successful Auto handoff through this same hook.
	// Preserve that receiver and its D106 backlog. A different extended
	// selection at this frequency is an explicit receive retune.
	if (rt4d_vfo_auto_hz(&vfo_auto) != rx_hz) return;
	switch (rt4d_vfo_auto_state(&vfo_auto)) {
	case RT4D_VFO_AUTO_LOCK_DSTAR:
		if (mode == RADIO_MODE_DSTAR) return;
		break;
	case RT4D_VFO_AUTO_LOCK_YSF:
		if (mode == RADIO_MODE_YSF) return;
		break;
	case RT4D_VFO_AUTO_LOCK_M17:
		if (mode == RADIO_MODE_M17) return;
#if CONFIG_M17_VFO_RX
		radio2_m17_abort_rx(&m17_svc);
#endif
		break;
	case RT4D_VFO_AUTO_LOCK_P25:
	case RT4D_VFO_AUTO_LOCK_NXDN:
		// tune() already released the air engine. Retire its same-frequency Auto lock.
		break;
	default:
		return;
	}
	// The core has already selected the replacement. Do not queue a
	// fallback FM request over it during ordered receiver release.
	vfo_air_auto = false;
#if RT4D_VFO_LEAVE_DEFERRAL
	if (!vfo_auto_stop(true)) vfo_air_auto = true;
#else
	vfo_auto_stop(true);
#endif
}
#endif

#if CONFIG_RT4D_VFO_DUAL12
// Called after air_poll, on the radio task. A stopped P25 capture
// clock can leave both the queue and the speaker latched after call end.
// Only actual PCM service extends the idle guard for that tail.
static bool vfo_air_idle(uint8_t mode, uint32_t hz, bool idle)
{
	bool p25 = mode == RADIO_MODE_P25 && vfo_auto.state == RT4D_VFO_AUTO_LOCK_P25;
	bool nxdn = mode == RADIO_MODE_NXDN && vfo_auto.state == RT4D_VFO_AUTO_LOCK_NXDN;
	bool eligible = (p25 || nxdn) && rt4d_air_open() && (p25 || !pcm_speaker_route);
#if RT4D_VFO_R2_WATCH && RT4D_MIXED_CHANNEL_RX && CONFIG_DSTAR_D107
	bool extended = vfo_auto.profile == MODE_PROFILE_AUTO && !vfo_auto.pending_op &&
			vfo_samples_active(mode, hz) && vfo_decoder_idle(NULL);
	eligible |= extended;
#endif
	uint32_t now = hal_millis();
	if (!idle || !eligible || !vfo_auto_started || !vfo_air_auto ||
	    hz != vfo_air_hz || hz != vfo_auto_hz || rt4d_sim_active() ||
	    vfo_auto_paused || tx_keyed ||
	    rt4d_baseband_rx_pending() || now - vfo_auto.last_activity_ms < 250u) {
		vfo_quiet_ms = 0;
		return false;
	}
	if (!vfo_quiet_ms) {
		vfo_quiet_ms = now ? now : 1u;
		return false;
	}
	// A zero-tick start uses 1 to keep 0 available as the sentinel.
	// The signed delta keeps repeated polls at zero inside the guard.
	if ((int32_t)(now - vfo_quiet_ms) < 500) return false;
	vfo_quiet_ms = 0;
#if RT4D_VFO_R2_WATCH && RT4D_MIXED_CHANNEL_RX && CONFIG_DSTAR_D107
	if (extended) {
		// Release the receiver and its D106/D107 stream in the radio task
		// before requesting another stream. Do not post a fallback FM tune.
		uint8_t previous = mode == RADIO_MODE_M17 ? RT4D_VFO_MODE_M17 :
				   mode == RADIO_MODE_DSTAR ? RT4D_VFO_MODE_DSTAR : RT4D_VFO_MODE_YSF;
		vfo_air_auto = false;
		if (!rt4d_vfo_auto_stop(&vfo_auto)) {
			vfo_air_auto = true;
			return false;
		}
		vfo_resume_mode = previous;
		return true;
	}
#endif
	vfo_resume_mode = p25 ? RT4D_VFO_MODE_P25 : RT4D_VFO_MODE_NXDN;
	return true;
}

static void vfo_air_resume(uint32_t hz)
{
	uint8_t mode = vfo_resume_mode;
	vfo_resume_mode = 0;
	// Clear first so leave_digital cannot post a late FM request.
	vfo_air_auto = false;
	rt4d_vfo_auto_tune(&vfo_auto, hz, hal_millis(), NULL);
	vfo_auto.dmr_watch = true;
	uint32_t now = hal_millis();
	vfo_rate_rearm(now);
	rt4d_vfo_auto_after_block(&vfo_auto, now);
	vfo_notice_note(mode, now);
}

#endif
// hal_radio_t.vfo_auto: called by the core after tune() on every VFO/channel change.
#if RT4D_VFO_LEAVE_DEFERRAL
static void vfo_auto_hook(bool on, uint32_t hz)
{
#ifdef RT4D_PCM_RX_ONLY
	if (on) return; // Manual selectors only. Never start Auto calibration.
#endif
#if CONFIG_RT4D_VFO_DUAL12
	if (on && vfo_resume_mode) {
		vfo_air_resume(hz);
		return;
	}
#endif
	uint32_t now = hal_millis();
	rt4d_vfo_auto_event_t ev;
#if CONFIG_AIR
	bool from_air = false;
#endif

	if (!on) {
#if CONFIG_AIR
		// Tuning the same VFO frequency into the P25/NXDN mode we asked for: keep the locked controller and its
		// calibration stream; the air provider feeds the detector from now on.
		if (vfo_air_auto && hz == vfo_air_hz) {
			return;
		}
#endif
		// Leave/release the active digital engine before dropping the air-auto flag or requesting FM.
		// A busy M17 call/TX defers the stop; keep the old lock/mode/route until tick() completes it.
		if (!vfo_auto_stop(true)) {
			return;
		}
#if CONFIG_AIR
		if (vfo_air_auto) {
			// Manual retune or channel change while auto-locked in an air mode: drop the auto lock. A VFO retune
			// returns the VFO to FM (auto-detect restarts at the new frequency); on a programmed channel the core
			// refuses the mode request (kind is not the VFO), so the channel keeps its own mode.
			vfo_air_auto = false;
			radio_req_mode(RADIO_MODE_FM);
		}
#endif
		baseband_park_if_analog();
		return;
	}
#if CONFIG_AIR
	from_air = vfo_air_auto;	// user (or a re-arm) came back to FM: retune the controller so it acquires again
#endif
	if (!vfo_auto_ensure_init()) {
		return;
	}
#if CONFIG_AIR
	if (from_air) {
		vfo_notice_clear();
		uint32_t rm = rt4d_vfo_auto_tune(&vfo_auto, hz, now, &ev);
		if (rm == 0u && rt4d_vfo_auto_locked(&vfo_auto)) {
			// Busy M17/D-STAR call deferred the leave: keep air_auto/lock/old hz
			// and restore the active engine's HF6853 route over tune()'s rx().
			rt4d_audio_set(true);
			return;
		}
		vfo_air_auto = false;	// leave_digital() clears this too; clear defensively on idle tune
		vfo_auto_started = true;
		vfo_auto_paused = false;
		vfo_auto_hz = hz;
		// rt4d_vfo_auto_tune/start_cal can block through HF boot/ACK time; arm the
		// 800 ms rate window from completion, not from a stale pre-boot timestamp.
		now = hal_millis();
		vfo_rate_rearm(now);
		rt4d_vfo_auto_after_block(&vfo_auto, now);
		return;
	}
#endif
	if (vfo_auto_started && vfo_auto_hz == hz) {
		// tune() ran rx() (analog AF) again; restore the route the current auto state needs.
		if (rt4d_vfo_auto_locked(&vfo_auto)) {
			rt4d_audio_set(true);
		} else if (rt4d_vfo_auto_fm_fallback(&vfo_auto)) {
			rt4d_rx_audio();
		} else {
			rt4d_audio_set(true);
		}
		return;
	}
	vfo_notice_clear();
	uint32_t tm = rt4d_vfo_auto_tune(&vfo_auto, hz, now, &ev);
	if (tm == 0u && rt4d_vfo_auto_locked(&vfo_auto)) {
		// Busy leave deferred the retune: keep the old controller lock/hz/rate
		// and restore the active engine's route after tune()'s rx().
		rt4d_audio_set(true);
		return;
	}
	vfo_auto_started = true;
	vfo_auto_paused = false;
	vfo_auto_hz = hz;
	// start_cal may block through HF boot/ACK time; arm the rate window after tune completes.
	now = hal_millis();
	vfo_rate_rearm(now);
	rt4d_vfo_auto_after_block(&vfo_auto, now);
}
#else
static void vfo_auto_hook(bool on, uint32_t hz)
{
#ifdef RT4D_PCM_RX_ONLY
	if (on) return; // Manual selectors only. Never start Auto calibration.
#endif
#if CONFIG_RT4D_VFO_DUAL12
	if (on && vfo_resume_mode) {
		vfo_air_resume(hz);
		return;
	}
#endif
	uint32_t now = hal_millis();
	rt4d_vfo_auto_event_t ev;
#if CONFIG_AIR
	bool from_air = false;
#endif

	if (!on) {
#if CONFIG_AIR
		// Tuning the same VFO frequency into the P25/NXDN mode we asked for: keep the locked controller and its
		// calibration stream; the air provider feeds the detector from now on.
		if (vfo_air_auto && hz == vfo_air_hz) {
			return;
		}
		if (vfo_air_auto) {
			// Manual retune or channel change while auto-locked in an air mode: drop the auto lock. A VFO retune
			// returns the VFO to FM (auto-detect restarts at the new frequency); on a programmed channel the core
			// refuses the mode request (kind is not the VFO), so the channel keeps its own mode.
			vfo_air_auto = false;
			radio_req_mode(RADIO_MODE_FM);
		}
#endif
		vfo_auto_stop(true);
		baseband_park_if_analog();
		return;
	}
#if CONFIG_AIR
	if (vfo_air_auto) {
		vfo_air_auto = false;
		from_air = true;	// user (or a re-arm) came back to FM: retune the controller so it acquires again
	}
#endif
	if (!vfo_auto_ensure_init()) {
		return;
	}
#if CONFIG_AIR
	if (from_air) {
		vfo_notice_clear();
		rt4d_vfo_auto_tune(&vfo_auto, hz, now, &ev);
		vfo_auto_started = true;
		vfo_auto_paused = false;
		vfo_auto_hz = hz;
		// rt4d_vfo_auto_tune/start_cal can block through HF boot/ACK time; arm the
		// 800 ms rate window from completion, not from a stale pre-boot timestamp.
		now = hal_millis();
		vfo_rate_rearm(now);
		rt4d_vfo_auto_after_block(&vfo_auto, now);
		return;
	}
#endif
	if (vfo_auto_started && vfo_auto_hz == hz) {
		// tune() ran rx() (analog AF) again; restore the route the current auto state needs.
		if (rt4d_vfo_auto_locked(&vfo_auto)) {
			rt4d_audio_set(true);
		} else if (rt4d_vfo_auto_fm_fallback(&vfo_auto)) {
			rt4d_rx_audio();
		} else {
			rt4d_audio_set(true);
		}
		return;
	}
	vfo_notice_clear();
	rt4d_vfo_auto_tune(&vfo_auto, hz, now, &ev);
	vfo_auto_started = true;
	vfo_auto_paused = false;
	vfo_auto_hz = hz;
	// start_cal may block through HF boot/ACK time; arm the rate window after tune completes.
	now = hal_millis();
	vfo_rate_rearm(now);
	rt4d_vfo_auto_after_block(&vfo_auto, now);
}
#endif

#if CONFIG_VFO_DMR_WATCH
static void vfo_dmr_watch_hook(uint32_t hz)
{
	if (!hz) {
		if (vfo_auto_started && vfo_auto.state == RT4D_VFO_AUTO_LOCK_DMR)
			(void)vfo_auto_stop(true);
		vfo_auto.dmr_watch = false;
		return;
	}
#ifdef RT4D_PCM_RX_ONLY
	return;
#endif
	vfo_auto_hook(true, hz);
	// Preserve the current native call and queued handoffs at this frequency.
	if (vfo_auto_started && vfo_auto_hz == hz && vfo_auto.state == RT4D_VFO_AUTO_ACQUIRE) {
		vfo_auto.dmr_watch = true;
		vfo_auto.fm_fallback = false;
#if CONFIG_RT4D_VFO_DUAL12
		vfo_auto.analog_votes = 0;
#endif
	}
}
#endif

static void set_mode(radio_mode_t mode)
{
	// Entering the P25/NXDN air mode we requested from auto (or coming back to FM from it): the vfo_auto hook owns
	// the controller's life across that switch, so don't stop it here (the hook's on=false same-hz path keeps it).
#if CONFIG_AIR
	if (!vfo_air_auto)
#endif
	{
		vfo_auto_stop(false);
	}
	if (mode == RADIO_MODE_DMR) {
		analog_path = false;	// DMR/P25/NXDN: the HF6853 owns BK4819 and its bus stays powered
		return;			// the channel hook starts the baseband with its CC/slot/TG
	}
	bool was_dmr = dmr_on;
	rt4d_radio_leave_dmr();
	analog_path = true;
	if (was_dmr) {
		rt4d_audio_set(false);
	}
	baseband_park_if_analog();
}

#if defined(RT4D_FIELD_NO_VECTORS) && !RT4D_LOCAL_PTT
// Preserve the selected bus owner through call rejection and modem teardown.
static bool stock_tx_owner;
static uint32_t stock_tx_hz;
#endif
static uint8_t dmr_last_call_type = 2u;
static uint32_t dmr_last_call_id = 1u;
#if RT4D_LOCAL_PTT
static uint32_t local_dmr_tx_hz;
static bool local_dmr_starting;
#endif
#ifdef RT4D_PCM_RX_ONLY
#if RT4D_FIELD_AUDIO
#include "field_audio.h"
#endif
#include "rx3_select.inc"
#if RT4D_FIELD_P25_RX
extern void rt4d_contact_history(uint8_t *);
#if RT4D_KEY_TRACE
extern void rt4d_key_event(uint8_t,uint8_t);
extern void rt4d_key_dump(uint8_t *,unsigned);
#define TRACE_KEY(e,v) rt4d_key_event(e,v)
#else
#define TRACE_KEY(e,v) ((void)0)
#endif
static uint8_t field_hist[16];
extern volatile uint32_t field_af[4];
extern volatile bool field_af_watch;
static void rt4d_local_history(uint8_t *out)
{
 rt4d_contact_history(out); memcpy(out+8,field_hist,sizeof(field_hist));
 for (unsigned i=0;i<4;i++) diag_bench_put32(out+24+4*i,field_af[i]);
}
#endif
#include "rx3_query.inc"
#endif

// Strong hook called by baseband on a valid module boot/reboot notification: close stale stock-DMR
// route/speaker hold and re-arm VFO rate/missing-air timers so no pre-reboot state survives.
void rt4d_rt4d_on_baseband_boot(void)
{
#if RT4D_FAST
 ack_rx=0;
#endif
#if RT4D_FIELD_P25_RX
    TRACE_KEY(12, tx_keyed | (dmr_channel_ok << 1) | (dmr_on << 2));
#endif
	hear_all_audio = false;
	rt4d_dmr_rx_route_action_t ra = rt4d_dmr_rx_route_reset(&dmr_rx_route);
	bool was_digital = dmr_on || dmr_monitor_on || ra.digital_route || ra.speaker_hold || dmr_channel_ok;
	dmr_on = false;
	dmr_monitor_on = false;
	dmr_channel_ok = false;
	dmr_channel_encrypted = false;
	dmr_setup_failed = false;
	dmr_last_call_type = 2u;
	dmr_last_call_id = 1u;
	vfo_air_missing_ms = 0u;
	vfo_notice_clear();
	vfo_rate_rearm(hal_millis());
#if CONFIG_RT4D_VFO_DUAL12
	// The provider invalidated its discriminator stream on boot.
	// Retry through normal acquisition after ownership is available.
	vfo_auto.cal_retry = true;
#endif
	if (was_digital) {
		rt4d_af_mute(true);
		rt4d_rx_audio();
	}
}

// A clear programmed monitor can play chip-squelched AF without a native
// call report. Field discovery selects the modem DAC before unmuting PA2. It never asserts carrier or call state.
static bool hear_all_gate(void)
{
	if (!hear_all_audio) return false;
#if RT4D_FIELD_P25_RX || defined(RT4D_FIELD_NO_VECTORS)
	// A stale monitor request cannot authorize a different source.
	if (!dmr_channel_ok || !dmr_on || tx_keyed || rt4d_sim_active() || !rt4d_rf_hf_owned()) {
		rt4d_af_mute(true);
		return true;
	}
	at32_pin_write(GPIOF, AT32_PIN(8), true);
#endif
	rt4d_af_mute(tx_keyed || rx_volume <= 1u);
	return true;
}

// A delayed 82 or 06 response is indistinguishable from the next one.
// Park the modem and require a fresh setup, even for a same-channel retry.
static void dmr_session_fault(void)
{
#if RT4D_FIELD_P25_RX
 TRACE_KEY(6,rt4d_local_ptt_held()); field_hist[3]++;
#endif
	rt4d_af_mute(true);
	rt4d_baseband_dmr_rx_reset();
	dmr_on = false;
	dmr_monitor_on = false;
	dmr_channel_ok = false;
	dmr_channel_encrypted = false;
	dmr_setup_failed = true;
	rt4d_rx_audio();
	rt4d_baseband_power_off();
}

// The core hands a DMR channel's air parameters here (hal_radio_t.dmr_channel): the HF6853 takes a whole channel,
// unlike the core's burst modem, so this is the board's high-level DMR entry point. V5.2 manual frame set.
static bool dmr_configure_rx(bool manual, uint32_t rx_freq, uint32_t tx_freq, uint8_t cc, uint8_t slot, uint32_t own_id,
			bool group, uint32_t dst_id, bool high_power, bool hear_all)
{
	if (tx_keyed) return false;
#if CONFIG_VFO_DMR_DISCOVERY && defined(RT4D_PCM_RX_ONLY)
	rx3_discovery = false;
#endif
	#if RT4D_FAST
 uint32_t start=hal_millis();
 elapsed[0]=1;elapsed[1]=0;
#endif
 bool was_dmr = dmr_on && !dmr_setup_failed;
	hear_all_stop();
	rt4d_sms_consumer_reset();
	if (dmr_baseband_enter_shared() || !dmr_on) was_dmr = false;
	#if RT4D_FAST
 stamp(2,start);
 if (!was_dmr) elapsed[19]=rt4d_baseband_hw_ready();
#endif
 // Programmed-channel DMR entry may follow an active VFO-auto normal RX route; close that route
	// (and release its speaker/digital hold) before starting the programmed channel setup.
	(void)rt4d_dmr_rx_route_abort(&dmr_rx_route);
	dmr_on = false;
	dmr_channel_ok = false;
	dmr_channel_encrypted = false;
	dmr_setup_failed = true;
	if (dmr_monitor_on) {
		// Programmed channel mode filters to the programmed CC/TS/TG; never inherit a VFO handoff monitor.
		// A delayed close reply is indistinguishable from a new open ACK.
		if (!rt4d_dmr_monitor(false, false)) goto failed;
		dmr_monitor_on = false;
	}
	// The close wait can drain a final start from the previous channel.
	// Discard it before programming, preserving reports during the new open.
	rt4d_baseband_dmr_rx_reset();
#ifdef RT4D_PCM_RX_ONLY
	rx3_begin();
	rx3_speaker = false;
#if RT4D_FIELD_AUDIO
	field_audio_reset();
#endif
#endif
	#if RT4D_FAST
 stamp(4,start);
#endif
 // The stock DMR mode-enter sequence is a one-time entry handshake, not a channel parameter: keep
	// it on the first DMR channel after FM/other modes, then only reprogram the V5.2 channel fields.
	#if RT4D_FAST && !defined(RT4D_HOST_TEST)
	if (!was_dmr && !(elapsed[21] == 2 && rt4d_dmr_resume_enter()) && !rt4d_dmr_enter(0u, 0u)) {
#else
	if (!was_dmr && !rt4d_dmr_enter(0u, 0u)) {
#endif
		goto failed;
	}
	rt4d_audio_set(true);	// the baseband's digital AF path
	#if RT4D_FAST
 stamp(6,start);
#endif
 // Resolve the channel's key policy before the 0x82 frame so voice_encryption matches the channel:
	// 1 = AES-256 (with the key uploaded below), 0 = clear (with 0x81 clear sent below). The open-firmware
	// codeplug is tried first; no matching open-firmware DMR channel falls back to the stock CPS record.
	uint8_t slot1 = (uint8_t)(slot == 2u ? 2u : 1u);
	bool cp_matched = false;
	bool encrypted = !manual && rt4d_cp_dmr_key_encrypted(rx_freq, tx_freq, (uint8_t)(cc & 0x0Fu), slot1, &cp_matched);
	rt4d_stock_channel_t stock;
	bool stock_matched = false;
	if (!manual && !cp_matched) {
		stock_matched = rt4d_stock_find_air(rx_freq, tx_freq, (uint8_t)(cc & 0x0Fu),
						    (uint8_t)(slot == 2u ? 1u : 0u), &stock);
		encrypted = rt4d_stock_channel_encrypted(stock_matched ? &stock : NULL);
	}
	rt4d_dmr_channel_v52_t ch = {
		.slot = slot1,
		.rx_cc = (uint8_t)(cc & 0x0Fu),
		.tx_cc = (uint8_t)(cc & 0x0Fu),
		.chdcdm = 0u,
		.rx_hz = rx_freq,
		.tx_hz = tx_freq,
		.call_type = (uint8_t)(group ? 2u : 1u),
		.call_id = dst_id != 0u ? dst_id : 1u,
		.rx_group_list = 0u,
		.power = high_power ? 1u : 0u,
		.polite = 0u,
		.voice_encryption = encrypted ? 1u : 0u,
	};
	#ifdef RT4D_PCM_RX_ONLY
	if (!rx3_channel(&ch, manual, group, encrypted, &hear_all)) goto failed;
#endif
	dmr_last_call_type = ch.call_type;
	dmr_last_call_id = ch.call_id;
	uint32_t id = own_id != 0u ? own_id : (uint32_t)codeplug_dmr_id();
	// Only the programmed 82 destination and 2A identity use these packed
	// values. Retain numeric IDs for the core and the separate PTT path.
	ch.call_id = rt4d_dmr_pack_address_v52(ch.call_id, ch.call_type == 2u);
	uint32_t packed_own = rt4d_dmr_pack_address_v52(id ? id : 3216746u, false);
	bool valid = ch.call_id && packed_own;
	// A later own-ID reply can arrive even if the channel command was lost.
	// Gate each programmed write on its own reply, including same-mode retunes.
	#if RT4D_FAST
 // Always send the channel, policy and monitor commands. Only reuse
 // acknowledged tune and ID on a continuous, clear DMR retune.
 bool same = valid && was_dmr && !encrypted && ack_rx && ack_rx==rx_freq && ack_tx==tx_freq;
 ack_rx=0;
 elapsed[1]=(was_dmr?1:0)|(same?2:0);
 bool ok=valid && (same || rt4d_dmr_program_freq_v52(rx_freq,tx_freq)) &&
   rt4d_dmr_program_channel_v52(&ch) &&
   ((same && packed_own==ack_id) || rt4d_dmr_send_own_id_v52(packed_own));
 stamp(8,start);
#else
 bool ok = valid && rt4d_dmr_program_freq_v52(rx_freq, tx_freq) &&
		  rt4d_dmr_program_channel_v52(&ch) && rt4d_dmr_send_own_id_v52(packed_own);
#endif
	if (!ok) {
		(void)rt4d_dmr_key_clear();
		goto failed;
	}
	rt4d_baseband_sms_address(id, dmr_last_call_type == 2u && !hear_all ? dmr_last_call_id : 0u);
	dmr_setup_failed = false;
	dmr_channel_ok = true;
	dmr_on = true;
	dmr_channel_encrypted = encrypted;
	// Per-channel AES-256 policy: upload/clear the HF6853 key for the matching open-firmware channel, with the
	// stock CPS record lookup as the fallback. A failed key load/clear leaves the channel clear (never falls
	// back to another channel's key); PTT will refuse because the active key state does not match the policy.
	bool applied;
	if (manual) {
		if (!rt4d_dmr_key_clear()) goto failed;
		applied = true;
	} else if (cp_matched) {
		applied = rt4d_cp_dmr_key_apply(rx_freq, tx_freq, (uint8_t)(cc & 0x0Fu), slot1);
	} else {
		applied = rt4d_stock_apply_key(stock_matched ? &stock : NULL);
	}
	uint8_t key_type = rt4d_dmr_active_key_type();
#ifdef RT4D_PCM_RX_ONLY
	if (key_type != 0u) goto failed;
#endif
	if (encrypted && key_type != RT4D_DMR_KEY_AES256) {
		// The AES key upload failed or was not acknowledged: never leave the module configured to encrypt
		// without the key; reconfigure it clear and let dmr_tx_start refuse until a good channel setup.
		ch.voice_encryption = 0u;
		ok = rt4d_dmr_program_channel_v52(&ch);
	}
	// Request reports only after all channel writes succeeded. Close a partially
	// opened route if the report request times out or is rejected.
	#if RT4D_FAST
 stamp(10,start);
#endif
 hear_all = hear_all && !encrypted;
#if CONFIG_VFO_DMR_DISCOVERY && defined(RT4D_PCM_RX_ONLY)
	rx3_discovery = hear_all;
#endif
	if (!ok || !rt4d_dmr_monitor(hear_all, true)) {
		if (ok) {
			(void)rt4d_dmr_monitor(false, false);
		}
		(void)rt4d_dmr_key_clear();
		goto failed;
	}
	dmr_monitor_on = true;
	hear_all_audio = hear_all && applied && key_type == 0u && dmr_channel_ok;
#if RT4D_LOCAL_PTT
	// A receive-only override or a fallback identity must never supply a TX channel.
	local_dmr_tx_hz = !hear_all && !rx3_route && applied && own_id && dst_id ? tx_freq : 0u;
#elif defined(RT4D_FIELD_NO_VECTORS)
	stock_tx_hz = !hear_all && applied && own_id && dst_id ? tx_freq : 0u;
#endif
	hear_all_gate();
#if RT4D_FAST
 if (!encrypted && applied && dmr_on && dmr_channel_ok) {
  ack_rx=rx_freq;ack_tx=tx_freq;ack_id=packed_own;
 }
 stamp(12,start);
#endif
 return true;

failed:
#if CONFIG_VFO_DMR_DISCOVERY && defined(RT4D_PCM_RX_ONLY)
	rx3_discovery = false;
#endif
	dmr_session_fault();
	return false;
}

static bool dmr_channel(uint32_t rx_freq, uint32_t tx_freq, uint8_t cc, uint8_t slot, uint32_t own_id,
			bool group, uint32_t dst_id, bool high_power, bool hear_all)
{
	return dmr_configure_rx(false, rx_freq, tx_freq, cc, slot, own_id, group, dst_id, high_power, hear_all);
}

#if CONFIG_VFO_DMR_WATCH
static bool vfo_dmr_select(uint32_t hz, uint8_t cc, uint8_t slot, uint32_t own_id,
			   bool group, uint32_t dst, bool hear_all)
{
	return dmr_configure_rx(true, hz, hz, cc, slot, own_id, group, dst, false, hear_all);
}
#endif

#if RT4D_LOCAL_PTT
#if RT4D_FIELD_P25_TX
static bool p25_carrier;
#endif
static bool local_voice_ready(void)
{
	return ready && rx_on && !rx3_route &&
           (!vfo_auto_started || (analog_path && !dmr_on && !dmr_monitor_on && !rt4d_rf_hf_owned())) &&
           !rt4d_sim_active() &&
           !rt4d_baseband_passthrough_active() && !rt4d_baseband_sniff_active() &&
	       rt4d_local_ptt_held();
}

#if RT4D_FIELD_P25_TX
bool rt4d_p25_local_start(void)
{
    return tx_keyed && !analog_path && !dmr_on && !dmr_monitor_on &&
        rt4d_air_open() && !rt4d_rf_hf_owned() && local_voice_ready();
}
#endif

static bool local_dmr_ready(void)
{
	return !analog_path && dmr_on && dmr_monitor_on && dmr_channel_ok && !dmr_setup_failed &&
	       !dmr_channel_encrypted && !hear_all_audio && rt4d_rf_hf_owned() &&
	       rt4d_baseband_hw_ready() && !rt4d_dmr_active_key_type() && local_dmr_tx_hz;
}

// Check the numeric target before each handoff. The channel command alone uses packed digits.
bool rt4d_local_dmr_start_allowed(uint8_t call_type, uint32_t call_id)
{
	return local_dmr_starting && tx_keyed && local_dmr_ready() && call_id && call_id == dmr_last_call_id &&
	       call_type == dmr_last_call_type && local_voice_ready();
}

#endif
static void tx_off(void);

// High-level stock-DMR PTT call control (hal_radio_t.dmr_tx_start/dmr_tx_stop): V5.2 0x06 start/stop.
static bool dmr_tx_start(bool group, uint32_t dst_id)
{
#if RT4D_P25_PAIRED_DIAG
	return false;
#endif
#if RT4D_LOCAL_PTT
	if (!tx_keyed || !local_dmr_ready() || !local_voice_ready() || !dst_id ||
	    dst_id != dmr_last_call_id || (group ? 2u : 1u) != dmr_last_call_type) return false;
	#if RT4D_FIELD_P25_RX
 TRACE_KEY(7,rt4d_local_ptt_held()); field_hist[0]++; uint32_t started_ms=hal_millis();
#endif
 local_dmr_starting = true;
	bool started = rt4d_dmr_send_call_v52(true, dmr_last_call_type, dmr_last_call_id);
	local_dmr_starting = false;
#if RT4D_FIELD_P25_RX
 TRACE_KEY(8,started); field_hist[1]+=started; field_hist[2]=started?1:rt4d_baseband_call_rejected()?2:3;
 diag_bench_put32(field_hist+4,hal_millis()-started_ms);
#endif
 if (started) return true;
#elif defined(RT4D_PCM_RX_ONLY)
	return false;
#else
	#if defined(RT4D_FIELD_NO_VECTORS)
	#ifdef RT4D_K1_MAINTENANCE_ONLY
	if (!rt4d_local_ptt_held()) return false;
#endif
	if (!stock_tx_owner || !tx_keyed || !rt4d_rf_hf_owned() || rt4d_host_enabled() ||
	    !dst_id || dst_id != dmr_last_call_id || dmr_last_call_type != (group ? 2u : 1u)) return false;
#endif
	if (!dmr_on || !dmr_channel_ok) {
		return false;
	}
	// Voice policy: an AES channel needs the AES-256 key acknowledged in the module; a clear channel needs
	// an acknowledged clear (0). UNKNOWN/legacy key states refuse TX rather than risk clear/encrypted leak.
	uint8_t key_type = rt4d_dmr_active_key_type();
	if (dmr_channel_encrypted ? key_type != RT4D_DMR_KEY_AES256 : key_type != 0u) {
		return false;
	}
	dmr_last_call_type = (uint8_t)(group ? 2u : 1u);
	dmr_last_call_id = dst_id != 0u ? dst_id : 1u;
	if (rt4d_dmr_send_call_v52(true, dmr_last_call_type, dmr_last_call_id)) return true;
#endif
	// An explicitly refused start leaves RX usable. With no reply, the
	// module might have accepted the start and still owns all three pins.
	if (!rt4d_baseband_call_rejected() || !rt4d_baseband_hw_ready()) dmr_session_fault();
	return false;
}

static void dmr_tx_stop(void)
{
#if defined(RT4D_PCM_RX_ONLY) && !RT4D_LOCAL_PTT
	return;
#endif
	if (dmr_on) {
#if RT4D_FIELD_P25_RX
  TRACE_KEY(9,rt4d_local_ptt_held());  uint32_t start=hal_millis();
#endif
  bool ok=rt4d_dmr_send_call_v52(false,dmr_last_call_type,dmr_last_call_id);
#if RT4D_FIELD_P25_RX
  TRACE_KEY(10,ok);  field_hist[8]++;field_hist[9]+=ok;diag_bench_put32(field_hist+12,hal_millis()-start);
#endif
  if (!ok) dmr_session_fault();
 }
}

static bool rx(uint32_t hz, radio_bw_t bw, const subtone_t *rx_tone)
{
	if (!ready || !in_band(hz)) {
		return false;
	}
	rt4d_af_mute(true);	// keep the speaker shut through the retune; core audio() reopens it for open squelch/calls
	// Retunes preserve the selected analog or modem input.
	rt4d_audio_set(audio_route_digital());
	rx_bw = bw;
	rx_subtone = rx_tone != NULL ? *rx_tone : (subtone_t){0};
	if (rt4d_rf_hf_owned()) {
		hear_all_audio = false;
		rx_hz = hz;
		rx_on = true;
		return true;
	}
	bk4819_analog_mode(&dev);
	bk4819_set_freq(&dev, hz);
	// The stock's receive power word and its two-step state entry
	bk4819_write(&dev, 0x37, 0x1F0F);
	bk4819_write(&dev, 0x30, 0x0200);
	if (rx_tone != NULL && rx_tone->type != TONE_NONE) {
		bk4819_set_rx_tone(&dev, (bk4819_tone_t)rx_tone->type, rx_tone->value);
	} else {
		bk4819_set_rx_tone(&dev, BK4819_TONE_NONE, 0);
	}
	bk4819_set_bandwidth(&dev, bw == RADIO_BW_25K ? BK4819_BW_25K : BK4819_BW_12K5);
	// The stock's FM audio-on: set_af(1) = 0x6140. Bit 1 is the mute bit
	// (AF_MUTE is 0x6042), so 0x6142 leaves the audio muted.
	bk4819_set_state(&dev, BK4819_STATE_RX);
	// The chip drops the AF word across the RX transition on the first entry;
	// writing it again after the state change is what a second tune was doing.
	hal_delay_ms(5);
	bk4819_write(&dev, BK4819_REG_AF, rx_volume == 1u ? BK4819_AF_MUTE : 0x6140u);
	rx_hz = hz;
	rx_on = true;
	// A direct retune (P25 trunk grant) bypasses the core's tune/outputs transition: keep an active PCM speaker
	// route open when the retune itself should not silence it.
	if (!tx_keyed && (pcm_speaker_route || core_audio_open)) {
		rt4d_af_mute(false);
	}
	return true;
}

// A programmed air channel shares the DMR board mode. Its rx() precedes
// open_air(), so the requested tune may have arrived while the HF still
// owned the pins. VFO re-acquisition also needs a tuned analog receiver.
static void dmr_bus_leave(void)
{
	if (!rt4d_rf_hf_owned()) return;
	rt4d_baseband_power_off();
	if (rx_on) {
		(void)rx(rx_hz, rx_bw, &rx_subtone);
		rt4d_af_mute(true);
	}
}

static bool tx(uint32_t hz, radio_bw_t bw, uint8_t power, const subtone_t *tx_tone)
{
#if RT4D_AIR_TX_STAGE_DIAG
	if (rt4d_air_open()) rt4d_air_tx_stage = RT4D_AIR_TX_BOARD;
#endif
#if RT4D_P25_PAIRED_DIAG
	return false;
#endif
#if defined(RT4D_PCM_RX_ONLY) && !RT4D_LOCAL_PTT
	return false;
#endif
	if (!ready || !in_band(hz)) {
		return false;
	}
#if defined(RT4D_FIELD_NO_VECTORS) && !RT4D_LOCAL_PTT
	if (tx_keyed || rt4d_host_enabled() || rt4d_sim_active()) return false;
#ifdef RT4D_K1_MAINTENANCE_ONLY
	if (!rt4d_local_ptt_held()) return false;
#endif
	if (rt4d_rf_hf_owned() || dmr_on || dmr_monitor_on) {
		// Stock DMR keys only through dmr_tx_start. Never prepare analog TX here.
		if (!rt4d_rf_hf_owned() || !dmr_on || !dmr_monitor_on || !dmr_channel_ok ||
		    dmr_setup_failed || !rt4d_baseband_hw_ready() || hz != stock_tx_hz) return false;
		rt4d_af_mute(true);
		at32_pin_write(GPIOF, AT32_PIN(8), false);
		stock_tx_owner = tx_keyed = true;
		return true;
	}
#endif
#if RT4D_LOCAL_PTT
	if (tx_keyed || !local_voice_ready()) return false;
	#if RT4D_FIELD_P25_TX
    // DMR owns the RF bus. The conventional P25 provider instead requires
    // controller tuning, with its own microphone and symbol stream.
    bool air_key=rt4d_air_open();
    if (air_key) {
        radio_get_channel_profile(&diag_bench_ch);
        if (analog_path || dmr_on || dmr_monitor_on || rx_hz!=hz || rt4d_rf_hf_owned() ||
            !rt4d_baseband_hw_ready() || diag_bench_ch.mode!=RADIO_MODE_P25 ||
            diag_bench_ch.rx_only || diag_bench_ch.tx_hz!=hz || diag_bench_ch.rx_hz!=hz)
            return false;
    }
    if (!analog_path && !air_key) {
#else
    if (!analog_path) {
#endif
        // Stock DMR arms here. Only the following call-start may key the HF6853.
		if (!local_dmr_ready() || hz != local_dmr_tx_hz) return false;
        rt4d_af_mute(true);
        at32_pin_write(GPIOF, AT32_PIN(8), false); // preserve baseline TX route
		tx_keyed = true;
		return true;
	}
	#if RT4D_FIELD_P25_RX
 TRACE_KEY(11,rt4d_local_ptt_held()); field_hist[10]++;
#endif
 if (dmr_on || dmr_monitor_on || rt4d_rf_hf_owned()) return false;
#if RT4D_FIELD_P25_RX
 field_hist[11]++;
#endif
#endif
#if CONFIG_AIR
	if (vfo_auto_started && !vfo_air_auto)
#else
	if (vfo_auto_started)
#endif
	{
		rt4d_vfo_auto_stop(&vfo_auto);
        vfo_auto_started = false;
        vfo_auto_paused = true;
#if RT4D_LOCAL_PTT
        if (!local_voice_ready() || rt4d_rf_hf_owned()) return false;
#endif
		rt4d_rx_audio();
	}
	#if RT4D_FIELD_P25_TX
    p25_carrier=air_key;
#endif
#if defined(RT4D_K1_MAINTENANCE_ONLY) && CONFIG_AIR && !RT4D_FIELD_P25_TX
	// P25 and both NXDN rates prime the provider before key_tx.
	// Never fall through to the analog microphone on an empty session.
	bool air_key = rt4d_air_open();
	if (rt4d_rf_hf_owned() || !rt4d_local_ptt_held()) return false;
	if (air_key && !rt4d_air_tx_preflight()) return false;
#endif
    tx_keyed = true;
    rt4d_af_mute(true); // speaker stays shut through transmit; core reopens it at receive if squelch opens
	#if RT4D_FIELD_P25_TX || (defined(RT4D_K1_MAINTENANCE_ONLY) && CONFIG_AIR)
    // U504 selects modem modulation, U505 routes MIC to the digital input.
    rt4d_audio_set(air_key);
    if (air_key) at32_pin_write(GPIOF, AT32_PIN(8), true);
#else
    rt4d_audio_set(false);
#endif
    bk4819_set_bandwidth(&dev, bw == RADIO_BW_25K ? BK4819_BW_25K : BK4819_BW_12K5);
	if (tx_tone != NULL && tx_tone->type != TONE_NONE) {
		bk4819_tx_prepare(&dev, (bk4819_tone_t)tx_tone->type, tx_tone->value);
	} else {
		bk4819_tx_prepare(&dev, BK4819_TONE_NONE, 0);
	}
	(void)power;	// FM uses the fixed level from analog_init() until calibration.
	// The stock's transmit audio path: AF source 0, the microphone on (0x31 bit 2), the modulator's audio word.
	bk4819_write(&dev, 0x47, 0x6040);
	bk4819_write(&dev, 0x31, (uint16_t)(bk4819_read(&dev, 0x31) | 0x0004u));
	bk4819_write(&dev, 0x28, 0x6B38);
	// The stock's keying sequence: the transmit power word, the sub-audio detector thresholds, the state word 0x0200,
	// then the transmit state. This radio uses the LO's carrier stage (0xC1FE), not the main transmitter (0xC3FE);
	// with a tone it is 0xC3FA instead.
	bk4819_set_freq(&dev, hz);
	bk4819_write(&dev, 0x37, 0x1D0F);
	hal_delay_ms(10);
	bk4819_write(&dev, 0x52, 0x028F);
	bk4819_write(&dev, 0x30, 0x0200);
#if RT4D_LOCAL_PTT || defined(RT4D_K1_MAINTENANCE_ONLY)
	// The contact may have opened during the power-up delay.
#if RT4D_LOCAL_PTT
	if (!local_voice_ready()) {
#else
	if (!rt4d_local_ptt_held()) {
#endif
		tx_off();
		return false;
	}
#endif
	bk4819_write(&dev, 0x30, tx_tone != NULL && tx_tone->type != TONE_NONE ? 0xC3FA : 0xC1FE);
	// rx_on stays true: the last receive set-up is still valid, and tx_off()
	// restores it. Clearing it here skipped the whole restore.
	return true;
}

static void tx_off(void)
{
	if (!ready) {
		return;
	}
	tx_keyed = false;
#if defined(RT4D_FIELD_NO_VECTORS) && !RT4D_LOCAL_PTT
	if (stock_tx_owner || rt4d_rf_hf_owned()) {
		stock_tx_owner = false;
		rt4d_af_mute(true);
		return;
	}
#endif
#if RT4D_LOCAL_PTT
	if ((!analog_path
#if RT4D_FIELD_P25_TX
        && !p25_carrier
#endif
        ) || rt4d_rf_hf_owned()) {
        // Call-stop (or modem shutdown on failure) already ended the transmission.
		rt4d_af_mute(true);
		return;
	}
#endif
	#if RT4D_FIELD_P25_TX
    p25_carrier=false;
#endif
    bk4819_tx_end(&dev);
	rt4d_af_mute(true);	// stay muted until the core's audio() decides whether receive audio should play
	bk4819_write(&dev, 0x31, (uint16_t)(bk4819_read(&dev, 0x31) & ~0x0004u));	// microphone off
	if (rx_on && rx_hz != 0) {
		rt4d_audio_set(audio_route_digital());
		bk4819_set_freq(&dev, rx_hz);
		bk4819_set_state(&dev, BK4819_STATE_RX);
		hal_delay_ms(5);
		bk4819_write(&dev, BK4819_REG_AF, rx_volume == 1u ? BK4819_AF_MUTE : 0x6140u);
		if (vfo_auto_paused && vfo_auto_ensure_init()) {
			rt4d_vfo_auto_event_t ev;
			uint32_t now = hal_millis();
			rt4d_vfo_auto_tune(&vfo_auto, rx_hz, now, &ev);
			vfo_auto_started = true;
			vfo_auto_paused = false;
			vfo_auto_hz = rx_hz;
			now = hal_millis();
			vfo_rate_rearm(now);
			rt4d_vfo_auto_after_block(&vfo_auto, now);
		}
	}
}

static void rx_open(bool on)
{
	(void)on;	// no separate receive gate on this board yet
}

static void audio(bool on);

static void speaker_mute(bool mute)
{
	rt4d_speaker_muted = mute;
	audio(core_audio_open);
}

static bool rx_am(uint32_t hz, radio_bw_t bw)
{
	(void)hz; (void)bw;
	return false;	// AM receive is not wired
}

static void rx_sleep(bool sleep)
{
	(void)sleep;
}

static bool tx_dtmf(char digit)
{
	(void)digit;
	return false;
}

static bool tx_tail(bool on)
{
	(void)on;
	return false;
}

#if RT4D_IDLE_WATCH
static bool vfo_dmr_watch_active(void)
{
	return vfo_auto_started && !rt4d_sim_active() &&
	       (vfo_auto.state == RT4D_VFO_AUTO_LOCK_DMR ||
		(vfo_auto.state == RT4D_VFO_AUTO_ACQUIRE && vfo_auto.dmr_watch));
}
#endif

static void audio(bool on)
{
#if CONFIG_RT4D_VFO_DUAL12
	// A finished FM reception cannot vouch for the next carrier.
	if (!on && core_audio_open) vfo_auto.analog_votes = 0;
#endif
	core_audio_open = on;
	if (hear_all_gate()) return;
#if RT4D_MIXED_CHANNEL_RX && CONFIG_NXDN
	if (!dmr_on && rt4d_air_open() && radio_nxdn_running()) {
		media_dac(on && rt4d_hf_voice_board_last_frame_ok());
		return;
	}
#endif
	if (tx_keyed) {
		on = false;	// never open the speaker while the transmitter is keyed
	} else {
#if RT4D_IDLE_WATCH
		if (vfo_dmr_watch_active())
			on = dmr_on && dmr_monitor_on && rt4d_watch_voice() == WATCH_START;
		else
#endif
		if (rt4d_dmr_rx_route_speaker_hold(&dmr_rx_route)) {
			on = true;	// normal VFO-auto DMR RX: HF6853 owns audio while the route is active
		}
		if (pcm_speaker_route) {
			on = true;	// P25/NXDN PCM speaker route owns PA2 until speaker_pcm(false)
		}
#if defined(RT4D_K1_UPDATE)
		if (diag_dmr_audio_force) {
			on = true;	// diag bench: HF6853 plays the DMR call itself; core has no DMR call state
		}
#endif
		if (dmr_setup_failed && !dmr_on) {
			on = false;	// a failed stock-DMR channel has no call audio to play
		}
#if YSF_D107_RX
		if (ysf_samples) on = ysf_audible;
#endif
	}
	rt4d_af_mute(!on);
}

static void volume(uint8_t percent)
{
	// The stock audio curve for this BK4819: 16 steps, 3 dB each, step 16 the
	// stock top (0 dB, 0xB3FF) and step 1 -45 dB; step 0 mute. The RT-4D's
	// amplifier is quieter than the reference board's and the core defaults to step 8
	// (-24 dB), so floor the range at -12 dB to keep the default audible.
	// The physical VR500 knob remains the main loudness control.
	if (percent > 100) {
		percent = 100;
	}
	unsigned step = rt4d_volume_step(percent);
	rx_volume = step ? percent + 1u : 1u;
	hear_all_gate();
	if (rt4d_rf_hf_owned()) return;
	if (step == 0) {
		bk4819_write(&dev, BK4819_REG_AF, BK4819_AF_MUTE);
		return;
	}
	int db = rt4d_volume_db((int)step);
	bk4819_write(&dev, BK4819_REG_AF, 0x6140u);
	bk4819_set_af_level_db(&dev, 15, db);
}

#if defined(RT4D_DIAG)
static uint16_t battery_mv_diag(void);
#endif

#if defined(RT4D_DIAG)
static uint16_t battery_mv_diag(void)
{
	uint32_t c = at32_adc_read(20);
	return (uint16_t)(c * 3300u / 4095u * 347u / 47u);
}
#endif

// Reconcile a profile applied either here or by the controller's deferred
// tick. Pass reverted selections through so they cancel a pending switch.
static void vfo_auto_profile_change(uint8_t profile, uint32_t *now_ms, rt4d_vfo_auto_event_t *ev)
{
#if CONFIG_RT4D_VFO_DUAL12
	// Profile polling waits until the core parks the existing air receiver.
	if ((vfo_auto.state == RT4D_VFO_AUTO_LOCK_P25 || vfo_auto.state == RT4D_VFO_AUTO_LOCK_NXDN) &&
	    rt4d_air_open()) profile = vfo_auto.profile;
#endif
	if (vfo_auto.state == RT4D_VFO_AUTO_LOCK_DMR &&
	    (dmr_rx_route.call_active
#if RT4D_IDLE_WATCH
	     || (dmr_monitor_on && rt4d_watch_voice() == WATCH_START)
#endif
	     )) profile = vfo_auto.profile;
	(void)rt4d_vfo_auto_set_profile(&vfo_auto, profile, *now_ms, ev);
	profile = vfo_auto.profile;
	if (vfo_auto_cfg.profile != profile) {
		vfo_notice_clear();
#if CONFIG_RT4D_VFO_DUAL12
		if (!rt4d_sim_active() && !rt4d_air_open() && !dmr_on) {
			vfo_stop_cal_rx(NULL);
			vfo_auto.cal_failed = false;
			vfo_auto.cal_retry = !vfo_start_cal_rx(NULL);
		}
#endif
		vfo_auto_cfg.profile = profile;
		*now_ms = hal_millis();
		vfo_rate_rearm(*now_ms);
		rt4d_vfo_auto_after_block(&vfo_auto, *now_ms);
	}
}

#if defined(RT4D_HOST_TEST)
// Host-only seam: initialize a locked-DMR controller and invoke the same production profile-change
// helper used by vfo_auto_service(); callbacks and hal_millis are supplied by the host test.
void rt4d_host_test_vfo_profile_reset(uint8_t profile, uint32_t now_ms)
{
	vfo_auto_cfg.profile = mode_profile_normalize(profile);
	vfo_auto_cfg.rate_hz = RT4D_VFO_AUTO_RATE_DEFAULT;
	vfo_auto_started = true;
	vfo_auto_paused = false;
	vfo_auto_hz = 145500000u;
	vfo_rate_rearm(now_ms);
	if (vfo_auto_ensure_init()) {
		rt4d_vfo_auto_tune(&vfo_auto, vfo_auto_hz, now_ms, &(rt4d_vfo_auto_event_t){0});
		vfo_auto.state = RT4D_VFO_AUTO_LOCK_DMR;
		vfo_auto.tune_ms = now_ms;
	}
}

uint32_t rt4d_host_test_vfo_profile_change(uint8_t profile, uint32_t *now_ms,
					   uint32_t *rate_ms, uint32_t *tune_ms)
{
	rt4d_vfo_auto_event_t ev;
	memset(&ev, 0, sizeof(ev));
	vfo_auto_profile_change(profile, now_ms, &ev);
	if (rate_ms != NULL) *rate_ms = vfo_rate_ms;
	if (tune_ms != NULL) *tune_ms = vfo_auto.tune_ms;
	return ev.events;
}
#endif

#if RT4D_MIXED_CHANNEL_RX
// A sign-sliced D106 handoff loses the preceding D-STAR header. Test
// correlated openers on the idle decoder before changing audio or mode.
// Only the trial borrows scratch; leave the FIFO and original ring intact
// so the admitted decoder can resume at the same nibble under its budget.
static uint16_t vfo_dstar_header(const uint8_t *data)
{
	size_t pos = 0;
	while ((pos = dstar_d107_scan(ds_probe, data, pos, RT4D_D107_BYTES))) {
		if (m17_mem_borrowed || !mode_ctrl_ensure_init() || mode_ctl.active_mode != MODE_PACK_ID_NONE ||
		    mode_ctrl_busy(NULL)) continue;
		if (rt4d_dstar_confirm(&mode_ctl.dstar, ds_probe)) return (uint16_t)((pos+1)/2);
	}
	return 0;
}
#endif

__attribute__((noinline)) static void vfo_auto_service(radio_status_t *st)
{
	(void)st;
	// A hardware TX owns the route. RX watchdogs and profile reconciliation
	// resume once the normal release path has returned the transmitter.
	if (!vfo_auto_started || tx_keyed) {
		return;
	}
	uint32_t now = hal_millis();
#if CONFIG_RT4D_VFO_DUAL12
	// A confirmed audible FM call owns RX until the squelch closes.
	// Two votes enable fallback; the fallback flag alone is provisional.
	if (vfo_auto.state == RT4D_VFO_AUTO_ACQUIRE && !vfo_auto_paused &&
	    !vfo_auto.dmr_watch && vfo_auto.analog_votes >= 2u && core_audio_open &&
	    !dmr_on && !rt4d_air_open() && !rt4d_sim_active()) {
		vfo_auto.pending_native = 0;
		vfo_auto.last_samples_ms = now - 61u;
		bool gap;
		while (rt4d_vfo_sample_peek(&gap)) rt4d_vfo_sample_consume();
#if CONFIG_DSTAR_D107
		if (!rt4d_d107_owned())
#endif
		rt4d_baseband_rx_flush();
		return;
	}
#endif
	uint8_t frame[RT4D_TAP_BYTES];
	rt4d_vfo_auto_event_t ev;
	// The stored profile remains live. A receiver may defer its application.
	vfo_auto_profile_change((uint8_t)SETTINGS_FIELD(mode_profile), &now, &ev);
	uint8_t profile = vfo_auto.profile;
	uint32_t feed_events = 0u;
#if CONFIG_RT4D_VFO_DUAL12
	bool live = !rt4d_sim_active();
	bool can_acquire = !vfo_auto_paused && !dmr_on && !rt4d_air_open();
	bool sampling = live && mode_profile_allows_baseline(profile) &&
			vfo_auto.state == RT4D_VFO_AUTO_ACQUIRE;
	if (sampling && can_acquire) {
		// The FM callback restored analog AF. Keep it while squelch
		// is closed too: audio(true) only unmutes the amplifier.
		if (!vfo_auto.fm_fallback) rt4d_audio_set(true);
		bool gap = false;
		const uint8_t *data = rt4d_vfo_sample_peek(&gap);
		// Break continuity before applying a decision from the previous poll.
		if (!gap) feed_events = rt4d_vfo_auto_handoff(&vfo_auto, now, &ev);
		while (!feed_events && data) {
#if defined(RT4D_K1_UPDATE) && !defined(RT4D_FIELD_NO_VECTORS)
			++vfo_samples_consumed;
			if (gap) ++vfo_sample_gaps;
#endif
#if RT4D_MIXED_CHANNEL_RX
			bool reset = gap || !vfo_auto.last_samples_ms || now - vfo_auto.last_samples_ms > 60u;
			rt4d_auto_probe_t *scan = mode_profile_allows_extended(profile) ?
				radio_p25_idle_scan(sizeof(*scan), &reset) : NULL;
			if (scan && reset) memset(&scan->fast, 0, sizeof scan->fast);
			feed_events = rt4d_vfo_auto_samples_save(&vfo_auto, data, gap, now, &ev,
								  scan ? &scan->fast : NULL);
			ds_probe = scan ? &scan->dstar : NULL;
			if (ds_probe && (reset || feed_events)) dstar_d107_reset(&ds_probe->ring, NULL);
			if (ds_probe && !feed_events && (ds_offset = vfo_dstar_header(data))) {
				vfo_auto.pending_native = RT4D_VFO_MODE_DSTAR;
				feed_events = rt4d_vfo_auto_handoff(&vfo_auto, now, &ev);
				ds_offset = 0;
				ds_probe = NULL;
				if (feed_events & RT4D_VFO_AUTO_EV_LOCK_DSTAR)
					vfo_notice_note(ev.mode, now);
				break;
			}
			ds_probe = NULL;
#else
			feed_events = rt4d_vfo_auto_samples(&vfo_auto, data, gap, now, &ev);
#endif
			rt4d_vfo_sample_consume();
			if (!feed_events) data = rt4d_vfo_sample_peek(&gap);
		}
		if (feed_events & RT4D_VFO_AUTO_EV_FM_FALLBACK) {
			vfo_notice_clear();
#if CONFIG_VFO_DMR_WATCH
			st->vfo_fm_observed = true;
#endif
		}
		if (feed_events & (RT4D_VFO_AUTO_EV_LOCK_DMR | RT4D_VFO_AUTO_EV_LOCK_P25 |
				   RT4D_VFO_AUTO_EV_LOCK_NXDN | RT4D_VFO_AUTO_EV_DETECT))
			vfo_notice_note(ev.mode, now);
	}
	// The Radio 2 profile uses hard symbols and needs the same one-shot
	// recovery as the discriminator profiles. Do not interrupt a receiver.
	if (vfo_auto.cal_retry && live && can_acquire && !feed_events && !core_audio_open &&
	    !rt4d_baseband_passthrough_active() && !rt4d_baseband_sniff_active())
		(void)rt4d_vfo_auto_retry_cal(&vfo_auto, now);
#endif
	// Keep records queued after NXDN confirmation for the asynchronous air session.
	rt4d_d106_result_t record;
	while (
#if CONFIG_RT4D_VFO_DUAL12
	       !sampling && vfo_auto.state != RT4D_VFO_AUTO_LOCK_P25 &&
#endif
#if RT4D_NXDN_VFO_HISTORY
	       rt4d_vfo_auto_state(&vfo_auto) != RT4D_VFO_AUTO_LOCK_NXDN &&
#endif
	       (record = rt4d_baseband_rx_pop(frame)) != RT4D_D106_EMPTY) {
		if (record == RT4D_D106_GAP) {
			rt4d_vfo_auto_hard_gap(&vfo_auto);
#if CONFIG_MODE_PACK
			if (mode_ctl_inited && !m17_mem_borrowed) mode_control_hard_gap(&mode_ctl);
#endif
		}
#if defined(RT4D_DIAG)
		diag_tap_frames++;
#endif
		uint16_t nsyms = vfo_auto_cfg.rate_hz == 2400u ? 72u : (uint16_t)(RT4D_TAP_BYTES * 4u);
#if CONFIG_MODE_PACK
		uint64_t previous_signs = vfo_auto.detect.gmsk_reg;
#endif
		uint32_t dmask = rt4d_vfo_auto_feed(&vfo_auto, frame, nsyms, now, &ev);
		feed_events |= dmask;
#if CONFIG_MODE_PACK
#if defined(RT4D_M17_LEAN) && RT4D_M17_LEAN
		// Feed the same D1 06 hard-dibit records to the active M17 stream/voice path.
		if (m17_svc_inited && m17_svc.ready && m17_svc.active &&
		    rt4d_vfo_auto_mode(&vfo_auto) == RT4D_VFO_MODE_M17) {
			if (record == RT4D_D106_GAP) radio2_m17_gap(&m17_svc);
#if RT4D_VFO_R2_WATCH
			// The lock sync follows the link setup. Recover its earlier records once.
			if ((dmask & RT4D_VFO_AUTO_EV_LOCK_M17) && vfo_auto.history_bytes)
				(void)radio2_m17_push_dibits(&m17_svc, vfo_auto.history,
							    vfo_auto.history_bytes * 4u, now);
#endif
			rt4d_m17_record(&m17_svc, frame, nsyms, now);
		}
#endif
#if YSF_MODEM_SINK
		if (mode_ctl_inited && !m17_mem_borrowed && mode_ctl.ready &&
		    mode_control_active_mode(&mode_ctl) == MODE_PACK_ID_YSF &&
		    rt4d_vfo_auto_mode(&vfo_auto) == RT4D_VFO_MODE_YSF) {
			if ((dmask & RT4D_VFO_AUTO_EV_LOCK_YSF) && vfo_auto.history_bytes) {
				// Replay only earlier chunks. The lock chunk follows once below.
				(void)mode_control_feed(&mode_ctl, RADIO_MODE_YSF, vfo_auto.history,
							vfo_auto.history_bytes * 4u);
			}
			size_t accepted = mode_control_feed(&mode_ctl, RADIO_MODE_YSF, frame, nsyms);
			rt4d_audio_hal_r2_record(&mode_ctl.ysf, accepted);
		}
#endif
		// Feed the same D1 06 hard-dibit records to the active D-STAR MBE2400 decoder.
		if (mode_ctl_inited && !m17_mem_borrowed && mode_ctl.ready &&
		    mode_control_active_mode(&mode_ctl) == MODE_PACK_ID_DSTAR &&
		    rt4d_vfo_auto_mode(&vfo_auto) == RT4D_VFO_MODE_DSTAR) {
			if (dmask & RT4D_VFO_AUTO_EV_LOCK_DSTAR) {
				dstar_stream_rx_handoff(&mode_ctl.dstar.rx.stream, previous_signs,
						       vfo_auto.detect.sym_pos > nsyms, vfo_auto.detect.dstar_inverted);
			}
			size_t accepted = mode_control_feed(&mode_ctl, RADIO_MODE_DSTAR, frame, nsyms);
			rt4d_audio_hal_r2_record(&mode_ctl.dstar, accepted);
		}
#endif
		if ((dmask & (RT4D_VFO_AUTO_EV_DETECT | RT4D_VFO_AUTO_EV_LOCK_DMR | RT4D_VFO_AUTO_EV_LOCK_P25 |
			      RT4D_VFO_AUTO_EV_LOCK_NXDN | RT4D_VFO_AUTO_EV_LOCK_YSF | RT4D_VFO_AUTO_EV_LOCK_M17 |
			      RT4D_VFO_AUTO_EV_LOCK_DSTAR | RT4D_VFO_AUTO_EV_SYNC)) != 0u) {
			vfo_notice_note(ev.mode, now);
		}
#if defined(RT4D_DIAG)
		if ((dmask & RT4D_VFO_AUTO_EV_LOCK_DMR) != 0u) {
			diag_dmr_locks++;
		}
#else
		(void)dmask;
#endif
	}
#if CONFIG_AIR
	// Drain the current rate before deciding to switch. The last queued record can confirm a lock.
	// The on-chip simulator sets its own rate.
	if (
#if CONFIG_RT4D_VFO_DUAL12
	    !sampling &&
#endif
	    !rt4d_sim_active() && rt4d_vfo_auto_rate_due(&vfo_auto, now - vfo_rate_ms)) {
		bool to2400 = !vfo_rate_2400;
		rt4d_air_calibration_stop();
		bool started = rt4d_air_calibration_start(to2400);
		// Calibration stop/start can block on HF boot/ACK timeouts. Timestamp the
		// actual completion so the 800 ms alternation cannot fire immediately and
		// starve the 4800 sym/s window; commit the logical rate only on success.
		now = hal_millis();
		vfo_rate_ms = now;
		bool restored = false;
		if (!started) {
			// Failed rate switch: restore the previous working stream; retry next window.
			// The restore start can block too, so refresh the rate window after it.
			restored = rt4d_air_calibration_start(vfo_rate_2400);
			now = hal_millis();
			vfo_rate_ms = now;
		}
		// This is still the same acquisition. Restarting the 1000 ms FM
		// dwell at every 800 ms rate change would keep FM muted forever.
		if (started) {
			vfo_rate_2400 = to2400;
			vfo_auto_cfg.rate_hz = to2400 ? 2400u : RT4D_VFO_AUTO_RATE_DEFAULT;
			while (rt4d_baseband_rx_pop(frame)) {
			}
			if (rt4d_vfo_auto_fm_fallback(&vfo_auto)) {
				// Rate switch restarts calibration ownership; keep analog FM fallback selected.
				rt4d_rx_audio();
			}
			rt4d_vfo_auto_set_rate(&vfo_auto, vfo_auto_cfg.rate_hz, now, &ev);
		} else if (restored) {
			while (rt4d_baseband_rx_pop(frame)) {
			}
			if (rt4d_vfo_auto_fm_fallback(&vfo_auto)) {
				rt4d_rx_audio();
			}
		}
	}
#endif
	// DMR handoff inside the feed loop can block for HF6853 enter-gap/ACK time (tens..hundreds ms).
	// Refresh now before report/timeout/tick so stale pre-handoff time cannot wrap elapsed and expire
	// a fresh pending route prematurely; warm/cold baseband entry uses shared validated settle.
	now = hal_millis();
	if ((feed_events & (RT4D_VFO_AUTO_EV_LOCK_DMR | RT4D_VFO_AUTO_EV_LOCK_P25 | RT4D_VFO_AUTO_EV_LOCK_NXDN |
			    RT4D_VFO_AUTO_EV_LOCK_YSF | RT4D_VFO_AUTO_EV_LOCK_M17 | RT4D_VFO_AUTO_EV_LOCK_DSTAR |
			    RT4D_VFO_AUTO_EV_HANDOFF_FAIL | RT4D_VFO_AUTO_EV_DETECT)) != 0u) {
		rt4d_vfo_auto_after_block(&vfo_auto, now);
	}
	// A locked P25/NXDN handoff that never got an air session (failed baseband open or voice memory
	// borrow) would otherwise stay locked forever with the calibration stream stopped: re-arm after 1.5 s.
#if CONFIG_AIR
	uint8_t vstate = rt4d_vfo_auto_state(&vfo_auto);
	if (!rt4d_sim_active() && (vstate == RT4D_VFO_AUTO_LOCK_P25 || vstate == RT4D_VFO_AUTO_LOCK_NXDN) &&
	    !rt4d_air_open()) {
		if (vfo_air_missing_ms == 0u) {
			vfo_air_missing_ms = now != 0u ? now : 1u;
		} else if ((uint32_t)(now - vfo_air_missing_ms) >= 1500u) {
			vfo_air_missing_ms = 0u;
			(void)rt4d_vfo_auto_tune(&vfo_auto, vfo_auto_hz, now, &ev);
			now = hal_millis();
			vfo_rate_rearm(now);
			rt4d_vfo_auto_after_block(&vfo_auto, now);
		}
	} else {
		vfo_air_missing_ms = 0u;
	}
#endif
	// Normal stock-DMR call activity comes from the module's 0x62 monitor report uploads (a1=2), which
	// baseband_rt4d queues separately from command ACKs. Keep the digital audio route/speaker hold and refresh
	// the VFO hold only on accepted call reports; never guess activity from BK4819 RSSI/squelch.
	rt4d_bb_monitor_t mon;
	bool route_timed_out = false;
#if RT4D_IDLE_WATCH
	bool watch = vfo_auto.state == RT4D_VFO_AUTO_LOCK_DMR && !rt4d_sim_active();
	// A valid native start can outlast the monitor report timeout. The HF
	// does not send periodic progress during every accepted voice call.
	if (watch && dmr_monitor_on && rt4d_watch_voice() == WATCH_START)
		dmr_rx_route.last_report_ms = now;
#endif
	while (rt4d_baseband_monitor_pop(&mon)) {
		if (rt4d_dmr_rx_route_active(&dmr_rx_route)) {
			rt4d_dmr_rx_route_action_t ra = rt4d_dmr_rx_route_report(&dmr_rx_route, &mon, now);
			if (ra.timed_out) {
				route_timed_out = true;	// late report at/after 1500 ms boundary expired pending route
			}
			if (ra.activity) {
				rt4d_vfo_auto_activity(&vfo_auto, now);
			}
		}
	}
	// Missing/corrupted initial 0x62 report or monitor failure: recover instead of holding the DMR
	// route/speaker forever. Close the route, leave DMR (monitor off/audio closed) and re-arm auto.
#if RT4D_IDLE_WATCH
	if (watch && (!dmr_on || !dmr_monitor_on || !dmr_rx_route.active ||
		      rt4d_watch_voice() == WATCH_END ||
		      (dmr_rx_route.call_active && rt4d_watch_voice() != WATCH_START &&
		       now - dmr_rx_route.last_report_ms >= RT4D_DMR_RX_PENDING_TIMEOUT_MS)))
		route_timed_out = true;
#endif
	rt4d_dmr_rx_route_action_t route_tick = rt4d_dmr_rx_route_tick(&dmr_rx_route, now);
	if (route_tick.timed_out) {
		route_timed_out = true;
	}
	if (route_timed_out) {
		(void)rt4d_vfo_auto_tune(&vfo_auto, vfo_auto_hz, now, &ev);
#if RT4D_IDLE_WATCH
		vfo_auto.dmr_watch = watch;
#endif
		now = hal_millis();
		vfo_rate_rearm(now);
		rt4d_vfo_auto_after_block(&vfo_auto, now);
		vfo_notice_clear();
	}
	// Simulated DMR: the continuous synthetic symbol stream keeps the detected lock alive.
	if (rt4d_sim_mode() == RT4D_SIM_DMR && rt4d_vfo_auto_state(&vfo_auto) == RT4D_VFO_AUTO_LOCK_DMR) {
		rt4d_vfo_auto_activity(&vfo_auto, now);
	}
	uint32_t tmask = rt4d_vfo_auto_tick(&vfo_auto, now, &ev);
	if ((tmask & (RT4D_VFO_AUTO_EV_REARM | RT4D_VFO_AUTO_EV_HANDOFF_FAIL)) != 0u) {
		// Rearm performs leave/start_cal callbacks that can block through HF boot time.
		// Refresh both the 800 ms rate window and the controller's fresh dwell/hold clock.
		now = hal_millis();
		vfo_rate_rearm(now);
		rt4d_vfo_auto_after_block(&vfo_auto, now);
	}
#if RT4D_VFO_LEAVE_DEFERRAL
	if ((tmask & RT4D_VFO_AUTO_EV_RETUNE) != 0u) {
		vfo_auto_hz = ev.hz;
		now = hal_millis();
		vfo_rate_rearm(now);
		rt4d_vfo_auto_after_block(&vfo_auto, now);
	}
	if ((tmask & RT4D_VFO_AUTO_EV_STOPPED) != 0u) {
		vfo_auto_started = false;
		vfo_auto_paused = false;
		if (vfo_stop_restore_analog) {
			vfo_stop_restore_analog = false;
			rt4d_rx_audio();
		}
	}
#endif
#if defined(RT4D_DIAG)
	if ((tmask & RT4D_VFO_AUTO_EV_FM_FALLBACK) != 0u) {
		diag_fm_fallbacks++;
	}
#else
	(void)tmask;
#endif
}

#if defined(RT4D_K1_UPDATE) && !defined(RT4D_FIELD_NO_VECTORS)
static void diag_dmr_out(const char *s)
{
	for (; *s != 0; s++) {
		at32_uart_put(USART6, (uint8_t)*s);
	}
}

static bool diag_dmr_op_enter(void *ctx)
{
	(void)ctx;
	return rt4d_dmr_enter(0u, 0u);
}

static bool diag_dmr_op_key_clear(void *ctx)
{
	(void)ctx;
	return rt4d_dmr_key_clear();
}

static bool diag_dmr_op_freq(uint32_t hz, void *ctx)
{
	(void)ctx;
	return rt4d_dmr_send_freq_v52(hz, hz);
}

static bool diag_dmr_op_channel_v52(const rt4d_dmr_channel_v52_t *ch, void *ctx)
{
	(void)ctx;
	return rt4d_dmr_send_channel_v52(ch);
}

static bool diag_dmr_op_channel_rea(const rt4d_dmr_channel_t *ch, void *ctx)
{
	(void)ctx;
	return rt4d_dmr_apply_channel(ch);
}

static bool diag_dmr_op_own_id(uint32_t id, void *ctx)
{
	(void)ctx;
	return rt4d_dmr_send_own_id_v52(id);
}

static bool diag_dmr_op_monitor(bool enabled, bool rx_call, void *ctx)
{
	(void)ctx;
	return rt4d_dmr_monitor(enabled, rx_call);
}

static void diag_dmr_op_stop_tx(void *ctx)
{
	(void)ctx;
	if (diag_dmr_txed) {
		tx_off();
		diag_dmr_txed = false;
	}
}

static void diag_dmr_op_set_active(bool active, bool audio_force, void *ctx)
{
	(void)ctx;
	diag_dmr_on = active;
	diag_dmr_audio_force = audio_force;
}

static void diag_dmr_op_audio_digital(bool on, void *ctx)
{
	(void)ctx;
	rt4d_audio_set(on);
}

static void diag_dmr_op_audio_rx_analog(void *ctx)
{
	(void)ctx;
	rt4d_rx_audio();
}

static void diag_dmr_op_af_mute(bool mute, void *ctx)
{
	(void)ctx;
	rt4d_af_mute(mute);
}

static void diag_dmr_op_power_off(void *ctx)
{
	(void)ctx;
	rt4d_baseband_power_off();
}

static const rt4d_dmr_diag_ops_t diag_dmr_ops = {
	.enter = diag_dmr_op_enter,
	.key_clear = diag_dmr_op_key_clear,
	.send_freq = diag_dmr_op_freq,
	.send_channel_v52 = diag_dmr_op_channel_v52,
	.send_channel_rea = diag_dmr_op_channel_rea,
	.send_own_id = diag_dmr_op_own_id,
	.monitor = diag_dmr_op_monitor,
	.stop_tx = diag_dmr_op_stop_tx,
	.set_active = diag_dmr_op_set_active,
	.audio_digital = diag_dmr_op_audio_digital,
	.audio_rx_analog = diag_dmr_op_audio_rx_analog,
	.af_mute = diag_dmr_op_af_mute,
	.power_off = diag_dmr_op_power_off,
};

static void diag_dmr_apply(void)
{
	uint8_t op = diag_dmr_op, variant = diag_dmr_variant;
	uint32_t hz = diag_dmr_hz != 0u ? diag_dmr_hz : 145550000u;
	uint8_t cc = (uint8_t)(diag_dmr_cc & 0x0Fu);
	uint8_t slot = diag_dmr_slot != 0u ? diag_dmr_slot : 1u;
	uint8_t call_type = diag_dmr_call_type != 0u ? diag_dmr_call_type : 2u;
	uint32_t call_id = diag_dmr_call_id != 0u ? diag_dmr_call_id : 1u;
	char line[160];

	if (op == 0u) {
		if (diag_dmr_on && variant == 0u && diag_dmr_txed) {
			(void)rt4d_dmr_send_call_v52(false, call_type, call_id);
		}
		if (diag_dmr_on && variant != 0u) {
			(void)rt4d_dmr_leave();
		}
		if (diag_dmr_on) {
			(void)rt4d_dmr_key_clear();	// bench leave never leaves the module key for the next channel
		}
		dmr_channel_encrypted = false;
		if (diag_dmr_txed) {
			tx_off();
			diag_dmr_txed = false;
		}
		diag_dmr_audio_force = false;
		diag_dmr_on = false;
		rt4d_rx_audio();
		bool air = false;
#if CONFIG_AIR
		air = rt4d_air_open();
#endif
		if (!dmr_on && !air) {
			rt4d_baseband_power_off();
		}
		diag_dmr_out("#DMR leave\r\n");
		return;
	}
	if (op == 1u) {
		if (vfo_auto_started) {
			vfo_auto_stop(true);
		}
		// Direct diag entry: single ensure_init (bounded boot notice wait) + conditional first-boot 60 ms
		// settle, with no air-calibration/B0/B1/B5/BE prelude. 0x81 key-clear stays after entry (RX56).
		(void)dmr_baseband_start();
		dmr_channel_encrypted = false;
		bool air_open = false;
#if CONFIG_AIR
		air_open = rt4d_air_open();
#endif
		uint32_t own = (uint32_t)codeplug_dmr_id();
		if (own == 0u) {
			own = 3216746u;
		}
		rt4d_dmr_diag_cfg_t cfg = {
			.variant = variant,
			.hz = hz,
			.cc = cc,
			.slot = slot,
			.call_type = call_type,
			.call_id = call_id,
			.own_id = own,
			.already_active = diag_dmr_on || dmr_on,
			.keep_baseband = dmr_on || air_open,
		};
		rt4d_dmr_diag_result_t res;
		(void)rt4d_dmr_diag_configure(&cfg, &diag_dmr_ops, NULL, &res);
		// Honest diagnostics: f/ch/id/mon (or ch for REA) are local write/ACK results only; ch=1 never
		// proves chip acceptance or call state. enter=1 on a warm repeat means entry was already active
		// (redundant 0x25/57/45/48/4C skipped), not that a new enter command was sent. Any failed step
		// leaves diag inactive with the analog/FM route restored and muted.
		if (variant == 0u) {
			int n = snprintf(line, sizeof(line),
					 "#DMR v52 cfg f=%d ch=%d id=%d mon=%d hz=%u cc=%u slot=%u\r\n",
					 res.freq ? 1 : 0, res.channel ? 1 : 0, res.own_id ? 1 : 0,
					 res.monitor ? 1 : 0, (unsigned)hz, (unsigned)cc, (unsigned)slot);
			if (n > 0) {
				diag_dmr_out(line);
			}
		} else {
			int n = snprintf(line, sizeof(line),
					 "#DMR rea cfg enter=%d ch=%d mon=%d hz=%u cc=%u slot=%u\r\n",
					 res.enter ? 1 : 0, res.channel ? 1 : 0, res.monitor ? 1 : 0,
					 (unsigned)hz, (unsigned)cc, (unsigned)slot);
			if (n > 0) {
				diag_dmr_out(line);
			}
		}
		return;
	}
#ifndef RT4D_PCM_RX_ONLY
	if (op == 2u) {
		bool ok_tx = diag_dmr_txed;
		if (!ok_tx) {
			static const subtone_t no_tone = { TONE_NONE, 0 };
			ok_tx = tx(hz, RADIO_BW_12K5, 0, &no_tone);
			diag_dmr_txed = ok_tx;
		}
		bool ok_call;
		if (variant == 0u) {
			ok_call = rt4d_dmr_send_call_v52(true, call_type, call_id);
		} else {
			uint8_t rec[145];
			memset(rec, 0, sizeof(rec));
			ok_call = rt4d_dmr_key_up(1u, call_id, rec);
		}
		int n = snprintf(line, sizeof(line), "#DMR v%u start tx=%d call=%d id=%u\r\n",
				 variant == 0u ? 52u : 99u, ok_tx ? 1 : 0, ok_call ? 1 : 0, (unsigned)call_id);
		if (n > 0) {
			diag_dmr_out(line);
		}
		return;
	}
#endif
	if (op == 3u) {
		bool ok_call;
		if (variant == 0u) {
			ok_call = rt4d_dmr_send_call_v52(false, call_type, call_id);
		} else {
			ok_call = rt4d_dmr_leave();
		}
		if (diag_dmr_txed) {
			tx_off();
			diag_dmr_txed = false;
		}
		if (diag_dmr_on) {
			rt4d_audio_set(true);
			rt4d_af_mute(false);
		}
		int n = snprintf(line, sizeof(line), "#DMR v%u stop call=%d\r\n",
				 variant == 0u ? 52u : 99u, ok_call ? 1 : 0);
		if (n > 0) {
			diag_dmr_out(line);
		}
		return;
	}
	diag_dmr_out("#DMR badop\r\n");
}

// Never leave the analog FM path hijacked after a K1 bench session: when the host link releases
// (5 s idle) or is unplugged, restore the speaker/audio routing and stop any diag TX keying.
static void diag_dmr_cleanup(void)
{
	if (!diag_dmr_on && !diag_dmr_txed && !diag_dmr_audio_force) {
		return;
	}
	if (diag_dmr_txed) {
		tx_off();
		diag_dmr_txed = false;
	}
	diag_dmr_audio_force = false;
	diag_dmr_on = false;
	(void)rt4d_dmr_key_clear();	// never retain a bench key after the host link releases
	dmr_channel_encrypted = false;
	rt4d_rx_audio();
	rt4d_af_mute(true);
	bool air = false;
#if CONFIG_AIR
	air = rt4d_air_open();
#endif
	if (!dmr_on && !air) {
		rt4d_baseband_power_off();
	}
	diag_dmr_out("#DMR auto-leave\r\n");
}
#endif

#if CONFIG_DSTAR_D107
// A sample request alone can fail at the pack, transport or listener.
// Require the queue loan and the attached service, even between calls.
static uint8_t vfo_rx_open_mode(radio_status_t *st, uint32_t now)
{
	st->vfo_rx_audio_failed = st->vfo_rx_playing = st->vfo_rx_hint = false;
#if CONFIG_M17_VFO_RX
	if (m17_svc.active) {
		st->vfo_rx_audio_failed = rt4d_audio_hal_play_failed();
		st->vfo_rx_playing = m17_svc.playing;
		st->vfo_rx_hint = radio2_rx_hint_poll(&m17_svc.rx_hint, now);
		return RADIO_MODE_M17;
	}
#endif
	if (m17_mem_borrowed || !mode_ctl_inited) return 0;
	uint8_t active = mode_control_active_mode(&mode_ctl);
	if (!rt4d_d107_owned()) {
#if RT4D_MIXED_CHANNEL_RX
		if (active == MODE_PACK_ID_YSF && vfo_samples_active(RADIO_MODE_YSF, rx_hz)) {
			st->vfo_rx_audio_failed = mode_ctl.ysf.sink_failed;
			st->vfo_rx_playing = mode_ctl.ysf.sink_call && rt4d_hf_voice_board_last_frame_ok();
			return RADIO_MODE_YSF;
		}
		if (active != MODE_PACK_ID_DSTAR || !vfo_samples_active(RADIO_MODE_DSTAR, rx_hz)) return 0;
#else
		return 0;
#endif
	} else if (active == MODE_PACK_ID_DSTAR && (!ds_queue.active || !mode_ctl.dstar.sample_input)) return 0;
#if YSF_D107_RX
	if (active == MODE_PACK_ID_YSF && ysf_samples && mode_ctl.ysf.timed && !mode_ctl.ysf.sink_failed) {
		st->vfo_rx_playing = ysf_audible;
		return RADIO_MODE_YSF;
	}
#endif
	if (active == MODE_PACK_ID_DSTAR) {
		st->vfo_rx_audio_failed = rt4d_audio_hal_play_failed();
		st->vfo_rx_playing = mode_ctl.dstar.playing;
		st->vfo_rx_hint = radio2_rx_hint_poll(&mode_ctl.dstar.rx_hint, now);
		return RADIO_MODE_DSTAR;
	}
	return 0;
}
#endif

#if RT4D_MIXED_CHANNEL_RX
__attribute__((noinline)) static void media_refresh(const radio_status_t *st)
{
	// Timed YSF owns the DAC in radio_media_service. For native
	// D106 the status consumer can see playback after the HAL poll.
	if (st->vfo_rx_open == RADIO_MODE_YSF && !ysf_samples)
		media_dac(st->vfo_rx_playing && !st->vfo_rx_audio_failed);
	// The first acknowledged voice word can follow the core's open edge.
	if (core_audio_open && rt4d_air_open() && radio_nxdn_running())
		media_dac(rt4d_hf_voice_board_last_frame_ok());
}
#endif

#if RT4D_FIELD_YSF_TX
static bool ysf_ptt_capable(uint8_t mode)
{
	return mode_profile_allows_extended((uint8_t)SETTINGS_FIELD(mode_profile)) &&
	       rt4d_ysf_ptt_capable(rt4d_ysf_board_binding(), mode);
}

static bool ysf_ptt_start(uint8_t mode, uint32_t hz, uint8_t power)
{
	if (!ysf_ptt_capable(mode) || !rt4d_local_ptt_held() || hz != rx_hz ||
	    !rx_on || !analog_path || vfo_auto_started || tx_keyed ||
	    rt4d_host_enabled() || rt4d_bench_locked() || rt4d_sim_active() ||
	    rt4d_baseband_sniff_active() || rt4d_baseband_passthrough_active() ||
	    rt4d_rf_hf_owned() || m17_mem_borrowed || rt4d_air_open())
		return false;
	// Manual YSF RX has already borrowed the sector for its decoder.
	// End that receiver before requesting the single TX overlay loan.
	ysf_ptt_restore_rx = ysf_samples;
	if (ysf_ptt_restore_rx) vfo_samples_hook(RADIO_MODE_FM);
	if (ysf_samples || rt4d_d107_owned()) {
		ysf_ptt_resume_rx();
		return false;
	}
	const bool active = rt4d_ysf_ptt_down(&ysf_ptt, rt4d_ysf_board_binding(), hz, power);
	ysf_ptt_status = active ? 1 : -1;
	if (!active) ysf_ptt_resume_rx();
	return active;
}

static void ysf_ptt_end(bool abort)
{
	rt4d_ysf_ptt_end(&ysf_ptt, abort);
	if (!ysf_ptt.session) {
		ysf_ptt_status = 0;
		ysf_ptt_resume_rx();
	}
}

static int ysf_ptt_poll(void)
{
	return ysf_ptt_status;
}
#endif

static void status(radio_status_t *st)
{
#if RT4D_FIELD_YSF_TX
	if (ysf_ptt.session) return; // active modem and callback covered by media task
#endif
#if RT4D_P25_PAIRED_DIAG
	// The bench profile has one KISS consumer, on the task that applies
	// receive-mode changes. The host task still pumps the updater bridge.
	rt4d_host_poll();
#endif
#if RT4D_FIELD_P25_RX
 replay_step();
#endif
#if defined(RT4D_BB_TRACE)
	rt4d_baseband_trace_pump();
#endif
	// The RT-4D's stated default is squelch 3, at boot and again when the K1 host link releases (cable unplugged
	// or host idle): enforce it explicitly instead of relying on whatever a saved/host state left behind.
	static bool squelch_boot_done;
	if (!squelch_boot_done) {
		squelch_boot_done = true;
		radio_req_squelch_set(RADIO_SQUELCH_DEFAULT);
	}
	if (rt4d_host_idle_release(RT4D_K1_HOST_IDLE_MS)) {
#if !RT4D_K1_PULL || defined(RT4D_K1_UPDATE)
		radio_req_squelch_set(RADIO_SQUELCH_DEFAULT);
#endif
	}
	if (!rt4d_host_enabled()) {
#if defined(RT4D_K1_UPDATE)
#ifndef RT4D_FIELD_NO_VECTORS
		diag_dmr_cleanup();
		diag_bench_cleanup();
#endif
#endif
		rt4d_host_wake_poll();
	}
#if defined(RT4D_K1_UPDATE) && !defined(RT4D_FIELD_NO_VECTORS)
	else {
		diag_bench_service();
	}
#endif
	if (rt4d_baseband_passthrough_active()) {
		// The K1 bridge needs USART3 interrupts serviced within one byte time. The BK4819's
		// bit-banged 3-wire reads disable interrupts for hundreds of microseconds, so skip
		// all RF polling (and its critical sections) while the bridge owns the link. Keep
		// polling the baseband layer so the bridge's idle auto-reset and LED still run.
		rt4d_baseband_poll();
		st->rssi_dbm = -130;
		st->noise = 255u;
		st->carrier = false;
		st->tone_ok = true;
		st->vfo_detected = RADIO_VFO_DETECT_NONE;
		st->vfo_detected_ms = 0u;
		return;
	}
#if defined(RT4D_K1_UPDATE) && !defined(RT4D_FIELD_NO_VECTORS)
#if CONFIG_DSTAR_D107
	if (sample_session() && (diag_dmr_req || diag_sim_req || diag_vfo_req))
		vfo_samples_hook(RADIO_MODE_FM);
#endif
	if (diag_dmr_req) {
		diag_dmr_req = false;
		diag_dmr_apply();
	}
	if (diag_sim_req) {
		diag_sim_req = false;
		diag_sim_apply(diag_sim_mode, diag_sim_flags, diag_sim_hz);
	}
	if (diag_vfo_req) {
		diag_vfo_req = false;
		if (diag_vfo_on) {
			uint32_t hz = diag_vfo_hz != 0u ? diag_vfo_hz : 145500000u;
			static const subtone_t no_tone = { TONE_NONE, 0 };
			if (rx(hz, RADIO_BW_12K5, &no_tone)) {
				vfo_auto_hook(true, hz);
			}
		} else {
			vfo_auto_hook(false, 0u);
		}
	}
	sim_service();
#endif
#if CONFIG_AIR
#if RT4D_NXDN_VFO_HISTORY
	if (vfo_air_auto && vfo_auto_started && vfo_auto.history_bytes &&
	    rt4d_vfo_auto_state(&vfo_auto) == RT4D_VFO_AUTO_LOCK_NXDN && radio_nxdn_running()) {
		rt4d_air_nxdn_history(vfo_auto.history, vfo_auto.history_bytes, vfo_rate_2400);
		vfo_auto.history_bytes = 0u;
	}
#endif
	rt4d_air_service();
#if CONFIG_RT4D_VFO_DUAL12
	st->air_session_lost = rt4d_air_session_lost();
#endif
#else
	if (dmr_on || dmr_monitor_on) {
		rt4d_baseband_poll();	// stock-DMR native reports need the USART3 ring drained without air support
	}
#endif
	vfo_auto_service(st);
	rt4d_radio_sms_service();
#if CONFIG_MODE_PACK
	mode_pack_service();
#endif
#if CONFIG_AIR && CONFIG_RT4D_VFO_DUAL12
	// The other receivers have explicit tail/queue state. Their PCM
	// callbacks can continue delivering silence long after a call.
	if (rt4d_audio_hal_poll() && pcm_speaker_route && vfo_auto.state == RT4D_VFO_AUTO_LOCK_P25)
		vfo_quiet_ms = 0;
#else
	(void)rt4d_audio_hal_poll();
#endif
	// K1 host frames are drained by host_task only; letting the radio task poll them too raced with the
	// diagnostic UART writes and could corrupt a KISS reply mid-frame.
#if defined(RT4D_BB_TRACE)
	static uint32_t hb_ms;
	uint32_t now = hal_millis();
	if (now - hb_ms >= 2000u) {
		hb_ms = now;
		k1_text("#ALIVE\r\n");
	}
#if defined(RT4D_BB_PROBE)
	if ((int32_t)(now - probe_at_ms) >= 30000) {
		probe_at_ms = now;
		probe_once();
	}
#endif
#endif
	// VFO auto-detect leaves the HF6853 streaming 5F5F frames over USART3; the BK4819's
	// bit-banged 3-wire reads disable interrupts long enough to overrun that stream, so
	// skip the RSSI/noise reads while it runs (same rule as the K1 bridge).
	static uint16_t last_r67, last_r65;
	static uint8_t sql_poll;
	// K1 host commands (especially SPI reads/writes) need USART6 RX serviced every byte time. The BK4819
	// bit-banged 3-wire reads disable interrupts for hundreds of microseconds, enough to drop host bytes and
	// corrupt long SPI frames, so skip them while the host link owns PA12.
	bool air_open = false;
#if CONFIG_AIR
	air_open = rt4d_air_open();
#if CONFIG_DSTAR_D107
	air_open |= sample_session();
#endif
#endif
	bool fm_fallback = vfo_auto_started && rt4d_vfo_auto_fm_fallback(&vfo_auto);
	bool host_blocks = rt4d_host_enabled();
#if RT4D_K1_PULL && !defined(RT4D_K1_UPDATE)
	// Read-only K1 requests may be retried. Keeping PA12 assigned to the
	// host must not freeze FM squelch for the entire cable session.
	bool listen = !vfo_auto_started;
#if CONFIG_RT4D_VFO_DUAL12
	if (fm_fallback && !vfo_auto_paused && !vfo_auto.pending_native &&
	    vfo_auto.state == RT4D_VFO_AUTO_ACQUIRE)
		listen = true;
#endif
	if (analog_path && rx_on && !tx_keyed && listen && !rt4d_rf_hf_owned())
		host_blocks = false;
#endif
	if (rt4d_status_bk4819_read_allowed(host_blocks, air_open, vfo_auto_started, fm_fallback, dmr_on)) {
		// Reading the BK4819 disables interrupts across the bit-banged transfer. While the HF6853 calibration
		// stream runs, throttle reads to about 5 Hz during FM fallback so most D1 06 symbol frames survive; the
		// last reading holds between them so squelch stays responsive on the next wakeup. An open P25/NXDN air
		// session streams D1 06+D1 08 continuously: no read is safe until it closes.
		if (!vfo_auto_started || (sql_poll++ & 7u) == 0u) {
#if RT4D_K1_PULL && !defined(RT4D_K1_UPDATE) && CONFIG_RT4D_VFO_DUAL12
			// Defer a due Auto read across a partial discriminator
			// frame. Retry next poll without flushing or stopping RX.
			if (vfo_auto_started && !rt4d_baseband_between_frames()) sql_poll = 0;
			else
#endif
			{
				last_r67 = bk4819_read(&dev, BK4819_REG_RSSI);
				last_r65 = bk4819_read(&dev, BK4819_REG_NOISE);
			}
		}
	} else {
		sql_poll = 0u;
		// A pre-handoff FM level cannot describe a stock DMR call. Native
		// call reports below still supply their own carrier indication.
		if (rt4d_rf_hf_owned()) last_r67 = 0;
	}
	st->rssi_dbm = bk4819_rssi_dbm(last_r67);
	// 0x65's low seven bits are the chip's noise reading: an empty channel sits around 0x40-0x45
	// (over the level-3 line, 58) and a keyed carrier quiets it to about 0x0f (under the line).
	// Pass the raw low seven bits (not inverted); the RSSI gate below -120 dBm keeps a
	// no-carrier reading from opening the audio into static.
	st->noise = rt4d_squelch_noise(st->rssi_dbm, last_r65);
	st->carrier = st->rssi_dbm > -105;
	st->tone_ok = true;	// the sub-audio check is the core's
	st->dmr_receive = false;
	uint32_t vfo_now = hal_millis();
#if CONFIG_RT4D_VFO_DUAL12
#if CONFIG_P25 && CONFIG_IMBE
	st->p25_audio_failed = rt4d_audio_hal_play_failed() || p25VoiceRxFull();
#endif
	st->vfo_cal_failed = vfo_auto_started && vfo_auto.cal_failed;
	if (vfo_auto_started && vfo_auto.dmr_watch &&
	    (vfo_notice_mode == RADIO_VFO_DETECT_P25 || vfo_notice_mode == RADIO_VFO_DETECT_NXDN) &&
	    vfo_now - vfo_notice_ms >= RADIO_VFO_DETECT_MS / 2u)
		vfo_notice_ms = vfo_now;
#endif
	if (vfo_notice_mode != RADIO_VFO_DETECT_NONE &&
	    (uint32_t)(vfo_now - vfo_notice_ms) >= RADIO_VFO_DETECT_MS) {
		vfo_notice_clear();
	}
#if CONFIG_DSTAR_D107
	st->vfo_rx_open = vfo_rx_open_mode(st, vfo_now);
#if RT4D_MIXED_CHANNEL_RX
	media_refresh(st);
#endif
#endif
	st->vfo_detected = vfo_notice_mode;
	st->vfo_detected_ms = vfo_notice_mode != RADIO_VFO_DETECT_NONE ? vfo_notice_ms : 0u;
	// Programmed channels receive addressed calls without the VFO monitor.
	// Ignore native reports after failed setup or while neither route owns DMR.
	rt4d_bb_monitor_t incoming;
	bool dmr_call = dmr_on && (dmr_channel_ok || dmr_monitor_on) &&
			rt4d_baseband_dmr_rx_call(&incoming);
	st->dmr_receive = dmr_call;
#if RT4D_FIELD_AUDIO || defined(RT4D_FIELD_NO_VECTORS)
	// Native playback is independent of diagnostic recording.
	// Observe the hardware before any repair. A cached core audio request
	// can outlive a retune or mux reset. Select the modem for accepted native
	// clear calls. Only the core may authorize playback. Never synthesize
	// carrier/call state, touch the PA rail or override mute and TX.
	bool af_open = at32_pin_read(GPIOA, AT32_PIN(2));
	bool af_digital = at32_pin_read(GPIOB, AT32_PIN(10));
	bool af_modem_out = at32_pin_read(GPIOF, AT32_PIN(8));
#if RT4D_FIELD_AUDIO
	#if RT4D_FIELD_P25_RX
    field_af_watch = dmr_call && !tx_keyed && core_audio_open;
#endif
    field_audio_sample(vfo_now, dmr_call && !tx_keyed, af_open, af_digital, af_modem_out,
			   at32_pin_read(GPIOC, AT32_PIN(15)), core_audio_open);
#endif
	if (!dmr_call && !hear_all_audio && af_modem_out && dmr_on && !tx_keyed && !rt4d_sim_active()) {
		rt4d_af_mute(true);
		at32_pin_write(GPIOF, AT32_PIN(8), false);
	}
	// An Auto VFO handoff deliberately leaves dmr_channel_ok false.
	// Require both the native call and a validated watch start on this path.
	// Auto keeps the board's logical FM selection even after transferring
	// the bus to the modem. Only a programmed path must be in digital mode.
	bool native_route = dmr_channel_ok && !vfo_auto_started && !analog_path;
#if RT4D_IDLE_WATCH
	native_route |= vfo_dmr_watch_active() && rt4d_watch_voice() == WATCH_START;
#endif
	if (dmr_call && native_route && dmr_monitor_on && !dmr_setup_failed &&
	    !dmr_channel_encrypted && !tx_keyed && !hear_all_audio &&
	    !rt4d_sim_active() && rt4d_rf_hf_owned() &&
	    rt4d_baseband_hw_ready() && !rt4d_speaker_muted && rx_volume != 1u) {
		// RT-4D V2.1 U505 pin 10 is DIG-AFOUT. SW2 selects the
        // modem DAC independently of U504 (discriminator -> modem).
		// Prepare the output before the core processes this call status.
		if (!af_digital || !af_modem_out) {
			rt4d_af_mute(true);
			rt4d_audio_set(true);
			at32_pin_write(GPIOF, AT32_PIN(8), true);
			af_open = false;
		}
		if (core_audio_open && !af_open) rt4d_af_mute(false);
	}
#endif
#ifdef RT4D_PCM_RX_ONLY
	if (dmr_call && dmr_channel_ok && !tx_keyed && !hear_all_audio &&
	    at32_pin_read(GPIOA, AT32_PIN(2))) rx3_speaker = true;
#endif
	st->dmr_src = dmr_call ? incoming.src : 0;
	st->dmr_dst = dmr_call ? incoming.dest : 0;
	st->dmr_group = dmr_call && (incoming.call_type == 2u || incoming.call_type == 4u);
	st->dmr_channel_lost = !dmr_channel_ok;
#if RT4D_FIELD_P25_RX
    static bool had_channel;
    if (had_channel != dmr_channel_ok) {
        TRACE_KEY(13, dmr_channel_ok | (tx_keyed << 1) | (dmr_setup_failed << 2) |
                     (rt4d_local_ptt_held() << 3));
        had_channel = dmr_channel_ok;
    }
#endif
	hear_all_gate();
#if CONFIG_RT4D_VFO_DUAL12
	st->vfo_dmr_locked = vfo_auto_started && vfo_auto.state == RT4D_VFO_AUTO_LOCK_DMR &&
			     dmr_on && dmr_monitor_on && dmr_rx_route.active;
#endif
#if RT4D_IDLE_WATCH
	if (vfo_dmr_watch_active()) {
		bool voice = dmr_on && dmr_monitor_on && rt4d_watch_voice() == WATCH_START;
		st->dmr_receive = st->carrier = voice;
		st->noise = voice ? 0 : 255;
		if (voice && st->rssi_dbm < -90) st->rssi_dbm = -90;
	} else
#endif
	if ((vfo_auto_started && rt4d_vfo_auto_locked(&vfo_auto) &&
	     rt4d_vfo_auto_mode(&vfo_auto) == RT4D_VFO_MODE_DMR) ||
	    rt4d_dmr_rx_route_active(&dmr_rx_route) || (dmr_on && dmr_call)) {
		// A real native report/call is active (or the VFO-auto route's own report state); only then
		// present the chip's carrier/level. Do not force carrier merely because a stock-DMR channel is tuned.
		if (st->rssi_dbm < -90) {
			st->rssi_dbm = -90;
		}
		st->noise = 0u;
		st->carrier = true;
	}
#if defined(RT4D_DIAG)
	static uint32_t n;
	if ((n++ % 60u) == 0 && !rt4d_host_enabled() && !rt4d_baseband_passthrough_active() &&
	    !rt4d_baseband_sniff_active()) {
		uint32_t sim_frames = 0, sim_audio = 0, sim_faults = 0, airf = 0;
		rt4d_audio_service_stats_t asvc;
		rt4d_audio_stream_stats_t ast;
		rt4d_p25p2_diag_stats_t p2d;
		rt4d_sim_get_stats(&sim_frames, &sim_audio, &sim_faults);
		rt4d_audio_hal_get_stats(&asvc, &ast);
		rt4d_p25p2_diag_get(&p2d);
#if CONFIG_AIR
		airf = rt4d_air_rx_frames();
#endif
		static char line[512];
#if CONFIG_MODE_PACK
		// Never interpret the M17 workspace as a live loader or service.
		const mode_loader_t *loader = NULL;
		unsigned audio_fail = 0;
#if defined(RT4D_M17_LEAN) && RT4D_M17_LEAN
		bool borrowed = m17_mem_borrowed;
#else
		bool borrowed = false;
#endif
		if (!borrowed) {
#if YSF_MODEM_SINK
			if (mode_ctl.active_mode == MODE_PACK_ID_YSF) {
				loader = &mode_ctl.ysf.loader;
				audio_fail = mode_ctl.ysf.audio_start_failures;
				borrowed = mode_ctl.ysf.mem != NULL;
			} else
#endif
			{
				loader = &mode_ctl.dstar.loader;
				audio_fail = mode_ctl.dstar.audio_start_failures;
				borrowed = mode_ctl.dstar.codec_mem != NULL;
			}
		}
		int len = snprintf(line, sizeof(line),
			"batt=%u mv=%u r65=%04x r67=%04x rssi=%d noise=%u run=%d st=%u mode=%u hz=%u calok=%u calfail=%u taps=%u ataps=%u rep=%u locks=%u fb=%u rx_on=%d rxb=%u rxe=%u f5f=%u f106=%u f107=%u f108=%u fbad=%u sim=%u smf=%u sma=%u smx=%u airf=%u ah=%u ab=%u af=%u ap=%u p2=%u/%u p2c=%u p2v=%u p2p=%u p2m=%u p2e=%u p2x=%u p2w=%u p2r=%u p2bad=%u/%u mc=%u/%u/%u/%u/%u/%u/%u/%u/%u n59=%u n06=%u n07=%u n54=%u n62=%u n3e=%u skd=%u rxa=%u\r\n",
			(unsigned)at32_adc_read(20), (unsigned)battery_mv_diag(),
			(unsigned)last_r65, (unsigned)last_r67, (int)st->rssi_dbm, (unsigned)st->noise,
			(int)vfo_auto_started, (unsigned)rt4d_vfo_auto_state(&vfo_auto),
			(unsigned)rt4d_vfo_auto_mode(&vfo_auto), (unsigned)vfo_auto_hz,
			(unsigned)diag_cal_ok, (unsigned)diag_cal_fail, (unsigned)rt4d_baseband_tap_seen_count(),
			(unsigned)diag_tap_frames, (unsigned)rt4d_baseband_replies_count(),
			(unsigned)diag_dmr_locks, (unsigned)diag_fm_fallbacks, (int)rx_on,
			(unsigned)rt4d_baseband_rx_bytes_count(), (unsigned)rt4d_baseband_rx_errors_count(),
			(unsigned)rt4d_baseband_tap_magic_count(), (unsigned)rt4d_baseband_d106_count(),
			(unsigned)rt4d_baseband_d107_count(), (unsigned)rt4d_baseband_d108_count(),
			(unsigned)rt4d_baseband_tap_bad_count(),
			(unsigned)rt4d_sim_mode(), (unsigned)sim_frames, (unsigned)sim_audio, (unsigned)sim_faults,
			(unsigned)airf, (unsigned)(rt4d_audio_hal_streaming() ? 1u : 0u), (unsigned)asvc.blocks,
			(unsigned)asvc.frames_in, (unsigned)ast.play_bytes,
			(unsigned)((p2d.open ? 1u : 0u) | (p2d.active ? 2u : 0u)), (unsigned)p2d.why,
			(unsigned)p2d.calls, (unsigned)p2d.voice, (unsigned)p2d.pdus, (unsigned)p2d.msgs,
			(unsigned)p2d.ess, (unsigned)p2d.ends, (unsigned)p2d.end_why, (unsigned)p2d.seeds,
			(unsigned)p2d.voice_bad, (unsigned)p2d.voice_bits,
			loader ? (unsigned)mode_ctl.ready : 0u, loader ? (unsigned)mode_ctl.enters_ok : 0u,
			loader ? (unsigned)mode_ctl.enters_refused : 0u, loader ? (unsigned)mode_ctl.enters_busy : 0u,
			loader ? (unsigned)loader->loads_ok : 0u, loader ? (unsigned)loader->load_failures : 0u,
			loader ? (unsigned)mode_ctl.profile : 0u,
			(unsigned)audio_fail,
			(unsigned)borrowed,
			(unsigned)rt4d_baseband_n59_count(), (unsigned)rt4d_baseband_n06_count(),
			(unsigned)rt4d_baseband_n07_count(), (unsigned)rt4d_baseband_n54_count(),
			(unsigned)rt4d_baseband_n62_count(), (unsigned)rt4d_baseband_n3e_count(),
			(unsigned)rt4d_baseband_sniff_drop_count(), (unsigned)rt4d_baseband_dmr_rx_active());
#else
		int len = snprintf(line, sizeof(line),
			"batt=%u mv=%u r65=%04x r67=%04x rssi=%d noise=%u run=%d st=%u mode=%u hz=%u calok=%u calfail=%u taps=%u ataps=%u rep=%u locks=%u fb=%u rx_on=%d rxb=%u rxe=%u f5f=%u f106=%u f107=%u f108=%u fbad=%u sim=%u smf=%u sma=%u smx=%u airf=%u ah=%u ab=%u af=%u ap=%u p2=%u/%u p2c=%u p2v=%u p2p=%u p2m=%u p2e=%u p2x=%u p2w=%u p2r=%u p2bad=%u/%u n59=%u n06=%u n07=%u n54=%u n62=%u n3e=%u skd=%u rxa=%u\r\n",
			(unsigned)at32_adc_read(20), (unsigned)battery_mv_diag(),
			(unsigned)last_r65, (unsigned)last_r67, (int)st->rssi_dbm, (unsigned)st->noise,
			(int)vfo_auto_started, (unsigned)rt4d_vfo_auto_state(&vfo_auto),
			(unsigned)rt4d_vfo_auto_mode(&vfo_auto), (unsigned)vfo_auto_hz,
			(unsigned)diag_cal_ok, (unsigned)diag_cal_fail, (unsigned)rt4d_baseband_tap_seen_count(),
			(unsigned)diag_tap_frames, (unsigned)rt4d_baseband_replies_count(),
			(unsigned)diag_dmr_locks, (unsigned)diag_fm_fallbacks, (int)rx_on,
			(unsigned)rt4d_baseband_rx_bytes_count(), (unsigned)rt4d_baseband_rx_errors_count(),
			(unsigned)rt4d_baseband_tap_magic_count(), (unsigned)rt4d_baseband_d106_count(),
			(unsigned)rt4d_baseband_d107_count(), (unsigned)rt4d_baseband_d108_count(),
			(unsigned)rt4d_baseband_tap_bad_count(),
			(unsigned)rt4d_sim_mode(), (unsigned)sim_frames, (unsigned)sim_audio, (unsigned)sim_faults,
			(unsigned)airf, (unsigned)(rt4d_audio_hal_streaming() ? 1u : 0u), (unsigned)asvc.blocks,
			(unsigned)asvc.frames_in, (unsigned)ast.play_bytes,
			(unsigned)((p2d.open ? 1u : 0u) | (p2d.active ? 2u : 0u)), (unsigned)p2d.why,
			(unsigned)p2d.calls, (unsigned)p2d.voice, (unsigned)p2d.pdus, (unsigned)p2d.msgs,
			(unsigned)p2d.ess, (unsigned)p2d.ends, (unsigned)p2d.end_why, (unsigned)p2d.seeds,
			(unsigned)p2d.voice_bad, (unsigned)p2d.voice_bits,
			(unsigned)rt4d_baseband_n59_count(), (unsigned)rt4d_baseband_n06_count(),
			(unsigned)rt4d_baseband_n07_count(), (unsigned)rt4d_baseband_n54_count(),
			(unsigned)rt4d_baseband_n62_count(), (unsigned)rt4d_baseband_n3e_count(),
			(unsigned)rt4d_baseband_sniff_drop_count(), (unsigned)rt4d_baseband_dmr_rx_active());
#endif
		for (int i = 0; i < len; i++) {
			at32_uart_put(USART6, (uint8_t)line[i]);
		}
#if defined(RT4D_REFW_DMR_RX01) && RT4D_REFW_DMR_RX01
		// Harmless K1 status probe: consume any queued opaque RX-01 item once (no TX/audio/route)
		// and report receipt/pending/delivery/drop/occupancy/last descriptor counts separately.
		uint8_t probe_descriptor = 0u;
		uint8_t probe_block[RT4D_REFW_DMR_BLOCK_BYTES];
		while (rt4d_baseband_refw_dmr_service_data(&probe_descriptor, probe_block)) {
		}
		int r60len = snprintf(line, sizeof(line), "#R60 r=%u p=%u d=%u x=%u q=%u k=%02x\r\n",
				      (unsigned)rt4d_baseband_refw_dmr_rx60_count(),
				      (unsigned)rt4d_baseband_refw_dmr_pending60_count(),
				      (unsigned)rt4d_baseband_refw_dmr_delivered_count(),
				      (unsigned)rt4d_baseband_refw_dmr_pending_dropped_count(),
				      (unsigned)rt4d_baseband_refw_dmr_pending_count(),
				      (unsigned)rt4d_baseband_refw_dmr_last_delivered_descriptor());
		if (r60len > 0) {
			if (r60len >= (int)sizeof(line)) {
				r60len = (int)sizeof(line) - 1;
			}
			for (int i = 0; i < r60len; i++) {
				at32_uart_put(USART6, (uint8_t)line[i]);
			}
		}
#endif
		// Reuse line for #CP (bounded positive byte count) instead of a second 64 B buffer.
		int cplen = snprintf(line, sizeof(line), "#CP src=%u ch=%u id=%u\r\n",
				     (unsigned)codeplug_source(), (unsigned)codeplug_channel_count(),
				     (unsigned)codeplug_dmr_id());
		if (cplen > 0) {
			if (cplen >= (int)sizeof(line)) {
				cplen = (int)sizeof(line) - 1;
			}
			for (int i = 0; i < cplen; i++) {
				at32_uart_put(USART6, (uint8_t)line[i]);
			}
		}
	}
#endif
}

#if defined(RT4D_K1_UPDATE)
// Synthetic public test key for the diagnostic on-chip AES-256 RX simulation (key ID 1, P25 ALGID 0x84 / NXDN
// cipher 3). Not a real traffic key: it is only returned while the simulator is active; release builds never use it.
static const uint8_t rt4d_sim_aes_key[32] = {
	0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99, 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xff,
	0x0f, 0x1e, 0x2d, 0x3c, 0x4b, 0x5a, 0x69, 0x78, 0x87, 0x96, 0xa5, 0xb4, 0xc3, 0xd2, 0xe1, 0xf0,
};

static bool rt4d_traffic_key(uint8_t alg, uint16_t kid, uint8_t key[32])
{
	if (!rt4d_sim_active() || kid != 1u || (alg != 0x84u && alg != 3u)) {
		return false;
	}
	memcpy(key, rt4d_sim_aes_key, 32);
	return true;
}
#endif

// Not in board_t yet: hal_radio_t's transmit, DMR and tone entries have no implementation
const hal_radio_t rt4d_radio = {
	.init = init,
	.set_mode = set_mode,
	.rx = rx,
	.tx = tx,
	.tx_off = tx_off,
	.audio = audio,
	.volume = volume,
	.status = status,
	.rx_open = rx_open,
	.speaker_mute = speaker_mute,
	.rx_am = rx_am,
	.rx_sleep = rx_sleep,
	.tx_dtmf = tx_dtmf,
	.tx_tail = tx_tail,
	.dmr_channel = dmr_channel,
#if RT4D_FIELD_YSF_TX
	.voice_tx_capable = ysf_ptt_capable,
	.voice_tx_start = ysf_ptt_start,
	.voice_tx_end = ysf_ptt_end,
	.voice_tx_poll = ysf_ptt_poll,
#endif
	.dmr_tx_start = dmr_tx_start,
	.dmr_tx_stop = dmr_tx_stop,
#if CONFIG_RT4D_VFO_DUAL12
	.vfo_air_idle = vfo_air_idle,
#endif
	.vfo_auto = vfo_auto_hook,
#if CONFIG_VFO_DMR_WATCH
	.vfo_dmr_select = vfo_dmr_select,
	.vfo_dmr_watch = vfo_dmr_watch_hook,
#endif
#if CONFIG_DSTAR_D107
#if RT4D_MIXED_CHANNEL_RX
	.vfo_samples_active = vfo_samples_active,
#endif
	.vfo_samples = vfo_samples_hook,
#endif
	.p25_voice_acquire = p25_voice_acquire,
	.p25_voice_release = p25_voice_release,
#if defined(RT4D_K1_UPDATE)
	.traffic_key = rt4d_traffic_key,
#endif
};

#if RT4D_RX_WITNESS
void rt4d_rx_witness(uint32_t out[RT4D_RX_WITNESS_WORDS])
{
	// Request-time snapshots of existing observations. Neither BK4819 nor
	// HF6853 is polled here, and a BK frequency in this record is a cache.
	uint8_t flags = rt4d_air_rx_witness() | (rt4d_rf_hf_owned() << 4) |
	                (rx_on << 5) | (dmr_on << 6) | (tx_keyed << 7);
	uint8_t mode = 0;
	if (radio_p25_running()) mode = RADIO_MODE_P25;
	else if (radio_nxdn_running()) mode = RADIO_MODE_NXDN;
	else if (dmr_on) mode = RADIO_MODE_DMR;
	out[0] = RT4D_RX_WITNESS_OP | (1u << 8) | ((uint32_t)flags << 16) | ((uint32_t)mode << 24);
	out[1] = hal_millis();
	out[2] = rx_hz;
	out[3] = dev.freq_10hz;
	out[4] = rt4d_baseband_d106_count();
	out[5] = rt4d_baseband_d107_count();
	out[6] = rt4d_baseband_tap_seen_count();
	out[7] = rt4d_baseband_rx_errors_count();
	out[8] = rt4d_baseband_rx_reject_count();
}
#endif

#if RT4D_RX_ADMISSION_WITNESS
void rt4d_rx_admission_witness(uint8_t mode, uint32_t out[RT4D_RX_ADMISSION_WORDS])
{
	bool p25 = mode == RT4D_RX_ADMISSION_P25;
	out[0] = RT4D_RX_ADMISSION_OP | (1u << 8) | ((uint32_t)mode << 16) |
	         ((uint32_t)radio_get_rx_selection() << 24);
	out[1] = hal_millis();
	if (p25) radio_p25_rx_admission_witness(out + 2);
	else radio_nxdn_rx_admission_witness(out + 2);
}
#endif
