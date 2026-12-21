// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// RT-4D RF glue: the BK4819's 3-wire serial bus bit-banged on PB9 (clock), PB7 (data, bidirectional) and PB8
// (enable, low selected), and the audio routing switches PA2 (AF mute), PB10 (analog switch) and PF8 (digital /
// analog AF select). Stock DMR transfers all three lines to the HF6853.
#include "rf_rt4d.h"
#include "pins.h"
#include "platform.h"
#include "hal_time.h"

#define CLK	AT32_PIN(9)
#define DAT	AT32_PIN(7)
#define CS	AT32_PIN(8)

static bool hf_owned;

bool rt4d_rf_hf_owned(void)
{
	return hf_owned;
}

static void cs(bool level)
{
	if (hf_owned) return;
	at32_pin_write(GPIOB, CS, level);
}

static void clk(bool level)
{
	if (hf_owned) return;
	at32_pin_write(GPIOB, CLK, level);
}

static void data_out(bool level)
{
	if (hf_owned) return;
	at32_pin_out(GPIOB, DAT, level, false);
}

static void data_release(void)
{
	if (hf_owned) return;
	at32_pin_in(GPIOB, DAT, AT32_PULL_NONE);
}

static bool data_in(void)
{
	return !hf_owned && at32_pin_read(GPIOB, DAT);
}

static uint32_t crit_enter(void)
{
	uint32_t s = __get_PRIMASK();
	__disable_irq();
	return s;
}

static void crit_exit(uint32_t saved)
{
	__set_PRIMASK(saved);
}

static const rfbus_3w_pins_t pins = {
	.cs = cs,
	.clk = clk,
	.data_out = data_out,
	.data_release = data_release,
	.data_in = data_in,
	.delay_us = hal_delay_us,
	.crit_enter = crit_enter,
	.crit_exit = crit_exit,
	.delay_ms = hal_delay_ms,
	.fast = false,	// 1 us per half bit until the wiring is checked at speed
};

static rfbus_3w_t bus;

void rt4d_rf_handoff(void)
{
	// Serialize with entire three-wire frames. A read also drives DAT for its address.
	uint32_t saved = crit_enter();
	hf_owned = true;
	at32_pin_in(GPIOB, DAT | CS | CLK, AT32_PULL_NONE);
	crit_exit(saved);
}

void rt4d_rf_init(void)
{
	if (hf_owned) return;
	at32_pin_out(GPIOB, CLK | CS, true, false);
	at32_pin_out(GPIOB, DAT, false, false);
	rfbus_3w_attach(&bus, &pins);
	at32_pin_out(GPIOA, AT32_PIN(2), false, false);		// AF muting engaged: PA2 low mutes the speaker amp
	at32_pin_out(GPIOB, AT32_PIN(10), false, false);	// analogue path: PB10 low selects the BK4819 AF
	at32_pin_out(GPIOF, AT32_PIN(8), false, false);		// speaker amp takes U504 AF, never the microphone
}

void rt4d_rf_reclaim_pins(void)
{
	uint32_t saved = crit_enter();
	hf_owned = false;
	rt4d_rf_init();
	crit_exit(saved);
}

rfbus_t *rt4d_bk4819_bus(void)
{
	return &bus.bus;
}

// V2.1 schematic. PB10 routes BK4819 audio via U504 to the analog path
// or to the modem input DIG-AFIN. PF8 separately selects analog audio
// or modem output DIG-AFOUT at U505 SW2. Set up in analog output standby.
// Native playback selects PF8 high once the call has permission to play.
// The microphone is on U505 SW1, controlled by PB10.
#if RT4D_FIELD_P25_RX
// Count real AF switch transitions, including short mutes between polls.
volatile uint32_t field_af[4];
volatile bool field_af_watch;
#endif
__attribute__((noinline)) void rt4d_audio_set(bool digital)
{
#if RT4D_FIELD_P25_RX
 if (field_af_watch && digital != !!at32_pin_read(GPIOB, AT32_PIN(10))) field_af[digital?1:0]++;
#endif
	at32_pin_write(GPIOF, AT32_PIN(8), false);	// U505: U504 AF to the speaker amp
	at32_pin_write(GPIOB, AT32_PIN(10), digital);	// U504: BK4819 AF (false) or DIG-AFIN (true)
}

// FM receive uses the analog path at both switches.
void rt4d_rx_audio(void)
{
	rt4d_audio_set(false);
}

// PA2 low mutes the speaker amplifier (the core opens it only when the squelch is open, a digital call plays or a
// beep needs it); PA2 high unmutes.
__attribute__((noinline)) void rt4d_af_mute(bool on)
{
	on = on || rt4d_speaker_muted;	// every PA2 caller respects explicit speaker mute
#if RT4D_FIELD_P25_RX
 if (field_af_watch && on == !!at32_pin_read(GPIOA, AT32_PIN(2))) field_af[on?2:3]++;
#endif
	at32_pin_write(GPIOA, AT32_PIN(2), !on);
}
