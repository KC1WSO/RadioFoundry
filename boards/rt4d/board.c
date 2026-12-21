// SPDX-License-Identifier: MIT
// Draft RT-4D board descriptor. This is a registry placeholder, not a working board.
#include "board.h"
#include "rt4d.h"
#include "config.h"
#if CONFIG_AIR
#include "air_rt4d.h"
#endif
#include "audio_hal.h"
#if CONFIG_NXDN || CONFIG_P25_PHASE2 || (defined(RT4D_YSF_HF6853_BENCH) && RT4D_YSF_HF6853_BENCH)
#include "hf_voice.h"
#endif

extern hal_flash_t rt4d_flash;
extern const hal_power_t rt4d_power;
#include "pins.h"
#include "platform.h"


// Physical keys to actions. Digits and arrows come from the schematic's printed
// key legends (RT4DDLT01 V2.1, sheet 2); the three side keys exist in the scan
// but stay unassigned until keyassign binds them.
static const keymap_entry_t keymap[] = {
	{ KEY_1, ACT_DIGIT_1, ACT_DIGIT_1, false, false, '1' },
	{ KEY_2, ACT_DIGIT_2, ACT_DIGIT_2, false, false, '2' },
	{ KEY_3, ACT_DIGIT_3, ACT_DIGIT_3, false, false, '3' },
	{ KEY_4, ACT_DIGIT_4, ACT_DIGIT_4, false, false, '4' },
	{ KEY_5, ACT_DIGIT_5, ACT_DIGIT_5, false, false, '5' },
	{ KEY_6, ACT_DIGIT_6, ACT_DIGIT_6, false, false, '6' },
	{ KEY_7, ACT_DIGIT_7, ACT_DIGIT_7, false, false, '7' },
	{ KEY_8, ACT_DIGIT_8, ACT_DIGIT_8, false, false, '8' },
	{ KEY_9, ACT_DIGIT_9, ACT_DIGIT_9, false, false, '9' },
	{ KEY_0, ACT_DIGIT_0, ACT_DIGIT_0, false, false, '0' },
	{ KEY_STAR, ACT_QUICK, ACT_QUICK, false, false, '*' },
	{ KEY_HASH, ACT_TALK_TARGET, ACT_TALK_TARGET, false, false, '#' },
	{ KEY_UP, ACT_NAV_UP, ACT_NAV_UP, false, true, 0 },
	{ KEY_DOWN, ACT_NAV_DOWN, ACT_NAV_DOWN, false, true, 0 },
	{ KEY_MENU, ACT_SELECT, ACT_SELECT, false, false, 0 },
	{ KEY_EXIT, ACT_BACK, ACT_BACK, false, false, 0 },
	{ KEY_PTT, ACT_PTT, ACT_PTT, true, false, 0 },
	{ KEY_F2, ACT_NONE, ACT_MODE_SWITCH, false, false, 0 },	// above green MENU/OK: hold = mode dialog
	{ KEY_F1, ACT_ZONE_UP, ACT_ZONE_DOWN, false, false, 0 },	// upper side key below PTT: tap = next zone, hold = previous
	{ KEY_MONI, ACT_VFO_MODE, ACT_VFO_TOGGLE, false, false, 0 },	// lower side key below PTT: tap = VFO mode cycle, hold = channel/VFO
};

// The radio's rated bands (docs/spec/hardware-rt4d.md). Without this table board_in_band() answers false everywhere,
// and the core refuses every transmission with "band" before the driver is called.
static const band_t bands[] = {
#if defined(RT4D_PCM_RX_ONLY) && !RT4D_LOCAL_PTT
	{ 136000000u, 174000000u, false },
	{ 400000000u, 480000000u, false },
#else
	{ 136000000u, 174000000u, true },	// VHF
	{ 400000000u, 480000000u, true },	// UHF
#endif
};

const board_t board = {
	.name = "RT-4D",
	.caps = CAP_KEYPAD | CAP_NO_MONITOR | CAP_AIR_TX_MUTES_SPEAKER,
	.default_brightness = 10,	// the panel is already bright at 10 %
	.bands = bands,
	.band_count = sizeof(bands) / sizeof(bands[0]),
	.display = &rt4d_display,
	.input = &rt4d_input,
	.flash = &rt4d_flash,
	.power = &rt4d_power,
	.radio = &rt4d_radio,
#if CONFIG_NXDN || CONFIG_P25_PHASE2 || (defined(RT4D_YSF_HF6853_BENCH) && RT4D_YSF_HF6853_BENCH)
	.voice_modem = &rt4d_voice_modem,
#endif
	.audio = &rt4d_audio,
#if CONFIG_AIR
	.air = &rt4d_air,
#endif
	.system = &at32_system,
	.keymap = keymap,
	.keymap_len = sizeof(keymap) / sizeof(keymap[0]),
};

// Before the clocks: hold the RF and the baseband off so nothing transmits while the pins are still inputs.
// Then bring up the RT-4D's 144 MHz PLL and publish it in SystemCoreClock: the factory loader leaves the
// hardware running fast, but RadioFoundry's own SystemCoreClock reset value is 8 MHz HICK. Without this,
// every UART divider (K1 USART6 and HF6853 USART3) and every FreeRTOS/DWT delay is off by 18x.
void board_early_init(void)
{
	board_rf_safe();
	static const at32_clock_t clk = { .sys_hz = 144000000u };
	(void)at32_clock_init(&clk);
}

// Start-up: the LEDs are outputs from the first instruction; the panel sets itself up in its own init
void board_init(void)
{
	at32_pin_out(GPIOA, AT32_PIN(13), false, false);
	at32_pin_out(GPIOA, AT32_PIN(14), false, false);
	// The FM section's power enable (PC15), as the stock's start-up sets it: PC13 and PC14 held low, then PC15 high.
	// Without it the receiver's audio amplifier and the PA stay cold: an RSSI bar with no sound, and a TX that keys
	// but radiates nothing.
	at32_pin_out(GPIOC, AT32_PIN(13) | AT32_PIN(14), false, false);
	at32_pin_out(GPIOC, AT32_PIN(15), true, false);
	// Power hardware: the battery pin as analogue and the ADC calibrated. The
	// core never calls hal_power_t.init, so the board does it here.
	rt4d_power.init();
#if defined(RT4D_BB_TRACE)
	// Earliest K1 proof: the trace UART is up before the radio/UI tasks.
	at32_pin_af(GPIOA, AT32_PIN(11), RT4D_AF_USART6, false);
	at32_uart_start(USART6, 115200, true);
	for (const char *m = "RT4D K1\r\n"; *m != 0; m++) {
		at32_uart_put(USART6, (uint8_t)*m);
	}
#endif
	// The open-firmware codeplug lives in a free area of the 16 MB SPI NOR (see rt4d_flash_map). The probe is
	// called from the RT-4D input init (after the display and boot splash are up, before storage/codeplug init):
	// bit-banging the NOR before the panel init regressed the boot screen.
}

// Park the RF: the transceiver deselected, the audio muted and the baseband held off. Called from the fault handlers
// and before a reset, so it uses plain pin writes and nothing that needs a clock of its own
void board_rf_safe(void)
{
#if RT4D_LOCAL_PTT || defined(RT4D_K1_MAINTENANCE_ONLY)
	at32_pin_out(GPIOC, AT32_PIN(15), false, false);	// remove PA power on reset or fault
#endif
	at32_pin_out(GPIOB, AT32_PIN(8), true, false);	// BK4819 select released
	at32_pin_out(GPIOA, AT32_PIN(2), false, false);	// AF mute (PA2 low mutes the speaker amp)
	at32_pin_out(GPIOB, AT32_PIN(1), false, false);	// baseband off
}

// 16 MB SPI NOR map. The stock RT-4D CPS regions occupy the low rows (calibration 0x000000, main settings
// 0x002000/0x003000, channels 0x004000..0x010000, zones 0x01C000.., keys 0x082000..). The RadioFoundry open-firmware
// codeplug image is stored in free space above them: the 64 KB EEPROM image at 0x200000 and the 1 MB flash image at
// 0x220000 (openfw_end is the end of the flash image). settings/journal stay in placeholders above the RT-4D CPS
// main-settings sector; storage_init sees that foreign data and keeps runtime settings in RAM.
const hal_flash_map_t rt4d_flash_map = {
	.settings_addr = 0x001000u,
	.settings_size = 0x002000u,
	.journal_addr = 0x003000u,
	.openfw_eeprom = 0x200000u,
	.openfw_flash = 0x220000u,
	.openfw_end = 0x320000u,
};
