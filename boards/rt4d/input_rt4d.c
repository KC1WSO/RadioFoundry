// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// RT-4D keypad: a 4x4 matrix, one column driven low at a time (PA0 / PA1 / PF0 / PB0) and the four rows read
// (PF1 / PA8 / PA9 / PB11) with pull-ups. Keys are numbered column * 4 + row.
// The map is no longer provisional: sheet 2 of the RT4DDLT01 V2.1 schematic prints the 16 keys S501-S516 in their
// positions, and the net names there are KEYOUT1-4 (columns) and KEYIN1-4 (rows). Three side keys sit outside the
// matrix, each joining a KEYIN line to ground; S517 does this on KEYIN1 and is drawn on the same sheet. See
// docs/spec/rt4d-completion.md for the fact sheet and its provenance.
// PTT is PA12, which the K1 host link shares.
#include "rt4d.h"
#include "pins.h"
#include "platform.h"
#include "hal_time.h"
#include <string.h>
#include "host_link.h"
#include "input/keymatrix/keymatrix.h"
#if RT4D_AIR_TX_STAGE_DIAG && CONFIG_AIR
#include "air_rt4d.h"
#endif

#if defined(RT4D_KEY_PROBE)
// One-shot bring-up aid: print the matrix bit (column * 4 + row) of each key as it goes down on USART6, 115200 8N1,
// so pressing every button once gives the physical map. TX only (PA11), leaving PA12 free for PTT
static void probe_key(uint32_t down)
{
	static const char hex[] = "0123456789abcdef";
	for (uint8_t b = 0; b < KEY_COUNT; b++) {
		if ((down & (1u << b)) != 0) {
			at32_uart_put(USART6, 'K');
			at32_uart_put(USART6, ' ');
			at32_uart_put(USART6, hex[(b >> 4) & 0x0F]);
			at32_uart_put(USART6, hex[b & 0x0F]);
			at32_uart_put(USART6, '\n');
		}
	}
}

static void probe_init(void)
{
	at32_pin_af(GPIOA, AT32_PIN(11), RT4D_AF_USART6, false);
	at32_uart_start(USART6, 115200, true);
}
#endif

#define N	KEYMATRIX_NONE

// Indexed [column][row]. Confirmed against the schematic's printed key legends:
//   column 0 (KEYOUT1): green, 1, 4, 7      column 1: up, 2, 5, 8
//   column 2 (KEYOUT3): down, 3, 6, 9       column 3: orange, *, 0, #
static const uint8_t map[KEY_COLS * KEY_ROWS] = {
	KEY_MENU, KEY_1, KEY_4, KEY_7,		// column 0: green, 1, 4, 7
	KEY_UP, KEY_2, KEY_5, KEY_8,		// column 1: up, 2, 5, 8
	KEY_DOWN, KEY_3, KEY_6, KEY_9,		// column 2: down, 3, 6, 9
	KEY_EXIT, KEY_STAR, KEY_0, KEY_HASH,	// column 3: orange, *, 0, #
};
// Direct/side keys, indexed by the KEYIN line they ground. Bench-verified with RT4D_KEY_PROBE (2026-12-16):
//   KEYIN1 / PF1 -> KEY_F2: four-squares/menu-icon key above the green MENU/OK key (probe "K 10")
//   KEYIN2 / PA8 -> KEY_F1: upper side key below PTT (probe "K 11")
//   KEYIN3 / PA9 -> KEY_MONI: lower side key below PTT (probe "K 12")
// KEYIN4 / PB11 has no direct key. The three verified direct keys are mapped for normal operation; only keys with
// an entry in board.c's keymap produce input events (KEY_F2's long press opens the mode dialog).
static const uint8_t direct[KEY_ROWS] = { KEY_F2, KEY_F1, KEY_MONI, N };
// Rows here are the driven lines and columns the read ones: the matrix helper's names, not the panel's
static const keymatrix_t matrix = { .rows = KEY_COLS, .cols = KEY_ROWS, .map = map, .direct = direct };

static uint32_t last_raw;
static volatile uint32_t stable;

static void col_set(uint8_t c, bool level)
{
	switch (c) {
	case 0:  at32_pin_write(GPIOA, AT32_PIN(0), level); break;
	case 1:  at32_pin_write(GPIOA, AT32_PIN(1), level); break;
	case 2:  at32_pin_write(GPIOF, AT32_PIN(0), level); break;
	default: at32_pin_write(GPIOB, AT32_PIN(0), level); break;
	}
}

static uint8_t read_rows_low(void)
{
	uint8_t low = 0;
	if (!at32_pin_read(GPIOF, AT32_PIN(1))) {
		low |= 1u;
	}
	if (!at32_pin_read(GPIOA, AT32_PIN(8))) {
		low |= 2u;
	}
	if (!at32_pin_read(GPIOA, AT32_PIN(9))) {
		low |= 4u;
	}
	if (!at32_pin_read(GPIOB, AT32_PIN(11))) {
		low |= 8u;
	}
	return low;
}

static void init(void)
{
	at32_pin_out(GPIOA, AT32_PIN(0) | AT32_PIN(1), true, false);
	at32_pin_out(GPIOF, AT32_PIN(0), true, false);
	at32_pin_out(GPIOB, AT32_PIN(0), true, false);
	at32_pin_in(GPIOF, AT32_PIN(1), AT32_PULL_UP);
	at32_pin_in(GPIOA, AT32_PIN(8) | AT32_PIN(9), AT32_PULL_UP);
	at32_pin_in(GPIOB, AT32_PIN(11), AT32_PULL_UP);
	// PTT shares PA12 with USART6_RX. While the host link owns the pin it must stay in USART6 alternate
	// function; reconfiguring it as a GPIO here would cut the K1 receive line.
	if (!rt4d_host_enabled()) {
		at32_pin_in(GPIOA, AT32_PIN(12), AT32_PULL_UP);
	}
	// Probe the data flash here, after the display init and boot splash (startup order: board_init -> display
	// init -> splash -> input init -> storage_init -> settings_init -> codeplug_init). Probing it in board_init
	// put the bit-banged NOR ahead of the panel init and regressed the boot screen.
	if (board.flash != NULL && board.flash->init != NULL) {
		(void)board.flash->init();
	}
#if defined(RT4D_KEY_PROBE)
	probe_init();
#endif
}

#if RT4D_LOCAL_PTT || defined(RT4D_K1_MAINTENANCE_ONLY)
#include "local_ptt.h"
enum { PTT_WAIT_HIGH, PTT_RELEASING, PTT_ARMED, PTT_TRACKING, PTT_HELD };
static volatile uint8_t ptt_state;
#if RT4D_LOCAL_PTT
static volatile uint8_t ptt_history;
#define PTT_NOTE(bit) (ptt_history |= (bit))
#else
#define PTT_NOTE(bit) ((void)0)
#endif
#if RT4D_LOCAL_PTT || RT4D_FIELD_P25_RX
static volatile uint8_t ptt_presses;
#endif
#if RT4D_FIELD_P25_RX
#if RT4D_KEY_TRACE
// Thirty-two 4-byte records. Unsigned ms wraps after 65.536 seconds.
// Writers reserve tickets atomically across key scan and radio task.
static uint32_t key_events[32], key_count;
void rt4d_key_event(uint8_t ev,uint8_t value)
{
 uint32_t ms=hal_millis();
 uint32_t i=__atomic_fetch_add(&key_count,1u,__ATOMIC_RELAXED);
 __atomic_store_n(&key_events[i%32],(ms&65535u)|((uint32_t)ev<<16)|((uint32_t)value<<24),__ATOMIC_RELEASE);
}
void rt4d_key_dump(uint8_t *out,unsigned page)
{
 uint32_t top=__atomic_load_n(&key_count,__ATOMIC_ACQUIRE);
 memcpy(out,&top,4);
 for(unsigned i=0;i<8;i++){
  uint32_t v=__atomic_load_n(&key_events[page*8+i],__ATOMIC_ACQUIRE);
  memcpy(out+4+4*i,&v,4);
 }
}
#endif
static volatile uint8_t raw_presses, rejected_short, interrupted;
static volatile uint32_t down_at, longest_low;
void rt4d_contact_history(uint8_t *p)
{
 p[0]=raw_presses; p[1]=rejected_short; p[2]=interrupted; p[3]=ptt_presses;
 uint32_t ms=longest_low;
 for(unsigned i=0;i<4;i++)p[4+i]=ms>>(i*8);
}
#endif
static volatile uint32_t ptt_last_edge;
#if RT4D_LOCAL_PTT
static volatile uint8_t pending_key, last_key, press_count;
static uint32_t press_start;
static const uint8_t test_keys[] = { N, KEY_1, KEY_2, KEY_MENU, KEY_STAR, KEY_4, KEY_MONI, KEY_EXIT, KEY_5, KEY_MONI, KEY_3 };
#endif

static bool ptt_disabled(void)
{
	return rt4d_host_enabled() || rt4d_bench_locked();
}

bool rt4d_local_ptt_held(void)
{
	return ptt_state == PTT_HELD && (stable & (1u << KEY_PTT)) && !ptt_disabled() &&
	       !at32_pin_read(GPIOA, AT32_PIN(PIN_PTT)) && rt4d_ptt_edges() == ptt_last_edge;
}

// A full release after UART ownership or a previous press, then a new
// continuous low. Serial edges between two low scans restart the hold.
static bool physical_ptt(uint32_t now)
{
	static uint32_t since;
	uint32_t edges = rt4d_ptt_edges();
	bool changed = edges != ptt_last_edge;
#if RT4D_FIELD_P25_RX
 static bool previous;
 bool low=!ptt_disabled() && !at32_pin_read(GPIOA, AT32_PIN(PIN_PTT));
 if (low && !previous) {down_at=now; if(raw_presses<255)raw_presses++;}
 if (low && now-down_at>longest_low)longest_low=now-down_at;
 if (!low && previous && ptt_state==PTT_TRACKING && rejected_short<255)rejected_short++;
 if (low && changed && ptt_state==PTT_HELD && interrupted<255)interrupted++;
#if RT4D_KEY_TRACE
 if (low!=previous || (changed && ptt_state==PTT_HELD)) rt4d_key_event(low?1:2,ptt_state);
#endif
 previous=low;
#endif
	if (ptt_disabled()) {
		ptt_state = PTT_WAIT_HIGH;
	} else if (at32_pin_read(GPIOA, AT32_PIN(PIN_PTT))) {
		PTT_NOTE(1u);
		if (ptt_state == PTT_TRACKING) ptt_state = PTT_ARMED; // contact bounce
		if (ptt_state != PTT_ARMED) {
            if (ptt_state != PTT_RELEASING || changed) {
                since = now;
                // After an established press require 50ms released, then the full 75ms low.
                // Boot and cable recovery retain the original 150ms release requirement.
                if (ptt_state == PTT_HELD) since -= 100u;
            }
            ptt_state = PTT_RELEASING;
			if (now - since >= 150u) {
				ptt_state = PTT_ARMED;
				PTT_NOTE(2u);
			}
		}
	} else {
		PTT_NOTE(4u);
		if (ptt_state < PTT_ARMED || (ptt_state == PTT_HELD && changed)) {
			ptt_state = PTT_WAIT_HIGH;
		} else if (ptt_state == PTT_ARMED || changed) {
			ptt_state = PTT_TRACKING;
			since = now;
		} else if (ptt_state == PTT_TRACKING && now - since >= 75u) {
#if RT4D_AIR_TX_STAGE_DIAG && CONFIG_AIR
			// A fresh physical attempt invalidates the previous provider result.
			rt4d_air_tx_stage = RT4D_AIR_TX_UNSEEN;
#endif
			ptt_state = PTT_HELD;
			PTT_NOTE(8u);
		}
	}
	ptt_last_edge = edges;
	return ptt_state == PTT_HELD && !ptt_disabled() && rt4d_ptt_edges() == edges;
}

#if RT4D_LOCAL_PTT
// Reading this via K1 necessarily locks PTT. Keep the earlier keypad
// observations so lockout, no contact, and a qualified press differ.
void rt4d_ptt_evidence(uint8_t out[4])
{
	uint8_t state = ptt_state;
	out[0] = (!at32_pin_read(GPIOA, AT32_PIN(PIN_PTT)) ? 1u : 0u) |
		 (rt4d_host_enabled() ? 2u : 0u) | (rt4d_bench_locked() ? 4u : 0u) |
		 (state >= PTT_ARMED ? 8u : 0u) | (state >= PTT_TRACKING ? 16u : 0u) |
		 (state == PTT_HELD ? 32u : 0u) | ((stable & (1u << KEY_PTT)) ? 64u : 0u);
	rt4d_ptt_serial_evidence(out + 1);
	out[1] |= ptt_history;
	out[3] = ptt_presses;
}

// Only non-PTT key events, upstream of debounce, UI and mode selection.
uint8_t rt4d_queue_key(uint16_t id)
{
	if (!id || id >= sizeof test_keys || !rt4d_host_enabled() || !rt4d_bench_locked() ||
	    pending_key || stable || last_raw || ptt_state == PTT_HELD) return 1;
	press_start = hal_millis();
	pending_key = (uint8_t)id;
	return 0;
}

void rt4d_key_evidence(uint8_t out[3])
{
	out[0] = last_key;
	out[1] = pending_key;
	out[2] = press_count;
}

static uint32_t scan_test_key(uint32_t raw, uint32_t now)
{
	uint8_t id = pending_key;
	if (!id) return raw;
	if (raw || !rt4d_host_enabled() || !rt4d_bench_locked()) {
		pending_key = 0;
		return raw;
	}
	if (now - press_start < (id == 6u ? 900u : 155u)) return 1u << test_keys[id];
	if (stable == (1u << test_keys[id])) {
		last_key = id;
		++press_count;
	}
	pending_key = 0;
	return raw;
}
#endif

#endif

static uint32_t scan(void)
{
	// K1 host frames are drained only by host_task: polling the same ring from the keypad scan raced with it
	// (ring cursor and frame buffer shared, no lock) and corrupted long SPI write/read frames.
	uint8_t row_low[KEY_COLS];

	for (uint8_t c = 0; c < KEY_COLS; c++) {
		col_set(c, true);
	}
	// 20 us: a 47 k pull-up and the ribbon's capacitance need more than the 5 us
	// that was here. A side key grounds its line whatever the columns do.
	hal_delay_us(20);
	uint8_t side_low = read_rows_low();
	for (uint8_t c = 0; c < KEY_COLS; c++) {
		col_set(c, false);
		hal_delay_us(20);
		// A held side key would otherwise look like the whole row of the matrix:
		// one press reported as four. Clear that line for this pass.
		row_low[c] = read_rows_low() & (uint8_t)~side_low;
		col_set(c, true);
	}
	uint32_t raw = keymatrix_decode(&matrix, side_low, row_low);
#if RT4D_LOCAL_PTT || defined(RT4D_K1_MAINTENANCE_ONLY)
	uint32_t now = hal_millis();
	if (physical_ptt(now)) raw |= 1u << KEY_PTT;
#if RT4D_LOCAL_PTT
	raw = scan_test_key(raw, now);
#endif
#elif !defined(RT4D_PCM_RX_ONLY)
	if (!rt4d_host_enabled() && !at32_pin_read(GPIOA, AT32_PIN(12))) raw |= 1u << KEY_PTT;
#endif
#if defined(RT4D_KEY_PROBE)
	probe_key(raw & ~last_raw);
#endif
	if (raw == last_raw) {
#if RT4D_LOCAL_PTT
		if ((raw & ~stable) & (1u << KEY_PTT)) {
			PTT_NOTE(16u);
			if (ptt_presses < UINT8_MAX) ptt_presses++;
		}
#endif
		stable = raw;
	}
	last_raw = raw;
	return stable;
}

const hal_input_t rt4d_input = {
	.init = init,
	.scan = scan,
};
