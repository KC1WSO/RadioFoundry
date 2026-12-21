// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// RT-4D normal DMR receive trigger-to-audio route state (VFO auto stock-HF6853 handoff).
//
// The stock HF6853 owns DMR demodulation, call state and its internal vocoder/DAC. After the VFO
// auto detector locks DMR, the board enters stock DMR with the module's own audio route and the
// 0x62 digital monitor enabled; normal module->host 0x62 monitor/call reports keep the call
// route active and refresh the VFO hold (no emulator/test hook, no synthetic call trigger).
// Missing/corrupted initial reports time out and abort the route so the board can re-arm and
// restore analog FM; explicit abort/leave closes an active call without leaking route state or
// holding the storage/own_mem borrow guards. This module is pure so host tests can verify the
// route state and transitions directly.
#ifndef RFOUNDRY_RT4D_DMR_RX_ROUTE_H
#define RFOUNDRY_RT4D_DMR_RX_ROUTE_H

#include <stdbool.h>
#include <stdint.h>

#include "baseband_rt4d.h"

// If the first valid normal 0x62 call report does not arrive after handoff, abort the route.
// Once a valid report is accepted the call stays active until retune/leave/abort (never guess
// call end from absent reports).
#define RT4D_DMR_RX_PENDING_TIMEOUT_MS	1500u
// Recently closed/superseded call identities retained across re-entry to reject late/duplicate
// module 0x62 reports (bounded 2-entry history; a different new call identity is still accepted).
// Two entries are enough to remember both sides of a consecutive A->B call pair within the
// affected target's remaining RAM budget.
#define RT4D_DMR_RX_RETIRED_MAX		2u

typedef struct {
	// Packed state flags + ordered byte metadata ahead of the 32-bit fields; keeps the whole
	// static route at 56 B (was 64 B) so the affected RT-4D profile fits SRAM without losing any
	// multi-call retired-identity history or public field names/behavior.
	bool active : 1;		// stock DMR receive route is open
	bool monitor_on : 1;		// module 0x62 digital monitor requested
	bool call_active : 1;		// a normal 0x62 monitor report has identified a call
	bool digital_route : 1;	// PB10 selects DIG-AFIN, the modem input
	bool speaker_hold : 1;		// keep PA2/speaker enabled while the stock DMR route is active
	uint8_t call_type;
	uint8_t rxcc;
	uint8_t retired_count;
	uint8_t stale_reports;	// rejected late/duplicate/retired-identity 0x62 reports (saturating)
	uint32_t reports;	// accepted 0x62 monitor reports
	uint32_t calls;		// call starts observed (first report or changed identity)
	uint32_t timeouts;	// pending-report timeouts that closed the route
	uint32_t aborts;	// explicit failure aborts while the route was active
	uint32_t last_report_ms;
	uint32_t dest;
	uint32_t src;
	uint8_t retired_call_type[RT4D_DMR_RX_RETIRED_MAX];
	uint8_t retired_rxcc[RT4D_DMR_RX_RETIRED_MAX];
	uint32_t retired_dest[RT4D_DMR_RX_RETIRED_MAX];
	uint32_t retired_src[RT4D_DMR_RX_RETIRED_MAX];
} rt4d_dmr_rx_route_t;

typedef struct {
	bool digital_route;
	bool speaker_hold;
	bool call_active;
	bool call_started;
	bool activity;
	bool timed_out;
	bool aborted;
} rt4d_dmr_rx_route_action_t;

// Audio-route pin intent derived from pure route state: PB10 DIG-AFIN vs BK4819 analog AF,
// PF8 defaults low at entry. Native playback selects DIG-AFOUT separately.
typedef struct {
	bool pb10_digital_af;
	bool pf8_mic_select; // Legacy field name. PF8 switches the speaker source.
	bool pa2_unmute_hold;
} rt4d_dmr_rx_route_pins_t;

void rt4d_dmr_rx_route_init(rt4d_dmr_rx_route_t *r);
// Power-off/power-on/reinit full reset: clear route, speaker/digital hold, call metadata, counters and
// guard state so no stale call/report survives a reset or power cycle. Returns the pre-reset route action.
rt4d_dmr_rx_route_action_t rt4d_dmr_rx_route_reset(rt4d_dmr_rx_route_t *r);
// Successful VFO-auto DMR handoff: open the digital audio route and monitor the module.
rt4d_dmr_rx_route_action_t rt4d_dmr_rx_route_enter(rt4d_dmr_rx_route_t *r, uint32_t now_ms);
// Normal module->host 0x62 monitor/call report. Ignored unless the route is active and monitor is
// on; a different identity starts a new call in the same route (retiring the previous identity),
// while reports matching a retired identity are rejected as stale before any state/activity update.
// A pending route whose first report arrives at/after the 1500 ms deadline expires lazily once and
// rejects that report; a report before 1500 ms wins and cancels timeout for the active call.
rt4d_dmr_rx_route_action_t rt4d_dmr_rx_route_report(rt4d_dmr_rx_route_t *r,
						    const rt4d_bb_monitor_t *report, uint32_t now_ms);
// Poll a route waiting for its first valid report; a missing/corrupted report times out, closes
// the route/call/speaker/digital path and returns timed_out=true so the board can re-arm/FM restore.
rt4d_dmr_rx_route_action_t rt4d_dmr_rx_route_tick(rt4d_dmr_rx_route_t *r, uint32_t now_ms);
// Explicit failure abort (audio/route failure, active-call abort): close route/call/speaker/digital.
rt4d_dmr_rx_route_action_t rt4d_dmr_rx_route_abort(rt4d_dmr_rx_route_t *r);
// Leave DMR / handoff failure / retune: close the route and release the speaker hold.
rt4d_dmr_rx_route_action_t rt4d_dmr_rx_route_leave(rt4d_dmr_rx_route_t *r);
bool rt4d_dmr_rx_route_digital(const rt4d_dmr_rx_route_t *r);
bool rt4d_dmr_rx_route_speaker_hold(const rt4d_dmr_rx_route_t *r);
bool rt4d_dmr_rx_route_active(const rt4d_dmr_rx_route_t *r);
// Resource guard: an active normal DMR route owns the module/audio path and blocks storage/own_mem
// borrowers (D-STAR working set / P25-NXDN idle-memory path / profile switch) until cleanup.
bool rt4d_dmr_rx_route_busy(const rt4d_dmr_rx_route_t *r);
// Pure pin-intent projection: digital PB10/PF8/PA2 state for monitor/open/report/abort/timeout/leave/reset.
rt4d_dmr_rx_route_pins_t rt4d_dmr_rx_route_pins(const rt4d_dmr_rx_route_t *r);

#endif
