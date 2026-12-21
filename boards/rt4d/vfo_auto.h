// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// RT-4D VFO modulation auto-detect controller (Task 16a/16c). Wraps the host-tested sync detector with the
// handoff/re-arm state machine and hardware-callback seam: keep the patched HF6853 calibration RX stream
// running while in VFO, auto-enter stock DMR on a DMR lock, keep the stream and start P25/NXDN on their
// locks, auto-swap YSF/M17/D-STAR into their extended VFO mode via board callbacks (or fall back to a
// signature-only DETECTED notice when no swap callback is bound), hold the mode for the re-arm timeout
// after activity, return to auto-detect, and fall back to analog FM after a dwell with no digital lock.
// No RTOS/board calls in this file.
#ifndef RFOUNDRY_RT4D_VFO_AUTO_H
#define RFOUNDRY_RT4D_VFO_AUTO_H

#include <stdbool.h>
#include <stdint.h>

#include "config.h"
#include "vfo_detect.h"
#if CONFIG_RT4D_VFO_DUAL12
#include "soft.h"
#if RT4D_MIXED_CHANNEL_RX
#include "ysf_d107_state.h"
#if CONFIG_M17_VFO_RX
#include "vfo_m17_late.h"
#endif
#endif
#endif

#if RT4D_NXDN_VFO_HISTORY && (!CONFIG_NXDN || !CONFIG_AIR)
#error "RT4D_NXDN_VFO_HISTORY requires CONFIG_NXDN=y and CONFIG_AIR=y"
#endif

#if defined(RT4D_M17_LEAN) && RT4D_M17_LEAN
#define RT4D_VFO_LEAVE_DEFERRAL	1	// non-default reduced M17 profile only
#else
#define RT4D_VFO_LEAVE_DEFERRAL	0
#endif

#if CONFIG_M17_VFO_RX && YSF_MODEM_SINK && RT4D_VFO_LEAVE_DEFERRAL
#define RT4D_VFO_R2_WATCH 1
#else
#define RT4D_VFO_R2_WATCH 0
#endif

#define RT4D_VFO_AUTO_DWELL_MS_DEFAULT	2000u	// no digital sync -> FM analog fallback
#define RT4D_VFO_AUTO_RATE_DEFAULT	4800u	// DMR / P25 / NXDN96 symbol rate

// DMR channel hint used if the lock path has not decoded CC/slot/TG from the
// air interface yet. Zero fields mean "board default".
typedef struct {
	uint8_t cc;
	uint8_t slot;		// 1 or 2 (0 = default)
	uint16_t talkgroup;
} rt4d_vfo_dmr_hint_t;

typedef struct {
	// Configure/start the HF6853 calibration RX symbol stream (B5 opt 6/BE).
	bool (*start_cal_rx)(void *ctx);
	// Leave the calibration RX stream before entering stock HF6853 DMR.
	void (*stop_cal_rx)(void *ctx);
	// Enter the stock HF6853 DMR path with the VFO frequency and channel hint.
#if CONFIG_RT4D_VFO_DUAL12
	bool (*start_native)(bool slow, uint8_t mode, void *ctx);
#endif
	bool (*enter_dmr)(uint32_t rx_hz, const rt4d_vfo_dmr_hint_t *hint, void *ctx);
	void (*leave_dmr)(void *ctx);
	// Start the P25 Phase 1 / NXDN engine on the still-running symbol stream.
	bool (*enter_p25)(uint32_t rx_hz, uint32_t rate_hz, void *ctx);
	bool (*enter_nxdn)(uint32_t rx_hz, uint32_t rate_hz, void *ctx);
	// Clear-protocol extended-mode swap (YSF/M17/D-STAR): switch the core VFO mode/profile while the
	// calibration stream stays running. Optional: NULL keeps signature-only DETECTED notices (prompt path).
	bool (*enter_ysf)(uint32_t rx_hz, uint32_t rate_hz, void *ctx);
	bool (*enter_m17)(uint32_t rx_hz, uint32_t rate_hz, void *ctx);
#if RT4D_VFO_R2_WATCH
	bool (*receiver_idle)(void *ctx); // includes pending decoder audio and radio ownership
#endif
	bool (*enter_dstar)(uint32_t rx_hz, uint32_t rate_hz, void *ctx);
#if RT4D_VFO_LEAVE_DEFERRAL
	// Leave P25/NXDN/YSF/M17/D-STAR and return to the VFO/analog path. Return true when the
	// mode released (or was inactive); false when a live call/TX deferred the release. A
	// deferred leave keeps the controller locked and is retried from tick().
	bool (*leave_digital)(void *ctx);
#else
	// Leave P25/NXDN/YSF/M17/D-STAR and return to the VFO/analog path.
	void (*leave_digital)(void *ctx);
#endif
	// Analog FM receive audio/path on/off. Off while listening for digital sync.
	void (*fm_listen)(bool on, void *ctx);
} rt4d_vfo_auto_ops_t;

typedef struct {
	uint32_t hold_ms;	// 0 = RT4D_VFO_HOLD_MS_DEFAULT (60 s); RT4D_VFO_HOLD_MS_INFINITE = sticky until tune away
	uint32_t dwell_ms;	// 0 = RT4D_VFO_AUTO_DWELL_MS_DEFAULT
	uint32_t rate_hz;	// 0/4800 = DMR/P25/NXDN96; 2400 = NXDN48
	uint8_t profile;	// mode_profile_t: AUTO (0), RADIO1 (baseline), RADIO2 (extended)
#if CONFIG_RT4D_VFO_DUAL12 && defined(RT4D_VFO_REPLAY_MASK)
	uint8_t exclude_modes;	// D107 recognizers: bit 0 FM, bits 1–6 native IDs, bit 7 NXDN48
#endif
	rt4d_vfo_dmr_hint_t dmr;
} rt4d_vfo_auto_config_t;

#define RT4D_VFO_AUTO_EV_FM_FALLBACK	0x01u	// no digital sync for dwell; analog FM online
#define RT4D_VFO_AUTO_EV_LOCK_DMR	0x02u
#define RT4D_VFO_AUTO_EV_LOCK_P25	0x04u
#define RT4D_VFO_AUTO_EV_LOCK_NXDN	0x08u
#define RT4D_VFO_AUTO_EV_SYNC		0x10u	// kept an active P25/NXDN lock alive
#define RT4D_VFO_AUTO_EV_REARM		0x20u	// hold expired; returned to auto-detect
#define RT4D_VFO_AUTO_EV_RETUNE		0x40u	// manual retune reset lock/candidates
#define RT4D_VFO_AUTO_EV_HANDOFF_FAIL	0x80u	// board handoff failed; back to acquire
#define RT4D_VFO_AUTO_EV_DETECT	0x100u	// resident detector identified YSF/M17/D-STAR; no swap callback bound
#define RT4D_VFO_AUTO_EV_PROFILE	0x200u	// Radio 1 / Radio 2 / Auto profile changed; lock released, re-acquiring
#define RT4D_VFO_AUTO_EV_LOCK_YSF	0x400u	// YSF detected and swapped into the extended VFO mode
#define RT4D_VFO_AUTO_EV_LOCK_M17	0x800u	// M17 detected and swapped into the extended VFO mode
#define RT4D_VFO_AUTO_EV_LOCK_DSTAR	0x1000u	// D-STAR detected and swapped into the extended VFO mode
#if RT4D_VFO_LEAVE_DEFERRAL
#define RT4D_VFO_AUTO_EV_STOPPED	0x2000u	// deferred stop completed after leave_digital released
#endif

typedef struct {
	uint32_t events;	// RT4D_VFO_AUTO_EV_*
	uint8_t mode;		// rt4d_vfo_mode_t locked (or re-armed from)
	uint8_t sync_errors;
	uint32_t hz;
} rt4d_vfo_auto_event_t;

typedef enum {
	RT4D_VFO_AUTO_ACQUIRE = 0,
	RT4D_VFO_AUTO_LOCK_DMR,
	RT4D_VFO_AUTO_LOCK_P25,
	RT4D_VFO_AUTO_LOCK_NXDN,
	RT4D_VFO_AUTO_DETECTED,		// YSF/M17/D-STAR identified; prompt for an optional mode pack, no swap callback
	RT4D_VFO_AUTO_LOCK_YSF,		// YSF auto-swapped; calibration stream stays running
	RT4D_VFO_AUTO_LOCK_M17,		// M17 auto-swapped; calibration stream stays running
	RT4D_VFO_AUTO_LOCK_DSTAR,		// D-STAR auto-swapped; calibration stream stays running
} rt4d_vfo_auto_state_t;

typedef struct {
	rt4d_vfo_auto_ops_t ops;
	void *ctx;
#if CONFIG_RT4D_VFO_DUAL12
	rt4d_vfo_detect_t slow;
	soft_state soft;
#if RT4D_MIXED_CHANNEL_RX
	rt4d_ysf_scan_t ysf_scan;
#endif
	uint32_t last_samples_ms;
	uint8_t pending_native;
	uint8_t analog_votes;
	uint8_t signal_kind;	// rt4d_vfo_signal_t, available even with a recognizer excluded
	bool cal_failed; // both attempts refused, cleared by samples or a fresh start
	bool cal_retry; // one deferred attempt after an explicit start failure
#endif
	rt4d_vfo_detect_t detect;
#if RT4D_NXDN_VFO_HISTORY || YSF_MODEM_SINK
	// Four 4800 or eight 2400 sym/s records. YSF needs the preceding
	// header. NXDN needs two prior frame syncs and the lock record.
	union {
#if RT4D_MIXED_CHANNEL_RX && CONFIG_M17_VFO_RX
		// D107 acquisition ends before the native D106 history and
		// alternate receiver begin. YSF prefix tracking runs in parallel.
		rt4d_m17_late_t late;
#endif
		struct {
			uint8_t history[4 * 36];
#if RT4D_VFO_R2_WATCH
			rt4d_vfo_detect_t alternate;
			uint32_t alternate_ms;
#endif
		};
	};
	uint8_t history_bytes;
#endif
	rt4d_vfo_auto_config_t cfg;
	uint32_t hz;
	uint32_t tune_ms;
	uint32_t last_activity_ms;
	uint8_t state;		// rt4d_vfo_auto_state_t
	uint8_t profile;	// mode_profile_t (current, normalized)
	bool fm_fallback;
#if RT4D_IDLE_WATCH
	bool dmr_watch; // Reacquire on the same frequency without dwell-based FM fallback.
#endif
	bool started;
#if RT4D_VFO_LEAVE_DEFERRAL
	uint8_t pending_op;		// internal: leave transition deferred by busy leave_digital
	uint8_t pending_profile;
	bool pending_handoff_fail;
	uint32_t pending_hz;
#endif
} rt4d_vfo_auto_t;

// Init the controller and detector. The caller starts it with rt4d_vfo_auto_tune().
bool rt4d_vfo_auto_init(rt4d_vfo_auto_t *a, const rt4d_vfo_auto_ops_t *ops, void *ctx,
			const rt4d_vfo_auto_config_t *cfg);
// Manual retune/VFO change: leave any digital lock, reset detector candidates and
// restart acquisition at hz immediately (FM fallback dwell restarts).
uint32_t rt4d_vfo_auto_tune(rt4d_vfo_auto_t *a, uint32_t hz, uint32_t now_ms,
			    rt4d_vfo_auto_event_t *ev);
#if CONFIG_RT4D_VFO_DUAL12
// Radio task only, after draining queued samples and checking ownership.
// Returns true only if the deferred attempt succeeded.
bool rt4d_vfo_auto_retry_cal(rt4d_vfo_auto_t *a, uint32_t now_ms);
uint32_t rt4d_vfo_auto_samples(rt4d_vfo_auto_t *a, const uint8_t *data, bool gap,
			       uint32_t now, rt4d_vfo_auto_event_t *ev);
// Optional caller-owned rolling window, valid on the acquisition loan only.
typedef struct { uint8_t dibits[3 * 36]; } rt4d_fast_window_t;
uint32_t rt4d_vfo_auto_samples_save(rt4d_vfo_auto_t *a, const uint8_t *data, bool gap,
			       uint32_t now, rt4d_vfo_auto_event_t *ev, rt4d_fast_window_t *window);
uint32_t rt4d_vfo_auto_handoff(rt4d_vfo_auto_t *a, uint32_t now, rt4d_vfo_auto_event_t *ev);
#endif
// Before the first valid D106 record after loss. Keep the held mode and dwell.
void rt4d_vfo_auto_hard_gap(rt4d_vfo_auto_t *a);
// Feed one packed hard-dibit symbol chunk (36 bytes = 144 symbols; NXDN48 may use 18).
// Returns the RT4D_VFO_AUTO_EV_* mask and fills ev if non-NULL.
uint32_t rt4d_vfo_auto_feed(rt4d_vfo_auto_t *a, const uint8_t *syms, uint16_t nsyms,
			    uint32_t now_ms, rt4d_vfo_auto_event_t *ev);
// Tick for dwell fallback and re-arm hold. Call periodically from the radio task.
uint32_t rt4d_vfo_auto_tick(rt4d_vfo_auto_t *a, uint32_t now_ms, rt4d_vfo_auto_event_t *ev);
// Report call/carrier activity while a digital lock is active (e.g. stock DMR
// call start/end) so the hold timer restarts.
void rt4d_vfo_auto_activity(rt4d_vfo_auto_t *a, uint32_t now_ms);
// After feeding queued records, switch at 800 ms unless awaiting confirmation. Radio 2 stays at 4800.
// elapsed_ms starts at calibration completion. Neither a candidate nor a switch resets FM dwell.
bool rt4d_vfo_auto_rate_due(const rt4d_vfo_auto_t *a, uint32_t elapsed_ms);
// Switch the detector symbol rate while acquiring (4800 = DMR/P25/NXDN96, 2400 = NXDN48). Resets candidates/
// history at the new rate; a locked or detected controller keeps its rate until re-armed.
void rt4d_vfo_auto_set_rate(rt4d_vfo_auto_t *a, uint32_t rate_hz, uint32_t now_ms,
			    rt4d_vfo_auto_event_t *ev);
// Refresh the acquisition dwell / active-hold reference after a blocking board callback
// (cold HF6853 boot, calibration start/stop, DMR/P25 handoff) completes. Call with the
// post-callback clock so stale pre-boot time cannot expire a fresh acquisition immediately.
void rt4d_vfo_auto_after_block(rt4d_vfo_auto_t *a, uint32_t now_ms);
// Change the Radio mode profile (mode_profile_t: AUTO, RADIO1 baseline, RADIO2 extended).
// If it changed, leaves any current lock/detection safely, restarts acquisition with the
// new allowed mode class, and emits RT4D_VFO_AUTO_EV_PROFILE. Returns 0 for an invalid
// profile value (normalized to AUTO) that equals the current one, or when unchanged.
uint32_t rt4d_vfo_auto_set_profile(rt4d_vfo_auto_t *a, uint8_t profile, uint32_t now_ms,
				   rt4d_vfo_auto_event_t *ev);
#if RT4D_VFO_LEAVE_DEFERRAL
// Leave any lock and stop the calibration stream; returns analog FM to the caller.
// Returns false when leave_digital deferred a live call/TX release; the controller keeps
// its lock/started state and completes the stop from tick() (EV_STOPPED) once idle.
bool rt4d_vfo_auto_stop(rt4d_vfo_auto_t *a);
#else
// Leave any lock and stop the calibration stream; returns analog FM to the caller.
void rt4d_vfo_auto_stop(rt4d_vfo_auto_t *a);
#endif

rt4d_vfo_auto_state_t rt4d_vfo_auto_state(const rt4d_vfo_auto_t *a);
rt4d_vfo_mode_t rt4d_vfo_auto_mode(const rt4d_vfo_auto_t *a);
bool rt4d_vfo_auto_locked(const rt4d_vfo_auto_t *a);
bool rt4d_vfo_auto_fm_fallback(const rt4d_vfo_auto_t *a);
uint32_t rt4d_vfo_auto_hz(const rt4d_vfo_auto_t *a);
uint8_t rt4d_vfo_auto_profile(const rt4d_vfo_auto_t *a);

#endif
