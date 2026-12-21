// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// RT-4D VFO modulation auto-detect controller and handoff state machine (Task 16a).
#include "vfo_auto.h"
#if CONFIG_RT4D_VFO_DUAL12
#include "vfo_dual12.h"
#if RT4D_MIXED_CHANNEL_RX
#include "ysf_d107_rx.h"
#include "air/air_syms.h"
#endif
#endif

#include <string.h>

#include "mode/mode_profile.h"

#if RT4D_VFO_LEAVE_DEFERRAL
enum {
	VFO_PENDING_NONE = 0,
	VFO_PENDING_TUNE,
	VFO_PENDING_REARM,
	VFO_PENDING_PROFILE,
	VFO_PENDING_STOP,
};
#endif

static void emit(uint32_t *mask, rt4d_vfo_auto_event_t *ev, uint32_t bits, uint8_t mode,
		 uint8_t sync_errors, uint32_t hz)
{
	*mask |= bits;
	if (ev != NULL) {
		ev->events |= bits;
		ev->mode = mode;
		ev->sync_errors = sync_errors;
		ev->hz = hz;
	}
}

static void clear_event(rt4d_vfo_auto_event_t *ev, uint32_t hz)
{
	if (ev == NULL) {
		return;
	}
	memset(ev, 0, sizeof(*ev));
	ev->hz = hz;
}

static uint32_t hold_ms(const rt4d_vfo_auto_t *a)
{
	return a->cfg.hold_ms != 0u ? a->cfg.hold_ms : RT4D_VFO_HOLD_MS_DEFAULT;
}

static uint32_t dwell_ms(const rt4d_vfo_auto_t *a)
{
	return a->cfg.dwell_ms != 0u ? a->cfg.dwell_ms : RT4D_VFO_AUTO_DWELL_MS_DEFAULT;
}

static uint32_t rate_hz(const rt4d_vfo_auto_t *a)
{
	return a->cfg.rate_hz == 2400u ? 2400u : RT4D_VFO_AUTO_RATE_DEFAULT;
}

// Derive the eligible detector mask from the active profile BEFORE any candidate is scored.
// Auto VFO keeps the eligible class resident; wrong-profile signatures never create a lock or
// DETECTED notice, and Radio 2 skips the DMR/P25/NXDN paths entirely until the profile changes.
static uint8_t profile_detect_mask(uint8_t profile)
{
	uint8_t mask = 0u;

	if (mode_profile_allows_baseline(profile)) {
		mask |= RT4D_VFO_DETECT_MODE_BIT(RT4D_VFO_MODE_DMR);
		mask |= RT4D_VFO_DETECT_MODE_BIT(RT4D_VFO_MODE_P25);
		mask |= RT4D_VFO_DETECT_MODE_BIT(RT4D_VFO_MODE_NXDN);
	}
	if (mode_profile_allows_extended(profile)) {
		mask |= RT4D_VFO_DETECT_MODE_BIT(RT4D_VFO_MODE_YSF);
		mask |= RT4D_VFO_DETECT_MODE_BIT(RT4D_VFO_MODE_M17);
		mask |= RT4D_VFO_DETECT_MODE_BIT(RT4D_VFO_MODE_DSTAR);
	}
	return mask;
}

static bool start_cal(rt4d_vfo_auto_t *a)
{
	bool ok = a->ops.start_cal_rx == NULL || a->ops.start_cal_rx(a->ctx);
#if CONFIG_RT4D_VFO_DUAL12
	a->cal_failed = false;
	a->cal_retry = !ok;
#endif
	return ok;
}

static void stop_cal(rt4d_vfo_auto_t *a)
{
	if (a->ops.stop_cal_rx != NULL) {
		a->ops.stop_cal_rx(a->ctx);
	}
}

static void fm_listen(rt4d_vfo_auto_t *a, bool on)
{
	if (a->ops.fm_listen != NULL) {
		a->ops.fm_listen(on, a->ctx);
	}
}

#if RT4D_VFO_LEAVE_DEFERRAL
static bool leave_lock(rt4d_vfo_auto_t *a)
{
	switch (a->state) {
	case RT4D_VFO_AUTO_LOCK_DMR:
		if (a->ops.leave_dmr != NULL) {
			a->ops.leave_dmr(a->ctx);
		}
		break;
	case RT4D_VFO_AUTO_LOCK_P25:
	case RT4D_VFO_AUTO_LOCK_NXDN:
	case RT4D_VFO_AUTO_LOCK_YSF:
	case RT4D_VFO_AUTO_LOCK_M17:
	case RT4D_VFO_AUTO_LOCK_DSTAR:
		if (a->ops.leave_digital != NULL && !a->ops.leave_digital(a->ctx)) {
			return false;
		}
		break;
	default:
		break;
	}
	return true;
}
#else
static void leave_lock(rt4d_vfo_auto_t *a)
{
	switch (a->state) {
	case RT4D_VFO_AUTO_LOCK_DMR:
		if (a->ops.leave_dmr != NULL) {
			a->ops.leave_dmr(a->ctx);
		}
		break;
	case RT4D_VFO_AUTO_LOCK_P25:
	case RT4D_VFO_AUTO_LOCK_NXDN:
	case RT4D_VFO_AUTO_LOCK_YSF:
	case RT4D_VFO_AUTO_LOCK_M17:
	case RT4D_VFO_AUTO_LOCK_DSTAR:
		if (a->ops.leave_digital != NULL) {
			a->ops.leave_digital(a->ctx);
		}
		break;
	default:
		break;
	}
}
#endif

static void begin_acquire(rt4d_vfo_auto_t *a, uint32_t now_ms)
{
#if RT4D_VFO_R2_WATCH
	a->alternate.enabled = 0;
#endif
	a->state = RT4D_VFO_AUTO_ACQUIRE;
	a->fm_fallback = false;
	a->tune_ms = now_ms;
	a->last_activity_ms = 0u;
#if CONFIG_RT4D_VFO_DUAL12
	a->pending_native = 0;
	a->last_samples_ms = 0;
	memset(&a->soft, 0, sizeof a->soft);
#if RT4D_MIXED_CHANNEL_RX
	memset(&a->ysf_scan, 0, sizeof a->ysf_scan);
#if CONFIG_M17_VFO_RX
	a->late.rejected = true;
#endif
#endif
	a->analog_votes = 0;
	a->signal_kind = RT4D_VFO_SIGNAL_NONE;
	rt4d_vfo_detect_init_rate(&a->slow, hold_ms(a), 2400u);
	rt4d_vfo_detect_set_enabled(&a->slow, RT4D_VFO_DETECT_MODE_BIT(RT4D_VFO_MODE_NXDN));
#endif
	rt4d_vfo_detect_init_rate(&a->detect, hold_ms(a), rate_hz(a));
	rt4d_vfo_detect_set_enabled(&a->detect, profile_detect_mask(a->profile));
}

// Extended locks and DETECTED only ever ran on the still-running calibration stream; stock DMR stops it.
static bool state_keeps_cal(uint8_t state)
{
	return state == RT4D_VFO_AUTO_DETECTED || state == RT4D_VFO_AUTO_LOCK_YSF ||
	       state == RT4D_VFO_AUTO_LOCK_M17 || state == RT4D_VFO_AUTO_LOCK_DSTAR;
}

// Return to acquisition after the hold expires (handoff_fail false) or a failed handoff (true).
static uint32_t rearm(rt4d_vfo_auto_t *a, uint32_t now_ms, rt4d_vfo_auto_event_t *ev,
		      bool handoff_fail)
{
	uint8_t old_mode = a->detect.mode;
	uint8_t old_errors = a->detect.sync_errors;
	uint8_t old_state = a->state;

#if RT4D_VFO_LEAVE_DEFERRAL
	if (!leave_lock(a)) {
		a->pending_op = VFO_PENDING_REARM;
		a->pending_handoff_fail = handoff_fail;
		return 0u;
	}
	a->pending_op = VFO_PENDING_NONE;
#else
	leave_lock(a);
#endif
	// The calibration stream is stopped while stock DMR owns the module; always restart it for auto-detect.
	// P25/NXDN/extended modes only ran on the still-running stream, so leave it running for those states.
	if (!state_keeps_cal(old_state)) {
		(void)start_cal(a);
	}
	begin_acquire(a, now_ms);
	fm_listen(a, false);
	uint32_t mask = 0u;
	uint8_t mode = handoff_fail ? RT4D_VFO_MODE_NONE : old_mode;
	emit(&mask, ev, handoff_fail ? RT4D_VFO_AUTO_EV_HANDOFF_FAIL : RT4D_VFO_AUTO_EV_REARM,
	     mode, handoff_fail ? 0u : old_errors, a->hz);
	return mask;
}

bool rt4d_vfo_auto_init(rt4d_vfo_auto_t *a, const rt4d_vfo_auto_ops_t *ops, void *ctx,
			const rt4d_vfo_auto_config_t *cfg)
{
	if (a == NULL || ops == NULL) {
		return false;
	}
	memset(a, 0, sizeof(*a));
	a->ops = *ops;
	a->ctx = ctx;
	if (cfg != NULL) {
		a->cfg = *cfg;
	}
	if (a->cfg.hold_ms == 0u) {
		a->cfg.hold_ms = RT4D_VFO_HOLD_MS_DEFAULT;
	}
	if (a->cfg.dwell_ms == 0u) {
		a->cfg.dwell_ms = RT4D_VFO_AUTO_DWELL_MS_DEFAULT;
	}
	a->cfg.rate_hz = a->cfg.rate_hz == 2400u ? 2400u : RT4D_VFO_AUTO_RATE_DEFAULT;
	a->cfg.profile = mode_profile_normalize(a->cfg.profile);
	a->profile = a->cfg.profile;
	a->state = RT4D_VFO_AUTO_ACQUIRE;
	rt4d_vfo_detect_init_rate(&a->detect, a->cfg.hold_ms, a->cfg.rate_hz);
	rt4d_vfo_detect_set_enabled(&a->detect, profile_detect_mask(a->profile));
	return true;
}

#if RT4D_VFO_LEAVE_DEFERRAL
static uint32_t apply_tune(rt4d_vfo_auto_t *a, uint32_t hz, uint32_t now_ms,
			   rt4d_vfo_auto_event_t *ev)
{
	begin_acquire(a, now_ms);
#if RT4D_IDLE_WATCH
	a->dmr_watch = false;
#endif
	a->hz = hz;
	a->started = true;
	fm_listen(a, false);
	(void)start_cal(a);
	uint32_t mask = 0u;
	emit(&mask, ev, RT4D_VFO_AUTO_EV_RETUNE, RT4D_VFO_MODE_NONE, 0u, hz);
	return mask;
}
#endif

uint32_t rt4d_vfo_auto_tune(rt4d_vfo_auto_t *a, uint32_t hz, uint32_t now_ms,
			    rt4d_vfo_auto_event_t *ev)
{
	clear_event(ev, hz);
	if (a == NULL) {
		return 0u;
	}
#if RT4D_VFO_LEAVE_DEFERRAL
	if (!leave_lock(a)) {
		a->pending_op = VFO_PENDING_TUNE;
		a->pending_hz = hz;
		clear_event(ev, a->hz);
		return 0u;
	}
	a->pending_op = VFO_PENDING_NONE;
	return apply_tune(a, hz, now_ms, ev);
#else
	leave_lock(a);
	begin_acquire(a, now_ms);
#if RT4D_IDLE_WATCH
	a->dmr_watch = false;
#endif
	a->hz = hz;
	a->started = true;
	fm_listen(a, false);
	(void)start_cal(a);
	uint32_t mask = 0u;
	emit(&mask, ev, RT4D_VFO_AUTO_EV_RETUNE, RT4D_VFO_MODE_NONE, 0u, hz);
	return mask;
#endif
}

static uint32_t lock_event(uint8_t mode)
{
	switch (mode) {
	case RT4D_VFO_MODE_DMR:
		return RT4D_VFO_AUTO_EV_LOCK_DMR;
	case RT4D_VFO_MODE_P25:
		return RT4D_VFO_AUTO_EV_LOCK_P25;
	case RT4D_VFO_MODE_NXDN:
		return RT4D_VFO_AUTO_EV_LOCK_NXDN;
	case RT4D_VFO_MODE_YSF:
		return RT4D_VFO_AUTO_EV_LOCK_YSF;
	case RT4D_VFO_MODE_M17:
		return RT4D_VFO_AUTO_EV_LOCK_M17;
	case RT4D_VFO_MODE_DSTAR:
		return RT4D_VFO_AUTO_EV_LOCK_DSTAR;
	default:
		return 0u;
	}
}

static uint32_t handoff_dmr(rt4d_vfo_auto_t *a, uint32_t now_ms, uint8_t errors,
			    rt4d_vfo_auto_event_t *ev)
{
	// Leave the calibration stream first so stock HF6853 DMR gets the module to itself.
	fm_listen(a, false);
	stop_cal(a);
	bool ok = a->ops.enter_dmr != NULL && a->ops.enter_dmr(a->hz, &a->cfg.dmr, a->ctx);
	if (!ok) {
		return rearm(a, now_ms, ev, true);
	}
	a->state = RT4D_VFO_AUTO_LOCK_DMR;
	a->fm_fallback = false;
	a->last_activity_ms = now_ms;
	uint32_t mask = 0u;
	emit(&mask, ev, RT4D_VFO_AUTO_EV_LOCK_DMR, RT4D_VFO_MODE_DMR, errors, a->hz);
	return mask;
}

static uint32_t handoff_air(rt4d_vfo_auto_t *a, uint32_t now_ms, uint8_t mode, uint8_t errors,
			    rt4d_vfo_auto_event_t *ev)
{
	bool ok;
	if (mode == RT4D_VFO_MODE_P25) {
		ok = a->ops.enter_p25 != NULL && a->ops.enter_p25(a->hz, rate_hz(a), a->ctx);
	} else {
		ok = a->ops.enter_nxdn != NULL && a->ops.enter_nxdn(a->hz, rate_hz(a), a->ctx);
	}
	if (!ok) {
		// The calibration stream is still running for P25/NXDN; drop the lock, mute FM and re-acquire.
		fm_listen(a, false);
		begin_acquire(a, now_ms);
		uint32_t mask = 0u;
		emit(&mask, ev, RT4D_VFO_AUTO_EV_HANDOFF_FAIL, RT4D_VFO_MODE_NONE, 0u, a->hz);
		return mask;
	}
	// P25/NXDN keep the symbol stream; only the analog FM audio path is switched off.
	fm_listen(a, false);
	a->state = mode == RT4D_VFO_MODE_P25 ? RT4D_VFO_AUTO_LOCK_P25 : RT4D_VFO_AUTO_LOCK_NXDN;
	a->fm_fallback = false;
	a->last_activity_ms = now_ms;
	uint32_t mask = 0u;
	emit(&mask, ev, lock_event(mode), mode, errors, a->hz);
	return mask;
}

static uint8_t extended_state(uint8_t mode)
{
	switch (mode) {
	case RT4D_VFO_MODE_YSF:
		return RT4D_VFO_AUTO_LOCK_YSF;
	case RT4D_VFO_MODE_M17:
		return RT4D_VFO_AUTO_LOCK_M17;
	case RT4D_VFO_MODE_DSTAR:
		return RT4D_VFO_AUTO_LOCK_DSTAR;
	default:
		return RT4D_VFO_AUTO_ACQUIRE;
	}
}

typedef bool (*enter_extended_t)(uint32_t, uint32_t, void *);

static enter_extended_t enter_extended(const rt4d_vfo_auto_t *a, uint8_t mode)
{
	switch (mode) {
	case RT4D_VFO_MODE_YSF: return a->ops.enter_ysf;
	case RT4D_VFO_MODE_M17: return a->ops.enter_m17;
	case RT4D_VFO_MODE_DSTAR: return a->ops.enter_dstar;
	default: return NULL;
	}
}

// Clear-protocol extended-mode swap: keep the symbol stream, hand mode/profile to the board, or fail
// back to acquisition (muted FM, fresh dwell) when the board couldn't take the mode.
static uint32_t handoff_extended(rt4d_vfo_auto_t *a, uint32_t now_ms, uint8_t mode, uint8_t errors,
				 rt4d_vfo_auto_event_t *ev, enter_extended_t enter)
{
	if (!enter(a->hz, rate_hz(a), a->ctx)) {
		fm_listen(a, false);
		begin_acquire(a, now_ms);
		uint32_t mask = 0u;
		emit(&mask, ev, RT4D_VFO_AUTO_EV_HANDOFF_FAIL, RT4D_VFO_MODE_NONE, 0u, a->hz);
		return mask;
	}
	fm_listen(a, false);
	a->state = extended_state(mode);
	a->fm_fallback = false;
	a->last_activity_ms = now_ms;
	uint32_t mask = 0u;
	emit(&mask, ev, lock_event(mode), mode, errors, a->hz);
	return mask;
}

static uint32_t dispatch_lock(rt4d_vfo_auto_t *a, rt4d_vfo_event_t dev,
			      uint32_t now_ms, rt4d_vfo_auto_event_t *ev)
{
	bool extended = dev.mode == RT4D_VFO_MODE_YSF || dev.mode == RT4D_VFO_MODE_M17 ||
			dev.mode == RT4D_VFO_MODE_DSTAR;
	bool allowed = extended ? mode_profile_allows_extended(a->profile) :
				  mode_profile_allows_baseline(a->profile);
	if (!allowed) {
		// This profile ignores that mode class: drop the candidate/lock and keep
		// listening. The dwell timer is untouched, so FM fallback still starts.
		rt4d_vfo_detect_reset(&a->detect);
		return 0u;
	}
	if (dev.mode == RT4D_VFO_MODE_DMR) {
		return handoff_dmr(a, now_ms, dev.sync_errors, ev);
	}
	if (dev.mode == RT4D_VFO_MODE_P25 || dev.mode == RT4D_VFO_MODE_NXDN) {
		return handoff_air(a, now_ms, dev.mode, dev.sync_errors, ev);
	}
	if (dev.mode == RT4D_VFO_MODE_YSF || dev.mode == RT4D_VFO_MODE_M17 ||
	    dev.mode == RT4D_VFO_MODE_DSTAR) {
		enter_extended_t enter = enter_extended(a, dev.mode);
		if (enter) {
			// Clear-protocol auto swap: switch the VFO to the extended mode
			// (decoder/audio is a separate pack; status/notice is immediate).
			return handoff_extended(a, now_ms, dev.mode, dev.sync_errors, ev, enter);
		}
		// No swap callback bound: hold the signature-only detection for the UI prompt.
		// Mute the analog FM path while the prompt is pending (no digital noise on the speaker).
		a->state = RT4D_VFO_AUTO_DETECTED;
		a->fm_fallback = false;
		fm_listen(a, false);
		a->last_activity_ms = now_ms;
		uint32_t mask = 0u;
		emit(&mask, ev, RT4D_VFO_AUTO_EV_DETECT, dev.mode, dev.sync_errors, a->hz);
		return mask;
	}
	return 0u;
}

#if CONFIG_RT4D_VFO_DUAL12
static void reset_samples(rt4d_vfo_auto_t *a)
{
	rt4d_vfo_detect_init_rate(&a->detect, hold_ms(a), 4800u);
	rt4d_vfo_detect_set_enabled(&a->detect, profile_detect_mask(a->profile));
	rt4d_vfo_detect_reset(&a->slow);
	memset(&a->soft, 0, sizeof a->soft);
#if RT4D_MIXED_CHANNEL_RX
	memset(&a->ysf_scan, 0, sizeof a->ysf_scan);
#if CONFIG_M17_VFO_RX
	a->late.rejected = true;
#endif
#endif
	a->analog_votes = 0;
	a->signal_kind = RT4D_VFO_SIGNAL_NONE;
	a->pending_native = 0;
}

bool rt4d_vfo_auto_retry_cal(rt4d_vfo_auto_t *a, uint32_t now)
{
	// tune_ms is rebased after blocking setup. Never extend FM dwell,
	// reset a detector or schedule another retry from this attempt.
	if (!a->cal_retry || !a->started || a->state != RT4D_VFO_AUTO_ACQUIRE ||
	    a->pending_native || now - a->tune_ms < 500u) return false;
	a->cal_failed = !a->ops.start_cal_rx || !a->ops.start_cal_rx(a->ctx);
	// Boot may have been reported during the start request. Do not
	// let a failed retry schedule itself indefinitely.
	a->cal_retry = false;
	return !a->cal_failed;
}

uint32_t rt4d_vfo_auto_samples(rt4d_vfo_auto_t *a, const uint8_t *data, bool gap,
			       uint32_t now, rt4d_vfo_auto_event_t *ev)
{
	return rt4d_vfo_auto_samples_save(a, data, gap, now, ev, NULL);
}

uint32_t rt4d_vfo_auto_samples_save(rt4d_vfo_auto_t *a, const uint8_t *data, bool gap,
			       uint32_t now, rt4d_vfo_auto_event_t *ev, rt4d_fast_window_t *window)
{
	clear_event(ev, a->hz);
	if (!a->started || a->state != RT4D_VFO_AUTO_ACQUIRE) return 0;
	a->cal_failed = a->cal_retry = false; // even quiet samples prove that the stream is running
	if (gap || now - a->last_samples_ms > 60u || a->detect.rate_hz != 4800u) {
		reset_samples(a);
		if (window) memset(window, 0, sizeof *window);
	}
	if (a->pending_native) return 0;
	a->last_samples_ms = now;
	if (a->detect.mode && now - a->detect.last_sync_ms > 200u) rt4d_vfo_detect_reset(&a->detect);
	if (a->slow.mode && now - a->slow.last_sync_ms > 200u) rt4d_vfo_detect_reset(&a->slow);
	if (window) memmove(window->dibits, window->dibits+36, 72);
#ifdef RT4D_VFO_REPLAY_MASK
	uint8_t excluded = a->cfg.exclude_modes;
	rt4d_vfo_detect_set_enabled(&a->detect, profile_detect_mask(a->profile) & ~(excluded >> 1));
	rt4d_vfo_detect_set_enabled(&a->slow, (excluded & 0x80u) ? 0 :
				   RT4D_VFO_DETECT_MODE_BIT(RT4D_VFO_MODE_NXDN));
#else
	const uint8_t excluded = 0;
#endif
	rt4d_vfo_signal_t kind;
	uint8_t hard = rt4d_vfo_dual12_analyze(&a->detect, &a->slow, data, now,
					       window ? window->dibits + 72 : NULL, &kind);
	uint8_t soft = soft_feed(&a->soft, data, excluded);
#if RT4D_MIXED_CHANNEL_RX
	// Preserve the header across the decision. Competing digital hits
	// still invalidate acquisition, as for all other discriminator modes.
	if (mode_profile_allows_extended(a->profile) && !(excluded & (1u << RT4D_VFO_MODE_YSF)) &&
	    rt4d_ysf_repeat(&a->ysf_scan, data))
		soft = !soft ? RT4D_VFO_MODE_YSF : 9u;
#if CONFIG_M17_VFO_RX
	// Leave prior decisions alone. Late sync only requests a normal
	// handoff, so profile, transport and decoder admission still apply.
	if (hard || soft) a->late.rejected = true;
	else if (!(excluded & (1u << RT4D_VFO_MODE_M17)) &&
		 rt4d_m17_late_feed(&a->late, data)) hard = RT4D_VFO_MODE_M17;
#endif
#endif
	a->signal_kind = hard || soft ? RT4D_VFO_SIGNAL_DIGITAL : kind;
	// Only fresh, positive analog evidence can vote FM.
	if (!hard && !soft && kind == RT4D_VFO_SIGNAL_ANALOG && !(excluded & 1u)) {
#if RT4D_IDLE_WATCH
		if (a->analog_votes < 2u) ++a->analog_votes;
		if (a->analog_votes == 2u && (a->dmr_watch || !a->fm_fallback)) {
			// The core can decline this poll. Keep watching until its
			// tune commits, and only retry on fresh analog evidence.
			if (!a->fm_fallback) {
				a->fm_fallback = true;
				fm_listen(a, true);
			}
			uint32_t mask = 0;
			emit(&mask, ev, RT4D_VFO_AUTO_EV_FM_FALLBACK, RT4D_VFO_MODE_NONE, 0u, a->hz);
			return mask;
		}
#endif
		return 0;
	}
	a->analog_votes = 0;
	uint8_t hit = hard ? hard : soft;
	if (!hit) return 0;
	if ((hard && soft && hard != soft) || hit > 7u) {
		reset_samples(a);
		return 0;
	}
	uint8_t mode = hit == 7u ? RT4D_VFO_MODE_NXDN : hit;
	if (!(profile_detect_mask(a->profile) & RT4D_VFO_DETECT_MODE_BIT(mode)) ||
	    (excluded & (1u << hit))) return 0;
#if RT4D_MIXED_CHANNEL_RX && CONFIG_M17_VFO_RX && RT4D_VFO_R2_WATCH
	// The Stream sync confirming a hard M17 lock follows the setup by
	// exactly one frame. Save only that frame before the scan loan ends.
	// Never carry partial voice across the switch to native symbols.
	a->history_bytes = 0;
	if (window && mode == RT4D_VFO_MODE_M17 && a->detect.mode == mode) {
		unsigned end = a->detect.cand_pos[mode - 1];
		unsigned age = a->detect.sym_pos - end;
		unsigned need = RT4D_VFO_M17_FRAME_SYMS + RT4D_VFO_M17_SYNC_SYMS;
		if (end >= need && age <= 432u - need) {
			air_syms_copy(a->history, 0, window->dibits, 432u - need - age, RT4D_VFO_M17_FRAME_SYMS);
			if (a->history[0] == 0x55 && a->history[1] == 0xf7)
				a->history_bytes = RT4D_VFO_M17_FRAME_SYMS / 4;
		}
	}
#endif
	a->pending_native = hit;
	uint32_t mask = 0;
	emit(&mask, ev, RT4D_VFO_AUTO_EV_DETECT, mode, 0xffu, a->hz);
	return mask;
}

// Only confirmed decisions from the preceding radio service may transfer
// ownership. A failed stop or setup restarts sample acquisition.
uint32_t rt4d_vfo_auto_handoff(rt4d_vfo_auto_t *a, uint32_t now, rt4d_vfo_auto_event_t *ev)
{
	clear_event(ev, a->hz);
	if (!a->pending_native || !a->started || a->state != RT4D_VFO_AUTO_ACQUIRE) return 0;
	if (now - a->last_samples_ms > 60u) {
		reset_samples(a);
		return 0;
	}
	bool slow = a->pending_native == 7u;
	uint8_t mode = slow ? RT4D_VFO_MODE_NXDN : a->pending_native;
	a->pending_native = 0;
	if (!a->ops.start_native || !a->ops.start_native(slow, mode, a->ctx))
		return rearm(a, now, ev, true);
	if (slow) a->detect = a->slow;
#if RT4D_MIXED_CHANNEL_RX && CONFIG_M17_VFO_RX && RT4D_VFO_R2_WATCH
	a->alternate.enabled = 0; // D106 owns the history union from this point.
#endif
	a->cfg.rate_hz = slow ? 2400u : 4800u;
#if RT4D_NXDN_VFO_HISTORY || YSF_MODEM_SINK
	if (mode != RT4D_VFO_MODE_M17) a->history_bytes = 0;
#endif
	uint8_t errors = a->detect.mode == mode ? a->detect.sync_errors : 0xffu;
	a->detect.mode = mode;
	a->detect.sync_errors = errors;
	a->detect.last_sync_ms = now;
	rt4d_vfo_event_t dev = { .mode = mode, .sync_errors = errors };
	uint32_t mask = dispatch_lock(a, dev, now, ev);
#if RT4D_NXDN_VFO_HISTORY || YSF_MODEM_SINK
	if (mode == RT4D_VFO_MODE_M17) a->history_bytes = 0;
#endif
	if ((mask & RT4D_VFO_AUTO_EV_HANDOFF_FAIL) && mode != RT4D_VFO_MODE_DMR) {
		// Native transport started but the receiver refused admission.
		// Release D106 before asking the board to reacquire on D107.
		stop_cal(a);
		(void)start_cal(a);
	}
	return mask;
}
#endif

void rt4d_vfo_auto_hard_gap(rt4d_vfo_auto_t *a)
{
	if (!a || !a->started || a->state == RT4D_VFO_AUTO_LOCK_DMR) return;
	// A broken prefix is neither a retune nor positive evidence for FM.
	// Preserve confirmed ownership, polarity and the last real sync time.
	uint8_t mode = a->detect.mode;
	bool inverted = a->detect.dstar_inverted;
	uint32_t last = a->detect.last_sync_ms;
	rt4d_vfo_detect_reset(&a->detect);
	a->detect.mode = mode;
	a->detect.dstar_inverted = inverted;
	a->detect.last_sync_ms = last;
#if RT4D_NXDN_VFO_HISTORY || YSF_MODEM_SINK
	a->history_bytes = 0;
#if RT4D_VFO_R2_WATCH
	a->alternate.enabled = 0;
#endif
#endif
}

uint32_t rt4d_vfo_auto_feed(rt4d_vfo_auto_t *a, const uint8_t *syms, uint16_t nsyms,
			    uint32_t now_ms, rt4d_vfo_auto_event_t *ev)
{
	clear_event(ev, a != NULL ? a->hz : 0u);
	if (a == NULL || syms == NULL || !a->started || a->state == RT4D_VFO_AUTO_LOCK_DMR) {
		return 0u;
	}
	rt4d_vfo_event_t dev;
#if RT4D_NXDN_VFO_HISTORY || YSF_MODEM_SINK
	const bool record = nsyms == (rate_hz(a) == 2400u ? 72u : 144u);
	if (!a->detect.sym_pos || !record) {
		a->history_bytes = 0u;
	}
#endif
	uint32_t dmask = rt4d_vfo_detect_feed(&a->detect, syms, nsyms, now_ms, &dev);
#if RT4D_NXDN_VFO_HISTORY || YSF_MODEM_SINK
	bool collect = a->state == RT4D_VFO_AUTO_ACQUIRE;
#if RT4D_VFO_R2_WATCH
	// Only idle D106 receivers share their input. Never release a decoder
	// merely to search, or mix candidate fragments across calls and gaps.
	if (nsyms == 144u && mode_profile_allows_extended(a->profile) &&
	    state_keeps_cal(a->state) && a->state != RT4D_VFO_AUTO_DETECTED &&
	    a->pending_op == VFO_PENDING_NONE && a->ops.receiver_idle &&
	    !dmask && a->ops.receiver_idle(a->ctx)) {
		uint8_t old = a->detect.mode;
		uint8_t mask = profile_detect_mask(MODE_PROFILE_RADIO2) & ~RT4D_VFO_DETECT_MODE_BIT(old);
		if (!a->alternate.enabled || now_ms - a->alternate_ms >= 120u) {
			rt4d_vfo_detect_init_rate(&a->alternate, hold_ms(a), 4800u);
			rt4d_vfo_detect_set_enabled(&a->alternate, mask);
			a->history_bytes = 0u;
		}
		a->alternate_ms = now_ms;
		collect = true;
		if (rt4d_vfo_detect_feed(&a->alternate, syms, nsyms, now_ms, &dev) & RT4D_VFO_EV_LOCK) {
			uint8_t next = dev.mode;
			enter_extended_t enter = enter_extended(a, next);
			if (enter && enter(a->hz, 4800u, a->ctx)) {
				a->detect = a->alternate;
				rt4d_vfo_detect_set_enabled(&a->detect, profile_detect_mask(a->profile));
				a->alternate.enabled = 0;
				a->state = extended_state(next);
				a->last_activity_ms = now_ms;
				uint32_t events = 0;
				emit(&events, ev, lock_event(next), next, dev.sync_errors, a->hz);
				return events;
			}
			// One shared arena. Reopen the idle source once if a failed
			// activation returned its loan. Re-arm if both opens fail.
			a->alternate.enabled = 0;
			enter = enter_extended(a, old);
			if (!enter || !enter(a->hz, 4800u, a->ctx)) return rearm(a, now_ms, ev, true);
			return 0;
		}
	} else a->alternate.enabled = 0;
#endif
	// YSF consumes the lock record immediately. NXDN opens asynchronously,
	// so include its lock record in the history handed to the air session.
	if (collect && record &&
	    (!(dmask & RT4D_VFO_EV_LOCK) || dev.mode == RT4D_VFO_MODE_NXDN)) {
		const size_t bytes = nsyms / 4u;
		if (a->history_bytes == sizeof(a->history)) {
			a->history_bytes -= bytes;
			memmove(a->history, a->history + bytes, a->history_bytes);
		}
		memcpy(a->history + a->history_bytes, syms, bytes);
		a->history_bytes += bytes;
	}
#endif
	if (dmask == 0u) {
		return 0u;
	}
	if ((dmask & RT4D_VFO_EV_LOCK) != 0u && a->state == RT4D_VFO_AUTO_ACQUIRE) {
		return dispatch_lock(a, dev, now_ms, ev);
	}
	if ((dmask & RT4D_VFO_EV_SYNC) != 0u && a->state != RT4D_VFO_AUTO_ACQUIRE) {
		// P25/NXDN/extended detection keep the symbol stream: a later sync refreshes the hold timer.
		a->last_activity_ms = now_ms;
		uint32_t mask = 0u;
		emit(&mask, ev, RT4D_VFO_AUTO_EV_SYNC, a->detect.mode, dev.sync_errors, a->hz);
		return mask;
	}
	return 0u;
}

#if RT4D_VFO_LEAVE_DEFERRAL
static uint32_t apply_profile(rt4d_vfo_auto_t *a, uint8_t next, uint32_t now_ms,
			      rt4d_vfo_auto_event_t *ev);

static uint32_t apply_stop(rt4d_vfo_auto_t *a, rt4d_vfo_auto_event_t *ev)
{
	uint8_t old_mode = a->detect.mode;

	a->pending_op = VFO_PENDING_NONE;
	stop_cal(a);
	begin_acquire(a, a->tune_ms);
#if RT4D_IDLE_WATCH
	a->dmr_watch = false;
#endif
	a->started = false;
	uint32_t mask = 0u;
	emit(&mask, ev, RT4D_VFO_AUTO_EV_STOPPED, old_mode, 0u, a->hz);
	return mask;
}

static uint32_t resume_pending(rt4d_vfo_auto_t *a, uint32_t now_ms, rt4d_vfo_auto_event_t *ev)
{
	switch (a->pending_op) {
	case VFO_PENDING_TUNE:
		if (!leave_lock(a)) {
			return 0u;
		}
		a->pending_op = VFO_PENDING_NONE;
		return apply_tune(a, a->pending_hz, now_ms, ev);
	case VFO_PENDING_REARM:
		return rearm(a, now_ms, ev, a->pending_handoff_fail);
	case VFO_PENDING_PROFILE:
		if (a->pending_profile == a->profile) {
			a->pending_op = VFO_PENDING_NONE;
			return 0u;
		}
		if (!leave_lock(a)) {
			return 0u;
		}
		return apply_profile(a, a->pending_profile, now_ms, ev);
	case VFO_PENDING_STOP:
		if (!leave_lock(a)) {
			return 0u;
		}
		return apply_stop(a, ev);
	default:
		a->pending_op = VFO_PENDING_NONE;
		return 0u;
	}
}
#endif

uint32_t rt4d_vfo_auto_tick(rt4d_vfo_auto_t *a, uint32_t now_ms, rt4d_vfo_auto_event_t *ev)
{
	clear_event(ev, a != NULL ? a->hz : 0u);
	if (a == NULL || !a->started) {
		return 0u;
	}
	uint32_t mask = 0u;

#if RT4D_VFO_LEAVE_DEFERRAL
	if (a->pending_op != VFO_PENDING_NONE) {
		return resume_pending(a, now_ms, ev);
	}
#endif
	if (a->state == RT4D_VFO_AUTO_ACQUIRE) {
#if RT4D_IDLE_WATCH
		if (a->dmr_watch) return mask;
#endif
		if (!a->fm_fallback && (uint32_t)(now_ms - a->tune_ms) >= dwell_ms(a)) {
			a->fm_fallback = true;
			fm_listen(a, true);
			emit(&mask, ev, RT4D_VFO_AUTO_EV_FM_FALLBACK, RT4D_VFO_MODE_NONE, 0u, a->hz);
		}
		return mask;
	}
	uint32_t hold = hold_ms(a);
	if (hold == RT4D_VFO_HOLD_MS_INFINITE) {
		// Sticky: a locked DMR/P25/NXDN/extended mode stays active until manual retune/VFO change.
		// A signature-only DETECTED state (no swap callback/pack) must not mute FM forever,
		// so it still returns to ACQUIRE on the normal timeout.
		if (a->state != RT4D_VFO_AUTO_DETECTED) {
			return 0u;
		}
		hold = RT4D_VFO_HOLD_MS_DEFAULT;
	}
	if ((uint32_t)(now_ms - a->last_activity_ms) < hold) {
		return 0u;
	}
	return rearm(a, now_ms, ev, false);
}

bool rt4d_vfo_auto_rate_due(const rt4d_vfo_auto_t *a, uint32_t elapsed_ms)
{
	if (a == NULL || a->state != RT4D_VFO_AUTO_ACQUIRE || elapsed_ms < 800u) {
		return false;
	}
	// Only NXDN uses 2400 sym/s. Radio 2 can inherit a slow window
	// on profile change. Allow that window to return to 4800.
	if (a->profile == MODE_PROFILE_RADIO2 && a->detect.rate_hz == RT4D_VFO_AUTO_RATE_DEFAULT) {
		return false;
	}
	// Even a stalled stream gets at most six extra 30 ms records to
	// confirm (two 80 ms NXDN48 frames or one 100 ms YSF frame).
	if (elapsed_ms >= 980u) {
		return true;
	}
	const rt4d_vfo_detect_t *d = &a->detect;
	const unsigned n = RT4D_VFO_MODE_NXDN - 1u, y = RT4D_VFO_MODE_YSF - 1u;
	// Require an exact match for the short NXDN sync. Never extend
	// on an old candidate or relax the detector's lock criteria.
	bool nx = d->cand_valid[n] && d->cand_errors[n] == 0u &&
		  d->sym_pos - d->cand_pos[n] < RT4D_VFO_NXDN_SYNC_SPACING;
	bool ysf = d->cand_valid[y] && d->sym_pos - d->cand_pos[y] < RT4D_VFO_YSF_FRAME_SYMS;
	return !nx && !ysf;
}

void rt4d_vfo_auto_set_rate(rt4d_vfo_auto_t *a, uint32_t rate_hz, uint32_t now_ms,
			    rt4d_vfo_auto_event_t *ev)
{
	uint32_t rate = rate_hz == 2400u ? 2400u : RT4D_VFO_AUTO_RATE_DEFAULT;

	clear_event(ev, a != NULL ? a->hz : 0u);
	if (a == NULL || a->state != RT4D_VFO_AUTO_ACQUIRE || a->cfg.rate_hz == rate) {
		return;
	}
	a->cfg.rate_hz = rate;
	rt4d_vfo_detect_init_rate(&a->detect, hold_ms(a), rate);
	rt4d_vfo_detect_set_enabled(&a->detect, profile_detect_mask(a->profile));
	(void)now_ms;
}

void rt4d_vfo_auto_after_block(rt4d_vfo_auto_t *a, uint32_t now_ms)
{
	if (a == NULL || !a->started) {
		return;
	}
	if (a->state == RT4D_VFO_AUTO_ACQUIRE) {
		a->tune_ms = now_ms;
	} else {
		a->last_activity_ms = now_ms;
	}
}

static uint32_t apply_profile(rt4d_vfo_auto_t *a, uint8_t next, uint32_t now_ms,
			      rt4d_vfo_auto_event_t *ev)
{
	uint8_t old_state = a->state;
	uint8_t old_mode = a->detect.mode;
	uint8_t old_errors = a->detect.sync_errors;

#if RT4D_VFO_LEAVE_DEFERRAL
	a->pending_op = VFO_PENDING_NONE;
#endif
#if RT4D_IDLE_WATCH
	// A profile change during reacquisition does not select FM.
	// Keep requiring positive evidence while D107 remains available.
	a->dmr_watch = a->dmr_watch && old_state == RT4D_VFO_AUTO_ACQUIRE &&
		       mode_profile_allows_baseline(next);
#endif
	a->profile = next;
	a->cfg.profile = next;
	// Keep the calibration stream state consistent: only stock DMR stops it; P25/NXDN
	// and extended locks/detection keep it running. A profile change mid-acquisition leaves
	// the already-running stream alone and just resets candidates/dwell.
	if (old_state == RT4D_VFO_AUTO_LOCK_DMR) {
		(void)start_cal(a);
	}
	begin_acquire(a, now_ms);
	if (a->started) {
		fm_listen(a, false);
	}
	uint32_t mask = 0u;
	emit(&mask, ev, RT4D_VFO_AUTO_EV_PROFILE, old_mode, old_errors, a->hz);
	return mask;
}

uint32_t rt4d_vfo_auto_set_profile(rt4d_vfo_auto_t *a, uint8_t profile, uint32_t now_ms,
				   rt4d_vfo_auto_event_t *ev)
{
	clear_event(ev, a != NULL ? a->hz : 0u);
	if (a == NULL) {
		return 0u;
	}
	uint8_t next = mode_profile_normalize(profile);
	if (next == a->profile) {
#if RT4D_VFO_LEAVE_DEFERRAL
		if (a->pending_op == VFO_PENDING_PROFILE) {
			a->pending_op = VFO_PENDING_NONE;
		}
#endif
		return 0u;
	}
#if RT4D_VFO_LEAVE_DEFERRAL
	if (!leave_lock(a)) {
		a->pending_op = VFO_PENDING_PROFILE;
		a->pending_profile = next;
		return 0u;
	}
#else
	leave_lock(a);
#endif
	return apply_profile(a, next, now_ms, ev);
}

void rt4d_vfo_auto_activity(rt4d_vfo_auto_t *a, uint32_t now_ms)
{
	if (a != NULL && a->started && a->state != RT4D_VFO_AUTO_ACQUIRE) {
		a->last_activity_ms = now_ms;
	}
}

#if RT4D_VFO_LEAVE_DEFERRAL
bool rt4d_vfo_auto_stop(rt4d_vfo_auto_t *a)
{
	if (a == NULL || !a->started) {
		return true;
	}
	if (!leave_lock(a)) {
		a->pending_op = VFO_PENDING_STOP;
		return false;
	}
	a->pending_op = VFO_PENDING_NONE;
	stop_cal(a);
	begin_acquire(a, a->tune_ms);
#if RT4D_IDLE_WATCH
	a->dmr_watch = false;
#endif
	a->started = false;
	return true;
}
#else
void rt4d_vfo_auto_stop(rt4d_vfo_auto_t *a)
{
	if (a == NULL || !a->started) {
		return;
	}
	leave_lock(a);
	stop_cal(a);
	begin_acquire(a, a->tune_ms);
#if RT4D_IDLE_WATCH
	a->dmr_watch = false;
#endif
	a->started = false;
}
#endif

rt4d_vfo_auto_state_t rt4d_vfo_auto_state(const rt4d_vfo_auto_t *a)
{
	return a == NULL ? RT4D_VFO_AUTO_ACQUIRE : (rt4d_vfo_auto_state_t)a->state;
}

rt4d_vfo_mode_t rt4d_vfo_auto_mode(const rt4d_vfo_auto_t *a)
{
	return a == NULL ? RT4D_VFO_MODE_NONE : rt4d_vfo_detect_mode(&a->detect);
}

bool rt4d_vfo_auto_locked(const rt4d_vfo_auto_t *a)
{
	return a != NULL && a->started && a->state != RT4D_VFO_AUTO_ACQUIRE;
}

bool rt4d_vfo_auto_fm_fallback(const rt4d_vfo_auto_t *a)
{
	return a != NULL && a->fm_fallback;
}

uint32_t rt4d_vfo_auto_hz(const rt4d_vfo_auto_t *a)
{
	return a == NULL ? 0u : a->hz;
}

uint8_t rt4d_vfo_auto_profile(const rt4d_vfo_auto_t *a)
{
	return a == NULL ? MODE_PROFILE_AUTO : a->profile;
}
