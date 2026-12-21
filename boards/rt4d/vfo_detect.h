// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// RT-4D VFO modulation auto-detect (required Task 16). This file is the
// host-testable first stage: scan the patched HF6853 hard-dibit stream for DMR
// sync words, require a second sync at a legal TDMA slot spacing to confirm a
// lock (false-lock rejection), and hold the lock for a re-arm timeout after
// the last sync before returning to auto-detect. No RTOS or board calls.
#ifndef RFOUNDRY_RT4D_VFO_DETECT_H
#define RFOUNDRY_RT4D_VFO_DETECT_H

#include <stdbool.h>
#include <stdint.h>

#define RT4D_VFO_HOLD_MS_DEFAULT	60000u	// stay in the detected mode 60 s after the last sync/activity
#define RT4D_VFO_HOLD_MS_INFINITE	0xFFFFFFFFu	// sticky: stay in the detected mode until tune/VFO change
#define RT4D_VFO_DMR_SYNC_SYMS		24u	// 48 bits = 24 dibits
#define RT4D_VFO_DMR_SYNC_ERRORS	4u	// bit errors accepted on a sync word
#define RT4D_VFO_SYNC_SPACING_A		144u	// 30 ms slot
#define RT4D_VFO_SYNC_SPACING_B		288u	// 60 ms TDMA frame / same slot
#define RT4D_VFO_SYNC_SPACING_TOL	2u	// symbols
#define RT4D_VFO_P25_SYNC_SYMS		24u	// 48-bit frame sync (TIA-102.BAAA 8.3)
#define RT4D_VFO_P25_SYNC_SPACING	864u	// 180 ms LDU at 4800 sym/s
#define RT4D_VFO_P25_SYNC_ERRORS	4u	// symbol errors
#define RT4D_VFO_NXDN_SYNC_SYMS		10u	// FSW -3 +1 -3 +3 -3 -3 +3 +3 -1 +3
#define RT4D_VFO_NXDN_SYNC_SPACING	192u	// one NXDN frame (80 ms at 2400, 40 ms at 4800)
#define RT4D_VFO_NXDN_SYNC_ERRORS	2u	// symbol errors
#define RT4D_VFO_NXDN_CONFIRM_HITS	3u	// short FSW needs three frames
// YSF/C4FM: 40-bit frame sync (20 dibits), 100 ms/480-symbol frames (Yaesu digital standards v1.02).
#define RT4D_VFO_YSF_SYNC_SYMS		20u
#define RT4D_VFO_YSF_FRAME_SYMS		480u
#define RT4D_VFO_YSF_SYNC_ERRORS	4u	// bit errors accepted on the 40-bit FS
// M17: 8-symbol frame sync bursts, 192-symbol/40 ms frames (M17 spec Part I/II).
#define RT4D_VFO_M17_SYNC_SYMS		8u
#define RT4D_VFO_M17_FRAME_SYMS		192u
#define RT4D_VFO_M17_PREAMBLE_SYMS	16u	// alternating outer symbols checked before the LSF sync
#define RT4D_VFO_M17_SYNC_ERRORS	1u	// symbol errors accepted on a sync burst
// D-STAR DV: GMSK 4800 bit/s, 20 ms/96-bit frames. The resident detector runs on the sign bit of the
// HF6853 hard-dibit stream (2-level hard decision) and checks the JARL bit-sync preamble + frame sync,
// then refreshes on the periodic data resynchronisation word (every 21 voice frames = 2016 bits).
#define RT4D_VFO_DSTAR_PREAMBLE_BITS	32u
#define RT4D_VFO_DSTAR_SYNC_BITS	15u
#define RT4D_VFO_DSTAR_RESYNC_BITS	2016u	// 21 voice/data frames of 96 bits
#define RT4D_VFO_DSTAR_RESYNC_TOL	8u	// bit slips accepted between resync words
#define RT4D_VFO_MODES			6u	// DMR, P25, NXDN, YSF, M17, D-STAR candidate slots
#define RT4D_VFO_DETECT_MODE_BIT(mode)	((mode) >= RT4D_VFO_MODE_DMR && (mode) <= RT4D_VFO_MODE_DSTAR ? \
					 (uint8_t)(1u << ((mode) - 1u)) : 0u)
#define RT4D_VFO_DETECT_ALL_MODES	(RT4D_VFO_DETECT_MODE_BIT(RT4D_VFO_MODE_DMR) | \
					 RT4D_VFO_DETECT_MODE_BIT(RT4D_VFO_MODE_P25) | \
					 RT4D_VFO_DETECT_MODE_BIT(RT4D_VFO_MODE_NXDN) | \
					 RT4D_VFO_DETECT_MODE_BIT(RT4D_VFO_MODE_YSF) | \
					 RT4D_VFO_DETECT_MODE_BIT(RT4D_VFO_MODE_M17) | \
					 RT4D_VFO_DETECT_MODE_BIT(RT4D_VFO_MODE_DSTAR))

typedef enum {
	RT4D_VFO_MODE_NONE = 0,
	RT4D_VFO_MODE_DMR = 1,
	RT4D_VFO_MODE_P25 = 2,		// P25 Phase 1 C4FM (4800 sym/s)
	RT4D_VFO_MODE_NXDN = 3,		// NXDN48 (2400 sym/s) or NXDN96 (4800 sym/s)
	RT4D_VFO_MODE_YSF = 4,		// Yaesu System Fusion C4FM (4800 sym/s)
	RT4D_VFO_MODE_M17 = 5,		// M17 4FSK (4800 sym/s)
	RT4D_VFO_MODE_DSTAR = 6,	// D-STAR DV GMSK (4800 bit/s, sign-sliced)
} rt4d_vfo_mode_t;

#define RT4D_VFO_EV_LOCK	0x01u	// a mode lock was just confirmed
#define RT4D_VFO_EV_SYNC	0x02u	// a sync kept an existing lock alive
#define RT4D_VFO_EV_REARM	0x04u	// hold expired; returned to auto-detect

typedef struct {
	uint64_t reg;			// last 32 hard symbols, newest in bits 1-0
	uint64_t gmsk_reg;		// last 64 sign bits of the same stream for D-STAR GMSK detection
	uint32_t sym_pos;		// symbols seen since init/reset
	uint32_t last_sync_ms;		// time the last DMR sync was seen
	uint8_t symbols;		// valid symbols shifted into reg (saturates at 24)
	uint8_t mode;			// rt4d_vfo_mode_t while locked, else NONE
	uint8_t sync_errors;		// errors of the last accepted sync
	uint32_t dmr_sync_pos;		// symbol position of a DMR sync awaiting slot-type polarity check
	uint16_t dmr_pre_slot;		// DMR pre-sync slot-type half (burst bits 98..107) of that sync
	uint16_t dmr_post_slot;		// DMR post-sync slot-type half being collected (bits 156..165)
	uint8_t dmr_pending;		// symbols still to collect after a DMR sync (0 = none)
	uint8_t dmr_pending_err;	// errors of the DMR sync awaiting slot-type polarity check
	bool dstar_inverted;		// D-STAR lock matched inverted GMSK polarity (0x09AF sync)
	bool cand_valid[RT4D_VFO_MODES];	// one sync seen, waiting for confirmation
	uint32_t cand_pos[RT4D_VFO_MODES];	// symbol position of that sync's end
	uint8_t cand_hits[RT4D_VFO_MODES];	// syncs seen in the current run
	uint8_t cand_errors[RT4D_VFO_MODES];
	// Configuration survives a detector rearm.
	uint32_t hold_ms;		// re-arm hold after last sync
	uint32_t rate_hz;		// current symbol rate (2400 = NXDN48, 4800 = DMR/P25/NXDN96)
	uint8_t enabled;		// RT4D_VFO_DETECT_MODE_BIT mask; ineligible modes are not scored
} rt4d_vfo_detect_t;

typedef struct {
	uint32_t events;		// RT4D_VFO_EV_*
	uint8_t mode;			// mode locked, synced or just re-armed from
	uint8_t sync_errors;		// errors of the sync that caused the event
} rt4d_vfo_event_t;

// Init at 4800 sym/s with hold timeout (0 uses RT4D_VFO_HOLD_MS_DEFAULT). No lock.
void rt4d_vfo_detect_init(rt4d_vfo_detect_t *d, uint32_t hold_ms);
// Init with an explicit detector symbol rate (2400 = NXDN48; 4800 = DMR/P25/NXDN96).
void rt4d_vfo_detect_init_rate(rt4d_vfo_detect_t *d, uint32_t hold_ms, uint32_t rate_hz);
// Restrict which protocols may be scored (profile mask from RT4D_VFO_DETECT_MODE_BIT).
// Call before feeding a new acquisition/reset; ineligible sync patterns are skipped without
// creating candidates, advancing confirmation or suppressing eligible candidates.
void rt4d_vfo_detect_set_enabled(rt4d_vfo_detect_t *d, uint8_t enabled_mask);
// Manual retune/channel change: forget lock/candidate/history immediately.
void rt4d_vfo_detect_reset(rt4d_vfo_detect_t *d);
// Feed packed hard dibits (four symbols per byte, first symbol in bits 7-6).
// DMR sync candidates are polarity-checked with the surrounding slot-type Golay(20,8)
// codeword before they seed a candidate or refresh a lock (a sign-inverted burst maps
// a valid voice sync to a valid data sync, but corrupts the slot-type codeword).
// Returns the same mask written to ev (or 0); ev may be NULL.
uint32_t rt4d_vfo_detect_feed(rt4d_vfo_detect_t *d, const uint8_t *syms, uint16_t nsyms,
			      uint32_t now_ms, rt4d_vfo_event_t *ev);
// Call periodically for the re-arm timeout. Returns the event mask (0 or
// RT4D_VFO_EV_REARM); ev may be NULL.
uint32_t rt4d_vfo_detect_tick(rt4d_vfo_detect_t *d, uint32_t now_ms, rt4d_vfo_event_t *ev);
rt4d_vfo_mode_t rt4d_vfo_detect_mode(const rt4d_vfo_detect_t *d);
bool rt4d_vfo_detect_locked(const rt4d_vfo_detect_t *d);
// True while a D-STAR lock matched inverted two-level polarity (15-bit sync 0x09AF instead of 0x7650):
// pass DSTAR_POLARITY_INVERTED to dstar_rx_config when opening a decoder on this lock.
bool rt4d_vfo_detect_dstar_inverted(const rt4d_vfo_detect_t *d);

typedef enum {
	RT4D_VFO_SIGNAL_NONE,
	RT4D_VFO_SIGNAL_ANALOG,
	RT4D_VFO_SIGNAL_DIGITAL,
} rt4d_vfo_signal_t;

#endif
