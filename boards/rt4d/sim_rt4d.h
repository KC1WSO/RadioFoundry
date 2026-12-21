// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// RT-4D on-chip receive simulator (diagnostic builds): generates synthetic HF6853 5F5F streams on the AT32 so the
// actual radio can exercise parser, VFO auto-detect, P25/NXDN engines, audio bridge and stress paths for hours
// without RF input. Pure generator (no hardware calls here); radio_rt4d.c injects the bytes into the baseband parser.
#ifndef RFOUNDRY_RT4D_SIM_H
#define RFOUNDRY_RT4D_SIM_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
	RT4D_SIM_OFF = 0,
	RT4D_SIM_P25 = 1,	// 4800 sym/s P25 Phase 1 HDU/LDU1/LDU2/TDU loop
	RT4D_SIM_NXDN48 = 2,	// 2400 sym/s NXDN48 loop
	RT4D_SIM_NXDN96 = 3,	// 4800 sym/s NXDN96 loop
	RT4D_SIM_DMR = 4,	// 4800 sym/s DMR TDMA sync-slot loop (VFO detect + stock HF6853 handoff)
	RT4D_SIM_NOISE = 5,	// raw garbage bytes (parser resync/resilience)
	RT4D_SIM_P25P2 = 6,	// P25 Phase 2 synthetic D1 07 call loop: 12 kSa/s 4-bit H-DQPSK samples (360/30 ms)
	RT4D_SIM_YSF = 7,	// 4800 sym/s YSF/C4FM frame-sync stream loop (VFO detect + clear auto-swap)
	RT4D_SIM_M17 = 8,	// 4800 sym/s M17 preamble+LSF+stream-sync frame loop (VFO detect + clear auto-swap)
	RT4D_SIM_DSTAR = 9,	// 4800 sym/s D-STAR GMSK sign-slice preamble/sync + periodic resync loop
} rt4d_sim_mode_t;

#define RT4D_SIM_FLAG_AUDIO	0x01u	// inject 10 ms D1 08 capture frames (silence mu-law 0xFF)
#define RT4D_SIM_FLAG_STRESS	0x02u	// inject malformed 5F5F frames every 16th symbol frame
#define RT4D_SIM_FLAG_BURST	0x04u	// emit symbol frames every 7 ms instead of 30 ms (queue pressure)
#define RT4D_SIM_FLAG_AES	0x08u	// P25/NXDN: use the AES-256 encrypted synthetic stream (test key/KID 1; diag only)
// Modes 7/8/9 emit ordinary 36-byte D1 06 symbol frames per 30 ms carrying deterministic payload with the
// clean-room YSF/M17/D-STAR signatures at their spec cadences (no protocol decoder/audio; detection + mode swap only).
// Mode 6 (RT4D_SIM_P25P2) emits 5F 5F 00 B6 D1 07 <180 nibble bytes> 55 AA per 30 ms: 180 symbols at
// 6000 sym/s as 2 samples/symbol of the 4-level H-DQPSK discriminator staircase (nibbles +-3, +-1). The bursts
// come from the generated flash table boards/rt4d/sim_p25p2.h: a deterministic 6-superframe (72-burst, 2.16 s)
// loop of a complete clear Phase 2 call -- idle, PTT, 4V/2V voice with ESS, MAC_ACTIVE with network status
// broadcast, END_PTT and IDLE on slot 0, slot 1 idle -- with I-ISCH/S-ISCH, DUIDs, S-OEMI sync and scrambling
// applied. It mirrors HF6853 sample mode by suppressing D1 08 capture even when RT4D_SIM_FLAG_AUDIO is set;
// stress injects a malformed D1 07 frame, burst emits every 7 ms, and AES is ignored (no encrypted Phase 2 vector).

#if (defined(RT4D_K1_UPDATE) && !defined(RT4D_FIELD_NO_VECTORS)) || defined(RT4D_HOST_TEST)

void rt4d_sim_start(uint8_t mode, uint8_t flags);
void rt4d_sim_stop(void);
bool rt4d_sim_active(void);
uint8_t rt4d_sim_mode(void);
uint8_t rt4d_sim_flags(void);
// Keep the HF6853 quiet for a settling window after a simulation stops (so a core FM tune's VFO-auto restart does
// not start a real calibration stream until the radio is back on its channel).
void rt4d_sim_holdoff(uint32_t until_ms);
bool rt4d_sim_hf_quiet(uint32_t now_ms);
// Fill out with one complete frame/record when due at now_ms. Returns bytes used (0 when nothing is due).
uint16_t rt4d_sim_frame(uint32_t now_ms, uint8_t *out, uint16_t cap);
void rt4d_sim_get_stats(uint32_t *sym_frames, uint32_t *audio_frames, uint32_t *faults);

#else

static inline void rt4d_sim_start(uint8_t mode, uint8_t flags)
{
	(void)mode;
	(void)flags;
}
static inline void rt4d_sim_stop(void) {}
static inline void rt4d_sim_holdoff(uint32_t until_ms) { (void)until_ms; }
static inline bool rt4d_sim_hf_quiet(uint32_t now_ms) { (void)now_ms; return false; }
static inline bool rt4d_sim_active(void) { return false; }
static inline uint8_t rt4d_sim_mode(void) { return RT4D_SIM_OFF; }
static inline uint8_t rt4d_sim_flags(void) { return 0u; }
static inline uint16_t rt4d_sim_frame(uint32_t now_ms, uint8_t *out, uint16_t cap)
{
	(void)now_ms;
	(void)out;
	(void)cap;
	return 0u;
}
static inline void rt4d_sim_get_stats(uint32_t *s, uint32_t *a, uint32_t *f)
{
	(void)s;
	(void)a;
	(void)f;
}

#endif

#endif
