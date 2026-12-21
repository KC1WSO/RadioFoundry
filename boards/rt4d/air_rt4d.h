// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// RT-4D air interface provider: P25/NXDN symbols over the HF6853 USART3 link.
#ifndef RT4D_AIR_H
#define RT4D_AIR_H

#include "hal_air.h"

extern const hal_air_t rt4d_air;

// Called from the radio task (status poll) to parse HF6853 frames, deliver received symbol chunks and pace TX.
void rt4d_air_service(void);
// Deliver packed acquisition records once, before polling the newly opened NXDN session.
void rt4d_air_nxdn_history(const uint8_t *data, uint8_t bytes, bool mode2400);

// Optional tap of received symbol records while an air session is open (VFO auto-detect keeps its sync detector
// fed from the same stream; called synchronously in the radio task, nsyms = 144 at 4800 or 72 at 2400 sym/s).
typedef void (*rt4d_air_rx_tap_fn)(const uint8_t *frame, uint16_t nsyms, void *ctx);
void rt4d_air_set_rx_tap(rt4d_air_rx_tap_fn fn, void *ctx);
// True while an air session is open (provider active for a P25/NXDN channel).
bool rt4d_air_open(void);
#if RT4D_RX_WITNESS
uint8_t rt4d_air_rx_witness(void);
#endif
// A failed modem transaction left RX or feeder ownership uncertain.
bool rt4d_air_session_lost(void);
// Only a primed native symbol queue may select digital modulation.
bool rt4d_air_tx_primed(void);
// Drain and check the feeder before the board keys its PA.
bool rt4d_air_tx_preflight(void);
// Received symbol records delivered to the air session since boot (diagnostics).
uint32_t rt4d_air_rx_frames(void);

// VFO auto-detect calibration RX stream (B5 opt 6 + BE) outside an air session. No frequency tune here:
// the core's tuned BK4819 receive path supplies the discriminator signal.
#if CONFIG_DSTAR_D107
bool rt4d_air_dstar_start(void);
#endif
#if CONFIG_RT4D_VFO_DUAL12
bool rt4d_air_calibration_samples_start(void);
bool rt4d_air_calibration_dibits(void);
bool rt4d_air_calibration_native(bool slow, bool dmr, bool nxdn, bool p25);
#endif
bool rt4d_air_calibration_start(bool mode2400);
#if CONFIG_M17_VFO_RX
bool rt4d_air_m17_start(void);
#endif
void rt4d_air_calibration_stop(void);
// Strong boot/reboot hook called by baseband on a valid module 0x1A notification: discard RX timing
// base and soft-modem state so the next block starts a fresh discontinuity.
void rt4d_air_on_baseband_boot(void);
// D-STAR voice needs the HF6853 D1 08 audio capture clock beside D1 06 symbols. The standalone
// calibration stream suppresses D1 08 by default; enable it only while the D-STAR decoder runs
// and turn it back off when leaving (false restores the 4-byte B5 opt 6 suppress form).
bool rt4d_air_calibration_audio_capture(bool on);

#if CONFIG_AIR
// Bind the HF6853 P25 Phase 2 H-CPM TX cave adapter as the radio core's Phase 2 TX sink (B5 opt 5 mode 2 /
// opt 2 bursts, 30 ms place pacing, TDMA cfg, start/stop without disturbing the B5 opt 6 RX stream).
bool rt4d_air_p2_tx_bind(void);
#endif

#endif

#if RT4D_AIR_TX_STAGE_DIAG
enum rt4d_air_tx_stage {
	RT4D_AIR_TX_UNSEEN,
	RT4D_AIR_TX_BOARD,
	RT4D_AIR_TX_PREFLIGHT,
	RT4D_AIR_TX_BOARD_AFTER_PREFLIGHT,
	RT4D_AIR_TX_PROVIDER_GATE,
	RT4D_AIR_TX_UPLOAD,
	RT4D_AIR_TX_START,
	RT4D_AIR_TX_STARTED,
	RT4D_AIR_TX_RELEASED,
};
extern volatile uint8_t rt4d_air_tx_stage;
#endif
