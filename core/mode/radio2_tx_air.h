// SPDX-License-Identifier: MIT
#pragma once
#include "radio2_tx.h"
#include "hal_air.h"

// A short YSF call can enqueue header, padded voice and end in one interval.
// Hold symbols (4 per byte), not pointers to reusable framer scratch.
#define RADIO2_PENDING_SYMS 1536u
typedef struct {
	radio2_tx_t tx;
	const hal_air_t *air;
	void *owner;
	bool (*claim)(void *, uint8_t);
	void (*release)(void *, bool);
	uint16_t head, used;
	bool last, done, failed, started;
	uint8_t data[RADIO2_PENDING_SYMS/4];
} radio2_tx_air_t;

// Caller owns the session and zeroes this once. On claim it must open the
// supplied profile exclusively. Caller retains all permission, keying,
// tx_begin and release decisions. This queue never keys a transmitter.
// The service supplies cfg.write and cfg.drained. Abort discards queued data
// through the owner's release callback. No calls from interrupt context.
bool radio2_tx_air_prepare(radio2_tx_air_t *a, const hal_air_t *air, const air_profile_t *profile,
			   const radio2_tx_config_t *cfg, uint32_t now);
// After the owner has received permission and tx_begin succeeded, use a
// fresh media timestamp. If denied or failed, call radio2_tx_abort(&a->tx).
// Owner must synchronously close or drain before allowing another claim.
// Service on the media clock, never solely on the slower UI status poll.
bool radio2_tx_air_started(radio2_tx_air_t *a, uint32_t now);
void radio2_tx_air_event(radio2_tx_air_t *a, const air_event_t *ev);
// Poll with input=false between 20 ms blocks. Retry the same block on WAIT.
radio2_tx_result_t radio2_tx_air_service(radio2_tx_air_t *a, uint32_t now,
					 bool input, const int16_t pcm[160], bool last);

// Offline testing of symbol transport, including D-STAR outer dibits.
#ifdef RADIO2_TX_AIR_BENCH
bool radio2_tx_air_bench_prepare(radio2_tx_air_t *, const hal_air_t *, const air_profile_t *,
				 const radio2_tx_config_t *, uint32_t now);
#endif

// Reads the inactive session's prefilled TX configuration in place.
bool radio2_tx_air_ysf_prepare(radio2_tx_air_t *a, const hal_air_t *air, const air_profile_t *profile,
			       uint32_t now);
radio2_tx_result_t radio2_tx_air_ysf_service(radio2_tx_air_t *a, uint32_t now, bool input);
