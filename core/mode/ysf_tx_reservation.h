// SPDX-License-Identifier: MIT
#ifndef RT4D_YSF_TX_RESERVATION_H
#define RT4D_YSF_TX_RESERVATION_H

#include "mode_pack.h"

enum { YSF_TX_WINDOW_ABI = 4, YSF_TX_WINDOW_DESC = 32, YSF_TX_WINDOW_ENTRIES = 4 };

typedef struct {
	const mode_pack_source_t *source;
	bool (*idle)(void *context);
	// Compare the expanded payload to the target's approved executable
	// image identity. A CRC alone cannot authorize executable code.
	bool (*approved)(void *context, const uint8_t *loaded, size_t bytes);
	void *context;
	uint16_t state_bytes;
} ysf_tx_reservation_cfg;

typedef struct {
	uint8_t *image;
	void *state;
} ysf_tx_reservation;

// Radio-task only. The same storage loan holds packed TX code and state.
// An idle check and explicit image authorization are required before publication.
bool ysf_tx_reserve(ysf_tx_reservation *, const ysf_tx_reservation_cfg *);
// All TX callbacks must have stopped before storage is released.
bool ysf_tx_return(ysf_tx_reservation *, bool quiescent);

#endif
