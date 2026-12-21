// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// The transmit side of an air-framed digital mode's radio core (P25, NXDN: radio_p25.h, radio_nxdn.h), as radio_sm.c
// drives it: one way to key, time, end and refuse a transmission for every such mode (docs/spec/air-interface.md 6).
// Each mode's module fills one table; radio_sm.c picks the table of the mode that runs.
#ifndef RADIO_AIR_H
#define RADIO_AIR_H

#include <stdbool.h>
#include <stdint.h>
#include "codeplug/codeplug.h"

// Common RX call state mask returned by each mode's rx_state callback (radio_sm.c keeps policy/route in charge).
#define RADIO_AIR_RX_ACTIVE	0x01u	// a call on this channel is being received
#define RADIO_AIR_RX_PLAYED	0x02u	// ... and passes the squelch (its voice plays)
#define RADIO_AIR_RX_PENDING	0x04u	// ... waiting for its identifying field (not yet decided)

typedef struct {
	bool (*running)(void);		// the engine runs on this channel
	// The provider can't transmit this mode's profile (it opened for receive only): PTT is refused with
	// TXDENY_AIR_NO_TX before anything is queued. NULL: not checked (the prepare refuses instead)
	bool (*no_tx)(void);
	bool (*tx_prepare)(void);	// the preamble and first frame queued; false: refused
	bool (*tx_go)(void);		// after hal_radio_t.tx(): the provider starts
	void (*tx_stop)(void);		// PTT released: the frame on air is finished, then the end of the transmission
	void (*tx_abort)(void);
	uint8_t (*tx_state)(void);	// air_tx_state_t
	void (*tx_clear)(void);		// after AIR_TX_DONE and hal_radio_t.tx_off()
	bool (*tx_failed)(void);	// at AIR_TX_DONE: the provider's path ended it early (air_session_tx_failed)
	// RX session lifecycle (Mode-library-port step B): common call sites in radio_sm.c dispatch through these
	// same per-mode ops, keeping radio_sm/radio_air_ops in charge and native DMR indication separate.
	bool (*rx_begin)(const channel_t *ch, uint16_t number, uint32_t own_id);
	void (*rx_end)(void);
	bool (*rx_poll)(void *view);
	void (*rx_apply)(const channel_t *ch, uint16_t number, uint32_t own_id);
	uint8_t (*rx_state)(const void *view);	// RADIO_AIR_RX_*
	bool (*rx_speaker)(uint8_t aux);	// mode's speaker-path decision (P25 p2, NXDN ignores)
} radio_air_ops_t;

#endif
