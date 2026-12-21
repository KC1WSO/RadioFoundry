// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
//
// RX104 M17 lifetime broker: lends the three existing shared RT-4D pools to
// the M17 voice decoder while the radio is exclusively in the M17 voice path
// and not in P25/NXDN/D-STAR or a storage job.
//   - storage sector buffer (4,096 B): storage_buffer_acquire/release, storage
//     jobs/writes defer while held (storage_buffer_busy).
//   - P25/NXDN own_mem (2,616 B): exclusive radio_p25_borrow_idle_mem() /
//     return reservation; P25/NXDN begin fail closed while M17 holds it.
//   - D-STAR mode_ctl (2,000 B): board hook refuses while D-STAR is active or
//     mode_ctl is borrowed, and invalidates controller init on release.
// All three are returned in reverse order on release/error.  This is an
// isolated reduced-profile integration; pool lifetime/concurrency review with
// real modes and independent acceptance remain required.
#ifndef RFOUNDRY_M17_RX_VOICE_MEM_H
#define RFOUNDRY_M17_RX_VOICE_MEM_H

#include <stdbool.h>
#include <stddef.h>

#include "m17_rx_voice_lean_backend.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	m17_rx_voice_lean_mem_t mem;
	bool storage_held;
	bool own_mem_held;	// radio_p25_borrow_idle_mem reservation
	bool mode_ctl_held;
} m17_rx_voice_mem_t;

// Acquire all three pool segments in order.  On failure releases anything
// acquired and returns false (mem.nseg stays 0).
bool m17_rx_voice_mem_acquire(m17_rx_voice_mem_t *out);

// Release the pools in reverse order.  Safe on zeroed/partial state.
void m17_rx_voice_mem_release(m17_rx_voice_mem_t *mem);

#ifdef __cplusplus
}
#endif

#endif
