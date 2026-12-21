// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// RT-4D status() bus/stream arbitration (host-testable).
#ifndef RFOUNDRY_RT4D_STATUS_H
#define RFOUNDRY_RT4D_STATUS_H

#include <stdbool.h>

// Whether status() may start a bit-banged BK4819 3-wire RSSI/noise read now. The BK4819 bus read disables
// interrupts for roughly 100 us per register; a continuous HF6853 frame stream (P25/NXDN D1 06+D1 08, ~10.3 KB/s
// at 115200, or normal stock-DMR call/report frames) would lose bytes and corrupt frames if that happens while
// the module owns USART3. The K1 host bridge has the same one-byte-time requirement, standalone VFO calibration
// skips the reads while locked, and native programmed DMR keeps the HF6853 as the call/call-report owner even
// when the host link releases on idle. Analog FM (module parked) still reads RSSI/noise.
static inline bool rt4d_status_bk4819_read_allowed(bool host_enabled, bool air_open, bool vfo_auto_started,
						   bool fm_fallback, bool native_dmr)
{
	if (host_enabled || air_open || native_dmr) {
		return false;
	}
	if (vfo_auto_started && !fm_fallback) {
		return false;
	}
	return true;
}

#endif
