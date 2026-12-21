// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
//
// Ordered digital-mode leave route for the RT-4D VFO auto controller. A live
// M17 or D-STAR call/TX may defer its release: the active route, air-auto
// state and core radio mode must stay untouched until release succeeds. Only
// after the engine has stopped audio, returned its borrowed pools and restored
// the FM route does this clear air_auto and request RADIO_MODE_FM.
#ifndef RFOUNDRY_RT4D_VFO_ROUTE_H
#define RFOUNDRY_RT4D_VFO_ROUTE_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef bool (*rt4d_vfo_leave_fn)(void *ctx);

typedef struct {
	// Return true only when the service released (or was inactive); false when busy deferred it.
	rt4d_vfo_leave_fn release_m17;
	rt4d_vfo_leave_fn release_dstar;
	// Restore the analog FM output route before requesting FM when leaving a non-extended
	// digital lock (P25/NXDN/YSF). Extended releases already restore FM in their service.
	void (*restore_fm)(void *ctx);
	void (*request_fm)(void *ctx);
	void *ctx;
} rt4d_vfo_leave_ops_t;

static inline bool rt4d_vfo_leave_digital_ordered(bool m17_active, bool dstar_ready,
						  const rt4d_vfo_leave_ops_t *ops,
						  bool *air_auto)
{
	if (ops == NULL) {
		return false;
	}
	bool extended_released = false;

	if (m17_active) {
		if (ops->release_m17 == NULL || !ops->release_m17(ops->ctx)) {
			return false;
		}
		extended_released = true;
	} else if (dstar_ready) {
		if (ops->release_dstar == NULL || !ops->release_dstar(ops->ctx)) {
			return false;
		}
		extended_released = true;
	}
	if (!extended_released && ops->restore_fm != NULL) {
		ops->restore_fm(ops->ctx);
	}
	if (air_auto != NULL && *air_auto) {
		*air_auto = false;
		if (ops->request_fm != NULL) {
			ops->request_fm(ops->ctx);
		}
	}
	return true;
}

#ifdef __cplusplus
}
#endif

#endif /* RFOUNDRY_RT4D_VFO_ROUTE_H */
