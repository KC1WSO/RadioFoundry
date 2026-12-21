// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// RT-4D generic discriminator sample path: soft-modem fit over the D1 07 tap description.
#include "disc_rt4d.h"

#include <string.h>

#include "air/air_softmodem.h"
#include "baseband_rt4d.h"

#if RT4D_DISC_RATE_HZ != RT4D_D107_RATE_HZ
#error "disc_rt4d rate must match the D1 07 stream rate"
#endif

// The soft modem's fit checks that the tap has receive callbacks; the integrated provider supplies the actual
// sample clock and queue, so these only witness the fit capability.
static bool tap_start(void)
{
	return true;
}

static uint16_t tap_read(int16_t *buf, uint16_t max)
{
	(void)buf;
	(void)max;
	return 0u;
}

static const hal_baseband_t disc_bb = {
	.rx_rate_hz = RT4D_DISC_RATE_HZ,
	.rx_channels = 1u,
	.rx_lo_hz = RT4D_DISC_BAND_LO_HZ,
	.rx_hi_hz = RT4D_DISC_BAND_HI_HZ,
	.rx_counts_per_khz = RT4D_DISC_COUNTS_PER_KHZ,
	.rx_slope_hz = 0u,
	.rx_hp_hz = 0u,
	.rx_eq = NULL,
	.rx_eq_n = 0u,
	.rx_eq_at = 0u,
	.rx_start = tap_start,
	.rx_read = tap_read,
	.rx_stop = NULL,
};

void rt4d_disc_fill_tap(hal_baseband_t *bb)
{
	if (bb != NULL) {
		memset(bb, 0, sizeof(*bb));
		*bb = disc_bb;
		bb->rx_start = NULL;
		bb->rx_read = NULL;
	}
}

uint32_t rt4d_disc_rx_fit(const air_profile_t *p)
{
	if (p == NULL) {
		return 0u;
	}
	return air_softmodem_rx_fit(p, &disc_bb);
}
