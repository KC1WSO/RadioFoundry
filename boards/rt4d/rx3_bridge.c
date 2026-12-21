// SPDX-License-Identifier: MIT
#ifdef RT4D_PCM_RX_ONLY
#include <string.h>
#include "rx3_bridge.h"

// Separate the capture window from the lifetime of the tuned channel.
static uint8_t window[10], channel[24];
void rx3_begin(void)
{
	memset(window, 0, sizeof window);
	memset(channel, 0, sizeof channel);
}

void rx3_note(uint8_t k, const uint8_t *p)
{
	if (k >= 4) return;
	if (k == 0) {
		if (!window[0]) memcpy(window+1, p, 9);
		if (window[0] != 255) window[0]++;
	}
	if (k < 2 && !channel[k]) memcpy(channel+4+10*k, p, k ? 10 : 9);
	if (channel[k] != 255) channel[k]++;
}

const uint8_t *rx3_snapshot(uint8_t op, uint16_t *n)
{
	if (op == 3 || op == 8) memset(window, 0, sizeof window);
	*n = op == 12 ? sizeof window : sizeof channel;
	return op == 12 ? window : channel;
}
#endif
