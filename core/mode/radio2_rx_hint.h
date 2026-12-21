// SPDX-License-Identifier: MIT
#pragma once
#include <stdbool.h>
#include <stdint.h>

// Several 20 ms callbacks can run inside a single status poll. Remember
// any accepted block for one idle UI wait, independently of live RX.
typedef struct {
	uint32_t start;
	bool pending, visible;
} radio2_rx_hint_t;

static inline bool radio2_rx_hint_poll(radio2_rx_hint_t *h, uint32_t now)
{
	if (h->pending) {
		h->pending = false;
		h->visible = true;
		h->start = now;
	} else if (now - h->start >= 100u) {
		h->visible = false;
	}
	return h->visible;
}
