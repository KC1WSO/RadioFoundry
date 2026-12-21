// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// RX104 shared-pool broker for the M17 voice decoder (m17_rx_voice_mem.h).
// No Codec 2 source or header is included.
#include "config.h"
#include "m17_rx_voice_mem.h"

#include <stdint.h>
#include <string.h>

// Existing RT-4D/core memory interfaces (prototype declarations; the board
// hook is added in boards/rt4d/radio_rt4d.c).
#define M17_VOICE_STORAGE_BYTES 4096u
extern uint8_t *storage_buffer_acquire(void);
extern void storage_buffer_release(void);
extern void *radio_p25_borrow_idle_mem(size_t *len);
extern void radio_p25_return_idle_mem(void);
extern bool radio_p25_running(void);
#if CONFIG_NXDN || defined(RT4D_HOST_TEST)
extern bool radio_nxdn_running(void);
#endif
extern bool rt4d_m17_mode_mem_borrow(void **mem, size_t *len);
extern void rt4d_m17_mode_mem_release(void);

bool m17_rx_voice_mem_acquire(m17_rx_voice_mem_t *out)
{
	uint8_t *storage;
	void *own = NULL;
	void *mode = NULL;
	size_t own_len = 0u;
	size_t mode_len = 0u;

	if (out == NULL) {
		return false;
	}
	memset(out, 0, sizeof(*out));
	if (radio_p25_running()) {
		return false;
	}
#if CONFIG_NXDN || defined(RT4D_HOST_TEST)
	if (radio_nxdn_running()) {
		return false;
	}
#endif
	storage = storage_buffer_acquire();
	if (storage == NULL) {
		return false;
	}
	out->storage_held = true;
	if (((uintptr_t)storage & 7u) != 0u) {
		goto fail;
	}
	// Reserve the P25/NXDN idle memory so P25/NXDN cannot begin on the same
	// buffer while M17 owns it (radio_p25_borrow_idle_mem is exclusive).
	own = radio_p25_borrow_idle_mem(&own_len);
	out->own_mem_held = own != NULL;
	if (!out->own_mem_held || own_len == 0u || ((uintptr_t)own & 7u) != 0u) {
		goto fail;
	}
	out->mode_ctl_held = rt4d_m17_mode_mem_borrow(&mode, &mode_len);
	if (!out->mode_ctl_held || mode == NULL ||
	    mode_len == 0u || ((uintptr_t)mode & 7u) != 0u) {
		goto fail;
	}
	out->mem.segs[0] = storage;
	out->mem.lens[0] = M17_VOICE_STORAGE_BYTES;
	out->mem.segs[1] = own;
	out->mem.lens[1] = own_len;
	out->mem.segs[2] = mode;
	out->mem.lens[2] = mode_len;
	out->mem.nseg = 3u;
	return true;

fail:
	m17_rx_voice_mem_release(out);
	return false;
}

void m17_rx_voice_mem_release(m17_rx_voice_mem_t *mem)
{
	if (mem == NULL) {
		return;
	}
	if (mem->mode_ctl_held) {
		rt4d_m17_mode_mem_release();
		mem->mode_ctl_held = false;
	}
	if (mem->own_mem_held) {
		radio_p25_return_idle_mem();
		mem->own_mem_held = false;
	}
	if (mem->storage_held) {
		storage_buffer_release();
		mem->storage_held = false;
	}
	memset(&mem->mem, 0, sizeof(mem->mem));
}
