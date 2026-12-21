// SPDX-License-Identifier: MIT
#include "ysf_tx_reservation.h"

#include <string.h>

#include "storage/storage.h"

static uint16_t le16(const uint8_t *p)
{
	return (uint16_t)(p[0] | p[1] << 8);
}

static bool valid_descriptor(const uint8_t *image, size_t len, uint16_t state)
{
	// RFMP already pins the type/API and length. The approval callback
	// pins the complete descriptor plus code. Independently bound every
	// callable entry before publishing any address.
	if (len < YSF_TX_WINDOW_DESC + 2u || le16(image + 10) != state) return false;
	for (unsigned i = 0; i < YSF_TX_WINDOW_ENTRIES; i++) {
		uint16_t offset = le16(image + 12 + 2 * i);
		if ((offset & 1u) || offset < YSF_TX_WINDOW_DESC || offset > len - 2u)
			return false;
	}
	return true;
}

bool ysf_tx_reserve(ysf_tx_reservation *loan, const ysf_tx_reservation_cfg *cfg)
{
	if (!loan || loan->image || !cfg || !cfg->source || !cfg->state_bytes ||
	    cfg->state_bytes > STORAGE_SECTOR - YSF_TX_WINDOW_DESC ||
	    !cfg->idle || !cfg->approved || !cfg->idle(cfg->context))
		return false;
	uint8_t *image = storage_buffer_acquire();
	if (!image) return false;
	uint32_t offset = (STORAGE_SECTOR - cfg->state_bytes) & ~7u;
	size_t len = 0;
	if (mode_pack_expand_source(cfg->source, MODE_PACK_ID_YSF, YSF_TX_WINDOW_ABI,
	                            image, offset, &len) != MODE_PACK_OK ||
	    !valid_descriptor(image, len, cfg->state_bytes) ||
	    !cfg->approved(cfg->context, image, len) || !cfg->idle(cfg->context)) {
		storage_buffer_release();
		return false;
	}
	loan->state = image + offset;
	memset(loan->state, 0, cfg->state_bytes);
	loan->image = image;
	return true;
}

bool ysf_tx_return(ysf_tx_reservation *loan, bool quiescent)
{
	if (!loan || !loan->image) return true;
	if (!quiescent) return false;
	loan->image = NULL;
	loan->state = NULL;
	storage_buffer_release();
	return true;
}
