// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
#include "mode_storage.h"
#include <string.h>

static bool read_slot(void *ctx, uint32_t offset, void *out, uint32_t len)
{
	const mode_storage_t *slot = ctx;
	if (offset > slot->source.size || len > slot->source.size - offset) {
		return false;
	}
	return slot->flash->read(slot->address + offset, out, len);
}

bool mode_storage_open(mode_storage_t *slot, const hal_flash_t *flash, uint32_t address, uint32_t size)
{
	if (slot == NULL) {
		return false;
	}
	memset(slot, 0, sizeof(*slot));
	if (flash == NULL || flash->read == NULL || size < MODE_PACK_HEADER_SIZE ||
	    address > flash->size || size > flash->size - address) {
		return false;
	}
	slot->flash = flash;
	slot->address = address;
	slot->source = (mode_pack_source_t){ .read = read_slot, .ctx = slot, .size = size };
	return true;
}
