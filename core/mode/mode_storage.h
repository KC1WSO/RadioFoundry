// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
#ifndef RFOUNDRY_MODE_STORAGE_H
#define RFOUNDRY_MODE_STORAGE_H

#include "hal_flash.h"
#include "mode_pack.h"

// A read-only view of an explicitly reserved persistent pack slot. The caller owns the
// partition layout and excludes writers while loading; this service never probes,
// erases or writes storage. size is the exact RFMP length, not the partition capacity.
typedef struct {
	const hal_flash_t *flash;
	uint32_t address;
	mode_pack_source_t source;
} mode_storage_t;

bool mode_storage_open(mode_storage_t *slot, const hal_flash_t *flash, uint32_t address, uint32_t size);

#endif
