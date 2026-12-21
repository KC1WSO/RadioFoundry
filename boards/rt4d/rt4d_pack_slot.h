// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
#ifndef RT4D_PACK_SLOT_H
#define RT4D_PACK_SLOT_H
#include "mode/mode_storage.h"

// This descriptor is supplied only by a board-approved reservation, never discovered on chip.
// NULL records that the board has no reservation. The owner must exclude concurrent writers.
typedef struct {
    uint32_t jedec;
    uint32_t address;
    uint32_t reserved_bytes;
    uint32_t image_bytes;
    uint16_t api;
    uint8_t mode;
} rt4d_pack_reservation_t;

// Validate geometry and header using read-only callbacks. The normal loader must still validate
// the payload CRC and bounds and expand into an approved scratch window before publication.
// Geometry-only reservation view. Use a downstream RFMP loader that
// validates the immutable header and payload before publishing data.
bool rt4d_pack_slot_view(mode_storage_t *slot, const hal_flash_t *flash,
                         const rt4d_pack_reservation_t *reservation);
bool rt4d_pack_slot_open(mode_storage_t *slot, const hal_flash_t *flash,
                        const rt4d_pack_reservation_t *reservation, uint32_t window_bytes);
#endif
