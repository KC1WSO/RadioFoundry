// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
#include "rt4d_pack_slot.h"
#include <string.h>

bool rt4d_pack_slot_view(mode_storage_t *slot, const hal_flash_t *flash,
                         const rt4d_pack_reservation_t *r)
{
    if (!slot)
        return false;
    memset(slot, 0, sizeof(*slot));
    if (!flash || !flash->map || !flash->jedec || !r || !r->jedec ||
        flash->size != 0x1000000u || flash->erase_size != 4096u || flash->jedec() != r->jedec ||
        r->address < 0x320000u || r->address < hal_flash_map_end(flash->map, flash->erase_size) ||
        r->address > flash->size || r->reserved_bytes > flash->size - r->address ||
        ((r->address | r->reserved_bytes) % 4096u) || r->image_bytes < MODE_PACK_HEADER_SIZE ||
        r->image_bytes > r->reserved_bytes || !r->api || !MODE_PACK_BIT(r->mode)) {
        return false;
    }
    return mode_storage_open(slot, flash, r->address, r->image_bytes);
}

bool rt4d_pack_slot_open(mode_storage_t *slot, const hal_flash_t *flash,
                        const rt4d_pack_reservation_t *r, uint32_t window_bytes)
{
    if (slot) memset(slot, 0, sizeof(*slot));
    mode_storage_t probe;
    uint8_t header[MODE_PACK_HEADER_SIZE];
    mode_pack_header_t h;
    if (!slot || !window_bytes || !rt4d_pack_slot_view(&probe, flash, r) ||
        !probe.source.read(probe.source.ctx, 0, header, sizeof(header)) ||
        !mode_pack_header_decode(header, &h) || h.version != MODE_PACK_VERSION ||
        h.api_version != r->api || h.mode_id != r->mode || h.flags & ~MODE_PACK_FLAG_LZ4 ||
        header[10] || header[11] || header[24] || header[25] || header[26] || header[27] ||
        !h.uncompressed_len || h.uncompressed_len > window_bytes || !h.compressed_len ||
        h.compressed_len != r->image_bytes - MODE_PACK_HEADER_SIZE ||
        (!(h.flags & MODE_PACK_FLAG_LZ4) && h.compressed_len != h.uncompressed_len)) {
        return false;
    }
    return mode_storage_open(slot, flash, r->address, r->image_bytes);
}
