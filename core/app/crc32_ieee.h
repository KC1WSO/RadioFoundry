// SPDX-License-Identifier: MIT
#pragma once

#include <stddef.h>
#include <stdint.h>

// Reflected IEEE CRC-32. Pass zero for the first chunk and the returned
// CRC for each subsequent chunk.
uint32_t crc32_ieee_update(uint32_t crc, const void *data, size_t len);
