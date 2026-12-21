// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// Optional mode/overlay pack manifest, validation and policy decisions for RT-4D multi-mode profiles.
// Host-testable; no RTOS or flash driver calls here. See docs/spec/rt4d-multimode-profiles.md.
#ifndef RFOUNDRY_MODE_PACK_H
#define RFOUNDRY_MODE_PACK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define MODE_PACK_MAGIC0	'R'
#define MODE_PACK_MAGIC1	'F'
#define MODE_PACK_MAGIC2	'M'
#define MODE_PACK_MAGIC3	'P'
#define MODE_PACK_VERSION	1u
#define MODE_PACK_HEADER_SIZE	28u
// IDs 1..3 are radio protocol packs; IDs 4..5 are compressed Configure/Diagnostics overlays.
#define MODE_PACK_MAX_ID	5u
// Header flags. Bit 0: payload is LZ4 block compressed (core/cps/cps_lz4.c). False: stored raw,
// where compressed_len must equal uncompressed_len when expanded.
#define MODE_PACK_FLAG_LZ4	0x01u

// Pack/profile IDs (also usable as a bit index: mode_pack_bit(id))
#define MODE_PACK_ID_NONE	0u
#define MODE_PACK_ID_M17	1u
#define MODE_PACK_ID_YSF	2u
#define MODE_PACK_ID_DSTAR	3u
#define MODE_PACK_ID_CONFIG	4u	// compressed Configure UI overlay
#define MODE_PACK_ID_DIAG	5u	// compressed Diagnostics UI overlay

#define MODE_PACK_BIT(id)	((id) >= 1u && (id) <= MODE_PACK_MAX_ID ? (1u << ((id) - 1u)) : 0u)

typedef struct {
	uint16_t version;
	uint16_t api_version;
	uint8_t mode_id;
	uint8_t flags;
	uint32_t uncompressed_len;
	uint32_t compressed_len;
	uint32_t crc32;		// CRC-32/IEEE over the compressed payload bytes
} mode_pack_header_t;

typedef enum {
	MODE_PACK_OK = 0,
	MODE_PACK_ERR_SHORT,
	MODE_PACK_ERR_MAGIC,
	MODE_PACK_ERR_VERSION,
	MODE_PACK_ERR_API,
	MODE_PACK_ERR_MODE,
	MODE_PACK_ERR_LENGTH,
	MODE_PACK_ERR_CRC,
	MODE_PACK_ERR_BUSY,	// loader only: call/TX active, retry when idle
	MODE_PACK_ERR_EXPAND,	// compressed payload could not be expanded to header length
	MODE_PACK_ERR_FLAGS,
	MODE_PACK_ERR_IO,
} mode_pack_error_t;

typedef enum {
	MODE_PACK_POLICY_PROMPT = 0,	// release default: show detected mode; user confirms load
	MODE_PACK_POLICY_AUTO,		// development default: load automatically when idle
	MODE_PACK_POLICY_SELECTED,	// only enabled packs may be loaded/detected
} mode_pack_policy_t;

typedef enum {
	MODE_PACK_ACT_NONE = 0,		// nothing to do / ignore
	MODE_PACK_ACT_PROMPT,		// ask the user (green OK loads)
	MODE_PACK_ACT_LOAD,		// load/switch pack now
	MODE_PACK_ACT_UNAVAILABLE,	// pack missing or not enabled for this policy
	MODE_PACK_ACT_DEFER,		// radio busy (call/TX): do not swap now
} mode_pack_action_t;

uint32_t mode_pack_crc32(const uint8_t *data, size_t len);

// Read-only persistent storage view (e.g. a bounded SPI NOR slot). Offsets are relative to
// the header; the callback must not access beyond size. The source must remain immutable
// throughout expansion. No compressed-image allocation is needed.
typedef struct {
	bool (*read)(void *ctx, uint32_t offset, void *out, uint32_t len);
	void *ctx;
	uint32_t size;
} mode_pack_source_t;

// Expand from storage using a 64-byte input buffer. The output is unpublished scratch
// until OK; a read/CRC/decode failure may leave partial bytes but sets *out_len to zero.
// This writes RAM, not internal flash. Never execute the window before success.
mode_pack_error_t mode_pack_expand_source(const mode_pack_source_t *source, uint8_t expected_mode,
					 uint16_t supported_api, uint8_t *out, uint32_t out_cap,
					 size_t *out_len);

// Build/parse the fixed big-endian 28-byte manifest header. encode returns false only for bad arguments/buffer.
bool mode_pack_header_encode(uint8_t out[MODE_PACK_HEADER_SIZE], const mode_pack_header_t *h);
bool mode_pack_header_decode(const uint8_t in[MODE_PACK_HEADER_SIZE], mode_pack_header_t *h);

// Validate a complete pack buffer (header + compressed payload) for a target mode and ABI.
// expected_mode 0 accepts any valid mode ID. h_out is filled after header validation.
mode_pack_error_t mode_pack_validate(const uint8_t *buf, size_t len, uint8_t expected_mode,
				     uint16_t supported_api, uint32_t max_uncompressed,
				     mode_pack_header_t *h_out);
// Validate and expand a pack into the output window. LZ4 payloads use the streaming block
// decoder from core/cps/cps_lz4.c; raw payloads are copied when compressed_len == uncompressed_len.
// On success *out_len is the header's uncompressed_len; h_out is optional.
mode_pack_error_t mode_pack_expand(const uint8_t *buf, size_t len, uint8_t expected_mode,
				   uint16_t supported_api, uint32_t max_uncompressed,
				   uint8_t *out, size_t out_cap, size_t *out_len,
				   mode_pack_header_t *h_out);

// True for the compressed Configure/Diagnostics overlay IDs (4/5), never for radio protocol packs.
bool mode_pack_is_overlay(uint8_t mode);

// Policy decisions. installed/enabled are masks of MODE_PACK_BIT(id); busy means a call or TX is active.
// VFO detection and channel selection accept radio protocol packs only; overlays never prompt or use those paths.
mode_pack_action_t mode_pack_detect_action(mode_pack_policy_t policy, uint32_t installed, uint32_t enabled,
					   uint8_t mode, bool busy);
mode_pack_action_t mode_pack_channel_action(mode_pack_policy_t policy, uint32_t installed, uint32_t enabled,
					    uint8_t mode, bool busy);
// Apply the user's green-OK confirmation for a prompt (or an explicit selection).
mode_pack_action_t mode_pack_confirm_action(mode_pack_policy_t policy, uint32_t installed, uint32_t enabled,
					    uint8_t mode, bool busy);
// Configure/Diagnostics overlays load directly when installed and idle. No prompt is defined: UNAVAILABLE means
// fall back to the resident UI, DEFER means a call/TX is active, and LOAD means validate/expand/apply the overlay.
mode_pack_action_t mode_pack_overlay_action(uint32_t installed, uint8_t mode, bool busy);

#endif /* RFOUNDRY_MODE_PACK_H */
