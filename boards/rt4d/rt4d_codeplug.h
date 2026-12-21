// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// RT-4D stock codeplug reader: the 48-byte channel records at SPI 0x004000 that the factory firmware writes and the
// HF6853 0x82 frame consumes (docs/spec/rt4d-codeplug.md). Read-only.
#ifndef RT4D_CODEPLUG_H
#define RT4D_CODEPLUG_H

#include <stdbool.h>
#include <stdint.h>

#define RT4D_STOCK_BASE		0x004000u
#define RT4D_STOCK_RECORD	48u
#define RT4D_STOCK_MAX		1024u
// Encryption keys: 48-byte records at SPI 0x00D000 (the V3.22 stock image reads the key table there, and the
// factory dump confirms it: u8 index, u8 type, 14-byte GBK alias, 32 bytes of key material; 0 = ARC,
// 1 = AES-128, 2 = AES-256). The stock app uploads a selected record with baseband command 0x81.
#define RT4D_STOCK_KEY_BASE	0x00D000u
#define RT4D_STOCK_KEY_RECORD	48u
#define RT4D_STOCK_KEY_MAX	256u

typedef struct {
	char name[17];
	uint32_t tx_hz;
	uint32_t rx_hz;
	uint8_t cc;		// 0..15
	uint8_t slot;		// 0 or 1
	uint8_t power;		// 0 low, 1 high
	uint8_t mode;		// record byte 3
	uint16_t tg;
	uint16_t encrypt_index;	// rec[0x14..0x15]: 1-based key record, 0 = clear (rec[0x1A..0x1D] is the mute code)
	bool flag17;	// the stock's (rec[2] >> 6) bit; meaning unverified
} rt4d_stock_channel_t;

typedef struct {
	uint8_t index;		// record byte 0, 1-based
	uint8_t type;		// 0 ARC, 1 AES-128, 2 AES-256
	char alias[15];
	uint8_t value[32];	// key material, value_len bytes
	uint8_t value_len;	// 5, 16 or 32
} rt4d_stock_key_t;

#if defined(RT4D_HOST_TEST)
// Test seams for the stock flash key table, the open-firmware channel/key lookup and baseband key commands
// (NULL: the host stubs, no baseband / no match).
extern bool (*rt4d_host_stock_read_key)(uint16_t index, rt4d_stock_key_t *out);
extern bool (*rt4d_host_key_load)(uint8_t index, uint8_t record_type, const uint8_t *material, uint8_t material_len);
extern bool (*rt4d_host_key_clear)(void);
extern bool (*rt4d_host_cp_dmr_key_plan)(uint32_t rx_hz, uint32_t tx_hz, uint8_t cc, uint8_t slot,
					 bool *keyed, uint8_t *index, uint8_t material[32]);
#endif

// Decode one 48-byte record. False for a blank or malformed record.
bool rt4d_stock_decode(const uint8_t rec[RT4D_STOCK_RECORD], rt4d_stock_channel_t *out);

// Read and decode channel `index` from the data flash.
bool rt4d_stock_read(uint16_t index, rt4d_stock_channel_t *out);

// Number of populated records in the table (a blank slot in the middle does not end the scan).
uint16_t rt4d_stock_count(void);

// Decode one 48-byte encryption-key record. False for blank or malformed records.
bool rt4d_stock_decode_key(const uint8_t rec[RT4D_STOCK_KEY_RECORD], rt4d_stock_key_t *out);

// Read and decode key `index` (0-based slot) from the data flash.
bool rt4d_stock_read_key(uint16_t index, rt4d_stock_key_t *out);

// Build and send the 0x82 channel frame from a stock record (needs the data flash and the baseband link).
bool rt4d_dmr_apply_stock(uint16_t index);

// Find the first stock channel whose air parameters match (rx/tx Hz, colour code, slot).
bool rt4d_stock_find_air(uint32_t rx_hz, uint32_t tx_hz, uint8_t cc, uint8_t slot,
			 rt4d_stock_channel_t *out);

// Per-channel key policy: upload the AES-256 key this stock channel selects with command 0x81, or
// clear the baseband key (0x81 [0, 0]) when the channel selects none or its key record is
// missing/invalid/not AES-256 (ARC and AES-128 are not loaded on this board). Never falls back to
// another channel's key. The operator selects the frequency and encryption mode and is responsible
// for compliance; the firmware does not restrict encryption by frequency.
bool rt4d_stock_apply_key(const rt4d_stock_channel_t *ch);

// Whether this stock channel resolves to a usable AES-256 key (same validation as rt4d_stock_apply_key,
// without sending anything). Used for the channel's voice_encryption setup flag and TX refusal.
bool rt4d_stock_channel_encrypted(const rt4d_stock_channel_t *ch);

// Per-channel AES-256 policy for the open-firmware codeplug (the same image the DM-32 uses): find the matching DMR
// channel and upload/clear its baseband key from the codeplug traffic-key table. False when no open-firmware DMR channel
// matches the air parameters (the caller then falls back to the stock CPS record lookup).
bool rt4d_cp_dmr_key_apply(uint32_t rx_hz, uint32_t tx_hz, uint8_t cc, uint8_t slot);

// Whether the matching open-firmware DMR channel selects a usable AES-256 key (valid 0x25 tag, AES-256 system and
// 32-byte traffic key). *matched is true when an open-firmware DMR channel matches the air parameters; false leaves
// *matched false so the caller can try the stock CPS record lookup. Sends nothing.
bool rt4d_cp_dmr_key_encrypted(uint32_t rx_hz, uint32_t tx_hz, uint8_t cc, uint8_t slot, bool *matched);

#endif
