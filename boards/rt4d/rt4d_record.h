// SPDX-License-Identifier: MIT
// RT-4D bounded firmware signal recording/export schedule (offline host-testable core).
// Logical five-tap schedule over a shared sample clock and sequence-ID space:
// tap 0 raw ADC/discriminator, 1 pre-slicer baseband, 2 timed symbols/dibits,
// 3 accepted encoded payload/data pre-decode, 4 decoded PCM pre-DAC.
// Records are buffered in caller-owned slots and dumped over a cable endpoint
// with common headers; no forced state, no synthesis, no duplicate records.
#ifndef RT4D_RECORD_H
#define RT4D_RECORD_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define RT4D_RECORD_TAPS 5u
#define RT4D_RECORD_WINDOW_MS 1000u
#define RT4D_RECORD_TOTAL_MS (RT4D_RECORD_TAPS * RT4D_RECORD_WINDOW_MS)
#define RT4D_RECORD_PREROLL_MS 100u
#define RT4D_RECORD_PAYLOAD_MAX 80u
#define RT4D_RECORD_MAGIC 0x52465245u /* "RFRE" big-endian */

typedef struct {
	uint8_t tap;
	uint8_t len;
	uint8_t flags;		/* bit0: pre-roll, bit1: end marker */
	uint16_t seq;		/* shared monotonic sequence ID */
	uint32_t clock_ms;	/* shared sample clock, ms since burst start */
	uint8_t payload[RT4D_RECORD_PAYLOAD_MAX];
} rt4d_record_slot_t;

typedef struct {
	rt4d_record_slot_t *slots;
	uint32_t slot_cap;
	void (*cable_send)(void *ctx, const uint8_t *data, size_t len);
	void *cable_ctx;
	void (*restore_fm)(void *ctx);
	void *fm_ctx;
} rt4d_record_cfg_t;

typedef struct {
	rt4d_record_cfg_t cfg;
	uint32_t start_ms;
	uint32_t last_ms[RT4D_RECORD_TAPS];
	bool have_last[RT4D_RECORD_TAPS];
	uint32_t accepted[RT4D_RECORD_TAPS];
	uint32_t dropped;
	uint32_t total_accepted;
	uint32_t stored;
	uint16_t next_seq;
	uint32_t export_frames;
	uint32_t export_bytes;
	bool started;
	bool stopped;
	bool fm_restored;
} rt4d_record_t;

bool rt4d_record_init(rt4d_record_t *r, const rt4d_record_cfg_t *cfg);
bool rt4d_record_start(rt4d_record_t *r, uint32_t start_ms);
int rt4d_record_offer(rt4d_record_t *r, uint8_t tap, uint32_t t_ms, const uint8_t *payload, uint8_t len);
bool rt4d_record_stop(rt4d_record_t *r, bool dump);
uint32_t rt4d_record_tap_start_ms(const rt4d_record_t *r, uint8_t tap);
void rt4d_record_get_dropped(const rt4d_record_t *r, uint32_t *dropped, uint32_t *seq);
#endif
