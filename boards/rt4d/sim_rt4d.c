// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// RT-4D on-chip receive simulator: synthetic D1 06/D1 08 5F5F frame generator (sim_rt4d.h).
#include "sim_rt4d.h"

#if (defined(RT4D_K1_UPDATE) && !defined(RT4D_FIELD_NO_VECTORS)) || defined(RT4D_HOST_TEST)
#include <string.h>

#include "baseband_rt4d.h"
#include "sim_vectors.h"
#include "sim_p25p2.h"

#define SIM_SYM_MS		30u
#define SIM_BURST_SYM_MS	7u
#define SIM_AUDIO_MS		10u
#define SIM_AUDIO_LEN		80u
#define SIM_TAP_SYMS		144u
#define SIM_TAP_BYTES		36u
#define SIM_D107_BYTES		RT4D_D107_BYTES
#define SIM_D107_FRAME_BYTES	RT4D_D107_FRAME_BYTES

static struct {
	uint8_t mode;
	uint8_t flags;
	bool timing;
	uint32_t next_sym_ms;
	uint32_t next_audio_ms;
	uint16_t sym_pos;
	uint32_t ext_sym;
	uint16_t audio_pos;
	uint8_t p25p2_burst;
	uint32_t lfsr;
	uint32_t sym_frames;
	uint32_t audio_frames;
	uint32_t faults;
	uint32_t holdoff_until;
} s;

static uint8_t lfsr_byte(void)
{
	s.lfsr ^= s.lfsr << 13;
	s.lfsr ^= s.lfsr >> 17;
	s.lfsr ^= s.lfsr << 5;
	return (uint8_t)(s.lfsr >> 24);
}

static uint8_t stream_byte(const uint8_t *vec, uint16_t len, uint16_t *pos)
{
	uint8_t b = vec[*pos];
	*pos = (uint16_t)(*pos + 1u);
	if (*pos >= len) {
		*pos = 0u;
	}
	return b;
}

static void sym_put(uint8_t *p, uint16_t i, uint8_t d)
{
	uint16_t sh = (uint16_t)(6u - 2u * (i & 3u));
	p[i >> 2] = (uint8_t)((p[i >> 2] & ~(3u << sh)) | ((d & 3u) << sh));
}

static uint16_t build_tap_frame(uint8_t *out, uint16_t cap, uint8_t d1, const uint8_t *payload, uint16_t plen)
{
	uint16_t total = (uint16_t)(4u + 2u + plen + 2u);
	if (cap < total || plen > 0xFFu) {
		return 0u;
	}
	out[0] = 0x5Fu;
	out[1] = 0x5Fu;
	out[2] = 0u;
	out[3] = (uint8_t)(plen + 2u);
	out[4] = 0xD1u;
	out[5] = d1;
	memcpy(out + 6u, payload, plen);
	out[6u + plen] = 0x55u;
	out[7u + plen] = 0xAAu;
	return total;
}

static uint16_t make_d107_frame(uint8_t *out, uint16_t cap);

// Deterministic payload symbol for the clear-protocol extended sims (non-signature positions).
static uint8_t ext_payload_sym(uint32_t idx)
{
	uint32_t x = idx * 747796405u + 2891336453u;

	x = ((x >> ((x >> 28) + 4u)) ^ x) * 277803737u;
	x = (x >> 22) ^ x;
	return (uint8_t)(x & 3u);
}

static void ext_put_sym(uint8_t *data, uint32_t base, uint32_t pos, uint8_t sym)
{
	if (pos >= base && pos < base + SIM_TAP_SYMS) {
		sym_put(data, (uint16_t)(pos - base), sym);
	}
}

static void ext_put_packed(uint8_t *data, uint32_t base, uint32_t pos, unsigned syms, uint64_t pat)
{
	for (unsigned k = 0; k < syms; k++) {
		uint8_t d = (uint8_t)((pat >> (2u * (syms - 1u - k))) & 3u);
		ext_put_sym(data, base, pos + k, d);
	}
}

// D-STAR GMSK sign slice: protocol 1 -> positive dibit 01, 0 -> negative dibit 11.
static void ext_put_gmsk_bits(uint8_t *data, uint32_t base, uint32_t pos, uint32_t word, unsigned nbits)
{
	for (unsigned k = 0; k < nbits; k++) {
		uint8_t bit = (uint8_t)((word >> (nbits - 1u - k)) & 1u);
		ext_put_sym(data, base, pos + k, bit ? 1u : 3u);
	}
}

static void make_extended_symbols(uint8_t data[SIM_TAP_BYTES])
{
	uint32_t base = s.ext_sym;
	uint32_t cycle = 2880u;

	if (s.mode == RT4D_SIM_M17) {
		cycle = 5760u;	// 30 x 192-symbol frames, also 40 x 144-symbol chunks
	} else if (s.mode == RT4D_SIM_DSTAR) {
		cycle = 8064u;	// 56 chunks = 4 x 2016-bit resync intervals
	}
	if (s.ext_sym >= cycle) {
		s.ext_sym = 0u;
		base = 0u;
	}
	memset(data, 0, SIM_TAP_BYTES);
	for (uint32_t i = 0; i < SIM_TAP_SYMS; i++) {
		sym_put(data, (uint16_t)i, ext_payload_sym(base + i));
	}
	if (s.mode == RT4D_SIM_YSF) {
		// 40-bit FS every 480 symbols (100 ms): positions 100, 580, ... 2500.
		for (uint32_t k = 0; k < 6u; k++) {
			ext_put_packed(data, base, 100u + 480u * k, 20u, 0xD471C9634DULL);
		}
	} else if (s.mode == RT4D_SIM_M17) {
		// 16-symbol (+3,-3) preamble + LSF sync at frame 0 of each 10-frame group, stream sync on the rest.
		for (uint32_t k = 0; k < 30u; k++) {
			uint32_t sync_pos = 32u + 192u * k;

			if ((k % 10u) == 0u) {
				for (uint32_t j = 0; j < 16u; j++) {
					ext_put_sym(data, base, sync_pos - 16u + j, (j & 1u) ? 3u : 1u);
				}
				ext_put_packed(data, base, sync_pos, 8u, 0x55F7ULL);
			} else {
				ext_put_packed(data, base, sync_pos, 8u, 0xFF5DULL);
			}
		}
	} else if (s.mode == RT4D_SIM_DSTAR) {
		// 32 alternating preamble bits + 15-bit frame sync 0x7650 once per cycle, and resync words every 2016 bits.
		for (uint32_t k = 0; k < 32u; k++) {
			ext_put_sym(data, base, 50u + k, (k & 1u) ? 3u : 1u);
		}
		ext_put_gmsk_bits(data, base, 82u, 0x7650u, 15u);
		for (uint32_t k = 0; k < 4u; k++) {
			ext_put_gmsk_bits(data, base, 700u + 2016u * k, 0x552D16u, 24u);
		}
	}
	s.ext_sym = (base + SIM_TAP_SYMS) % cycle;
}

static uint16_t make_symbol_frame(uint8_t *out, uint16_t cap)
{
	uint8_t data[SIM_TAP_BYTES];

	memset(data, 0, sizeof(data));
	if (s.mode == RT4D_SIM_NOISE) {
		for (uint16_t i = 0; i < 32u; i++) {
			out[i] = lfsr_byte();
		}
		s.sym_frames++;
		return 32u;
	}
	if ((s.flags & RT4D_SIM_FLAG_STRESS) != 0u && (s.sym_frames % 16u) == 15u) {
		uint8_t bad[] = { 0x5Fu, 0x5Fu, 0x00u, 0x04u, 0xD1u, 0x06u, 0xAAu, 0x55u, 0x55u, 0xAAu };

		if (s.mode == RT4D_SIM_P25P2) {
			bad[5] = 0x07u;
		}
		if (cap < sizeof(bad)) {
			return 0u;
		}
		memcpy(out, bad, sizeof(bad));
		s.sym_frames++;
		s.faults++;
		return (uint16_t)sizeof(bad);
	}
	if (s.mode == RT4D_SIM_P25P2) {
		return make_d107_frame(out, cap);
	}
	bool aes = (s.flags & RT4D_SIM_FLAG_AES) != 0u;
	if (s.mode == RT4D_SIM_P25) {
		const uint8_t *vec = aes ? sim_p25_aes_dibits : sim_p25_dibits;
		uint16_t len = aes ? (uint16_t)sizeof(sim_p25_aes_dibits) : (uint16_t)sizeof(sim_p25_dibits);
		for (uint16_t i = 0; i < SIM_TAP_BYTES; i++) {
			data[i] = stream_byte(vec, len, &s.sym_pos);
		}
	} else if (s.mode == RT4D_SIM_NXDN96) {
		const uint8_t *vec = aes ? sim_nxdn96_aes_dibits : sim_nxdn96_dibits;
		uint16_t len = aes ? (uint16_t)sizeof(sim_nxdn96_aes_dibits) : (uint16_t)sizeof(sim_nxdn96_dibits);
		for (uint16_t i = 0; i < SIM_TAP_BYTES; i++) {
			data[i] = stream_byte(vec, len, &s.sym_pos);
		}
	} else if (s.mode == RT4D_SIM_NXDN48) {
		const uint8_t *vec = aes ? sim_nxdn48_aes_dibits : sim_nxdn48_dibits;
		uint16_t len = aes ? (uint16_t)sizeof(sim_nxdn48_aes_dibits) : (uint16_t)sizeof(sim_nxdn48_dibits);
		for (uint16_t i = 0; i < 18u; i++) {
			data[i] = stream_byte(vec, len, &s.sym_pos);
		}
	} else if (s.mode == RT4D_SIM_DMR) {
		for (uint16_t i = 0; i < SIM_TAP_BYTES; i++) {
			data[i] = lfsr_byte();
		}
		static const uint64_t sync = 0x755FD7DF75F7ULL;
		for (unsigned k = 0; k < 24u; k++) {
			sym_put(data, (uint16_t)(54u + k), (uint8_t)((sync >> (46u - 2u * k)) & 3u));
		}
	} else if (s.mode == RT4D_SIM_YSF || s.mode == RT4D_SIM_M17 || s.mode == RT4D_SIM_DSTAR) {
		make_extended_symbols(data);
	} else {
		return 0u;
	}
	s.sym_frames++;
	return build_tap_frame(out, cap, 0x06u, data, SIM_TAP_BYTES);
}

// One synthetic P25 Phase 2 discriminator block: 180 symbols at 6000 sym/s from the generated call table
// (boards/rt4d/sim_p25p2.h: idle, PTT/MAC/NSB, 3 voice superframes with ESS, END_PTT/IDLE; slot 1 idle), each
// symbol's ideal 4-level H-DQPSK discriminator value (air_sym_level +1/+3/-1/-3) repeated as two 12 kSa/s
// samples packed as identical signed nibbles. The receiver soft modem integrates each symbol's two samples, so this
// is the exact D1 07-equivalent staircase of the H-DQPSK symbol stream without a 24 kSa/s ring/quantizer.
static int8_t d107_symbol(uint8_t burst, uint16_t k)
{
	static const int8_t lv[4] = { 1, 3, -1, -3 };	// dibit 00, 01, 10, 11 (air_sym_level)
	uint8_t b = sim_p25p2_bursts[burst][k >> 2];

	return lv[(b >> (6u - 2u * (k & 3u))) & 3u];
}

static uint16_t make_d107_frame(uint8_t *out, uint16_t cap)
{
	uint8_t burst = s.p25p2_burst;

	if (cap < SIM_D107_FRAME_BYTES) {
		return 0u;
	}
	out[0] = 0x5Fu;
	out[1] = 0x5Fu;
	out[2] = 0u;
	out[3] = RT4D_D107_PAYLOAD_LEN;
	out[4] = 0xD1u;
	out[5] = RT4D_D107_PAYLOAD_TAG;
	for (uint16_t k = 0; k < SIM_D107_BYTES; k++) {
		uint8_t nib = (uint8_t)d107_symbol(burst, k) & 0x0Fu;	// two's complement nibble, both samples of the symbol

		out[6u + k] = (uint8_t)((nib << 4) | nib);
	}
	out[6u + SIM_D107_BYTES] = 0x55u;
	out[7u + SIM_D107_BYTES] = 0xAAu;
	s.p25p2_burst = (uint8_t)(burst + 1u);
	if (s.p25p2_burst >= SIM_P25P2_BURSTS) {
		s.p25p2_burst = 0u;
	}
	s.sym_frames++;
	return SIM_D107_FRAME_BYTES;
}

static uint16_t make_audio_frame(uint8_t *out, uint16_t cap)
{
	uint8_t ulaw[SIM_AUDIO_LEN];

	(void)s.audio_pos;
	memset(ulaw, 0xFF, sizeof(ulaw));	// mu-law zero (silence) capture frame
	s.audio_frames++;
	return build_tap_frame(out, cap, 0x08u, ulaw, SIM_AUDIO_LEN);
}

void rt4d_sim_start(uint8_t mode, uint8_t flags)
{
	memset(&s, 0, sizeof(s));
	s.mode = mode;
	s.flags = flags;
	s.lfsr = 0x13579BDFu;
}

void rt4d_sim_stop(void)
{
	s.mode = RT4D_SIM_OFF;
	s.flags = 0u;
	s.timing = false;
}

void rt4d_sim_holdoff(uint32_t until_ms)
{
	s.holdoff_until = until_ms;
}

bool rt4d_sim_hf_quiet(uint32_t now_ms)
{
	if (s.mode != RT4D_SIM_OFF) {
		return true;
	}
	return s.holdoff_until != 0u && (int32_t)(s.holdoff_until - now_ms) > 0;
}

bool rt4d_sim_active(void)
{
	return s.mode != RT4D_SIM_OFF;
}

uint8_t rt4d_sim_mode(void)
{
	return s.mode;
}

uint8_t rt4d_sim_flags(void)
{
	return s.flags;
}

uint16_t rt4d_sim_frame(uint32_t now_ms, uint8_t *out, uint16_t cap)
{
	if (s.mode == RT4D_SIM_OFF || out == NULL || cap == 0u) {
		return 0u;
	}
	if (!s.timing) {
		s.timing = true;
		s.next_sym_ms = now_ms;
		s.next_audio_ms = now_ms + SIM_AUDIO_MS;
	}
	uint32_t sym_ms = (s.flags & RT4D_SIM_FLAG_BURST) != 0u ? SIM_BURST_SYM_MS : SIM_SYM_MS;
	if ((int32_t)(now_ms - s.next_sym_ms) >= 0) {
		s.next_sym_ms += sym_ms;
		if ((int32_t)(now_ms - s.next_sym_ms) > 500) {
			s.next_sym_ms = now_ms + sym_ms;
		}
		return make_symbol_frame(out, cap);
	}
	if (s.mode != RT4D_SIM_NOISE && s.mode != RT4D_SIM_P25P2 && (s.flags & RT4D_SIM_FLAG_AUDIO) != 0u &&
	    (int32_t)(now_ms - s.next_audio_ms) >= 0) {
		s.next_audio_ms += SIM_AUDIO_MS;
		if ((int32_t)(now_ms - s.next_audio_ms) > 500) {
			s.next_audio_ms = now_ms + SIM_AUDIO_MS;
		}
		return make_audio_frame(out, cap);
	}
	return 0u;
}

void rt4d_sim_get_stats(uint32_t *sym_frames, uint32_t *audio_frames, uint32_t *faults)
{
	if (sym_frames != NULL) {
		*sym_frames = s.sym_frames;
	}
	if (audio_frames != NULL) {
		*audio_frames = s.audio_frames;
	}
	if (faults != NULL) {
		*faults = s.faults;
	}
}

#endif
