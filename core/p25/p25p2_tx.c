// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// P25 Phase 2 inbound (uplink) transmit core (p25p2_tx.h, docs/spec/p25-phase2.md 10).
#include "../config.h"
#if CONFIG_P25_PHASE2	// the whole file
#include "p25p2_tx.h"

#include <math.h>
#include <string.h>

#include "../air/air_syms.h"
#include "../fec/rs63.h"

#define TWO_PI		6.283185307179586476925286766559
#define IN_DUID_AT	{ 46, 83, 132, 169 }
#define IN_VOICE_AT	{ 10, 47, 96, 133 }

void p25p2_tx_slot_positions(uint8_t slot, uint8_t out[6])
{
	uint8_t n = 0;

	for (uint8_t pos = 0; pos < P25P2_SF_BURSTS; pos++)
		if (p25p2_in_lch_of(pos) == (slot & 1) && n < 6)
			out[n++] = pos;
	while (n < 6)
		out[n++] = 0xFF;
}

// ── Inbound burst helpers ──
static void put_dibits(uint8_t *burst, uint16_t at, uint32_t word, uint8_t n)
{
	for (uint8_t i = 0; i < n; i++)
		air_sym_put(burst, (uint16_t)(at + i), (uint8_t)((word >> (2 * (n - 1 - i))) & 3));
}

static void in_duid_put(uint8_t *burst, uint8_t duid)
{
	static const uint8_t at[4] = IN_DUID_AT;
	uint8_t w = p25p2_duid_encode(duid);

	for (uint8_t i = 0; i < 4; i++)
		air_sym_put(burst, at[i], (uint8_t)((w >> (6 - 2 * i)) & 3));
}

static void in_pilots_put(uint8_t *burst)
{
	put_dibits(burst, P25P2_IN_SYNC_AT, P25P2_IN_PILOT_P1, 4);
	put_dibits(burst, P25P2_IN_PILOT2_AT, P25P2_IN_PILOT_P2, 4);
}

static void in_sync_put(uint8_t *burst)
{
	// The sync is 22 symbols (44 bits)
	for (uint8_t i = 0; i < P25P2_IN_SYNC_SYMS; i++)
		air_sym_put(burst, (uint16_t)(P25P2_IN_SYNC_AT + i),
			    (uint8_t)((P25P2_IN_IEMI_SYNC >> (2 * (P25P2_IN_SYNC_SYMS - 1 - i))) & 3));
}

static bool in_clear_symbol(uint16_t s, bool signal_burst)
{
	if (s <= 5 || s >= 174)
		return true;			// ramp/guard fill, unmodulated
	if (s >= 6 && s <= 9)
		return true;			// pilot P1 (voice) or start of sync
	if (signal_burst && s >= 6 && s <= 27)
		return true;			// IEMI sync
	if (s == 46 || s == 83 || s == 132 || s == 169)
		return true;			// DUIDs
	if (s >= 170 && s <= 173)
		return true;			// pilot P2
	return false;
}

void p25p2_in_scramble(uint8_t burst[P25P2_BURST_BYTES], uint64_t seed, uint8_t pos, bool signal_burst)
{
	uint64_t state = seed;

	for (uint16_t i = 0; i < (uint16_t)(P25P2_BURST_BITS * pos); i++)
		(void)p25p2_lfsr_next(&state);
	for (uint16_t j = 0; j < P25P2_BURST_BITS; j++) {
		uint8_t bit = p25p2_lfsr_next(&state);

		if (!in_clear_symbol((uint16_t)(j / 2), signal_burst))
			air_bit_put(burst, j, (uint8_t)(air_bit_get(burst, j) ^ bit));
	}
}

void p25p2_in_voice_build(uint8_t burst[P25P2_BURST_BYTES], bool four,
			  const uint8_t frames[4][P25P2_VOICE_BYTES], const uint8_t ess[P25P2_ESS_HEX + P25P2_ESS_PAR],
			  uint8_t ess_b_n, uint64_t seed, uint8_t pos)
{
	static const uint8_t at[4] = IN_VOICE_AT;
	uint8_t n = four ? 4 : 2;

	memset(burst, 0, P25P2_BURST_BYTES);
	in_pilots_put(burst);
	for (uint8_t i = 0; i < n; i++)
		p25p2_voice_put_at(burst, at[i], frames[i]);
	if (four)
		p25p2_ess_b_put(burst, ess + P25P2_ESS_B_HEX * (ess_b_n & 3));
	else
		p25p2_ess_a_put(burst, ess + P25P2_ESS_HEX);
	p25p2_in_scramble(burst, seed, pos, false);
	in_duid_put(burst, four ? P25P2_DUID_4V : P25P2_DUID_2V);
}

void p25p2_in_iemi_encode(uint8_t burst[P25P2_BURST_BYTES], const uint8_t pdu[P25P2_PDU_BYTES])
{
	uint8_t cw[64];
	uint16_t k = 0;

	memset(cw, 0, sizeof cw);
	// 156 information bits (18 octets + CRC-12) into 26 six-bit hexbits, MSB first
	for (uint8_t h = 0; h < 26; h++) {
		uint8_t v = 0;

		for (uint8_t b = 0; b < 6; b++)
			v = (uint8_t)(v << 1 | air_bit_get(pdu, (uint16_t)(h * 6 + b)));
		cw[h] = v;
	}
	fec_rs63_encode(FEC_RS_54_26_29, cw);
	// (46,26,21): 26 info + first 20 parity hexbits = 276 bits in symbols 28..168, skipping DUIDs 46,83,132,169
	for (uint16_t s = 28; s <= 168; s++) {
		uint8_t d = 0;

		if (s == 46 || s == 83 || s == 132)
			continue;
		for (uint8_t b = 0; b < 2; b++, k++)
			d = (uint8_t)(d << 1 | ((cw[k / 6] >> (5 - k % 6)) & 1));
		air_sym_put(burst, s, d);
	}
}

int p25p2_in_iemi_decode(const uint8_t burst[P25P2_BURST_BYTES], uint8_t pdu[P25P2_PDU_BYTES])
{
	uint8_t cw[64], era[8];
	uint16_t k = 0;
	int r;

	memset(cw, 0, sizeof cw);
	for (uint16_t s = 28; s <= 168; s++) {
		if (s == 46 || s == 83 || s == 132)
			continue;
		for (uint8_t b = 0; b < 2; b++, k++) {
			uint8_t bit = (uint8_t)((air_sym_get(burst, s) >> (1 - b)) & 1);

			cw[k / 6] = (uint8_t)(cw[k / 6] << 1 | bit);
		}
	}
	// The last 8 parity hexbits of the (54,26) code are punctured on air: erasures
	for (uint8_t i = 0; i < 8; i++)
		era[i] = (uint8_t)(46 + i);
	r = fec_rs63_decode(FEC_RS_54_26_29, cw, era, 8);
	if (r < 0)
		return -1;
	for (uint8_t i = 0; i < 8; i++)
		r -= cw[era[i]] != 0;
	memset(pdu, 0, P25P2_PDU_BYTES);
	for (uint16_t i = 0; i < 156; i++)
		air_bit_put(pdu, i, (uint8_t)((cw[i / 6] >> (5 - i % 6)) & 1));
	return r;
}

void p25p2_in_signal_build(uint8_t burst[P25P2_BURST_BYTES], bool sacch, const uint8_t pdu[P25P2_PDU_BYTES],
			   uint64_t seed, uint8_t pos, bool scrambled)
{
	memset(burst, 0, P25P2_BURST_BYTES);
	in_sync_put(burst);
	put_dibits(burst, P25P2_IN_PILOT2_AT, P25P2_IN_PILOT_P2, 4);
	p25p2_in_iemi_encode(burst, pdu);
	if (scrambled)
		p25p2_in_scramble(burst, seed, pos, true);
	in_duid_put(burst, sacch ? (scrambled ? P25P2_DUID_SACCH_S : P25P2_DUID_SACCH) :
				  (scrambled ? P25P2_DUID_FACCH_S : P25P2_DUID_FACCH));
}

void p25p2_in_burst_levels(const uint8_t burst[P25P2_BURST_BYTES], int8_t levels[P25P2_BURST_SYMS])
{
	for (uint16_t s = 0; s < P25P2_BURST_SYMS; s++) {
		if (s < P25P2_IN_GUARD_SYMS || s >= P25P2_IN_PILOT2_AT + P25P2_IN_PILOT_SYMS)
			levels[s] = 0;
		else
			levels[s] = air_sym_level(air_sym_get(burst, s));
	}
}

// ── MAC PDU builders ──
void p25p2_pdu_ptt_build(uint8_t pdu[P25P2_PDU_BYTES], uint8_t algid, uint16_t kid, const uint8_t mi[9],
			 uint32_t src, uint16_t dst_group)
{
	memset(pdu, 0, P25P2_PDU_BYTES);
	pdu[0] = (uint8_t)(P25P2_MAC_PTT << 5 | 1u << 2);
	memcpy(pdu + 1, mi, 9);
	pdu[10] = algid;
	pdu[11] = (uint8_t)(kid >> 8);
	pdu[12] = (uint8_t)kid;
	pdu[13] = (uint8_t)(src >> 16);
	pdu[14] = (uint8_t)(src >> 8);
	pdu[15] = (uint8_t)src;
	pdu[16] = (uint8_t)(dst_group >> 8);
	pdu[17] = (uint8_t)dst_group;
	p25p2_pdu_crc_set(pdu, true);
}

void p25p2_pdu_end_ptt_build(uint8_t pdu[P25P2_PDU_BYTES], uint16_t cc, uint32_t src, uint16_t dst_group)
{
	memset(pdu, 0, P25P2_PDU_BYTES);
	pdu[0] = (uint8_t)(P25P2_MAC_END_PTT << 5 | P25P2_OFFSET_NONE << 2);
	pdu[2] = (uint8_t)((cc >> 8) & 0x0F);
	pdu[3] = (uint8_t)cc;
	pdu[13] = (uint8_t)(src >> 16);
	pdu[14] = (uint8_t)(src >> 8);
	pdu[15] = (uint8_t)src;
	pdu[16] = (uint8_t)(dst_group >> 8);
	pdu[17] = (uint8_t)dst_group;
	p25p2_pdu_crc_set(pdu, true);
}

void p25p2_pdu_active_vcu_build(uint8_t pdu[P25P2_PDU_BYTES], bool group, uint8_t svc, uint32_t src, uint32_t dst)
{
	uint8_t *m;

	memset(pdu, 0, P25P2_PDU_BYTES);
	pdu[0] = (uint8_t)(P25P2_MAC_ACTIVE << 5);
	m = pdu + 1;
	m[1] = svc;
	if (group) {
		m[0] = P25P2_MSG_GRP_VCU;
		m[2] = (uint8_t)(dst >> 8);
		m[3] = (uint8_t)dst;
		m[4] = (uint8_t)(src >> 16);
		m[5] = (uint8_t)(src >> 8);
		m[6] = (uint8_t)src;
	} else {
		m[0] = P25P2_MSG_UU_VCU;
		m[2] = (uint8_t)(dst >> 16);
		m[3] = (uint8_t)(dst >> 8);
		m[4] = (uint8_t)dst;
		m[5] = (uint8_t)(src >> 16);
		m[6] = (uint8_t)(src >> 8);
		m[7] = (uint8_t)src;
	}
	p25p2_pdu_crc_set(pdu, true);
}

void p25p2_ess_build(uint8_t cw[P25P2_ESS_HEX + P25P2_ESS_PAR], uint8_t algid, uint16_t kid, const uint8_t mi[9])
{
	uint8_t info[12];

	info[0] = algid;
	info[1] = (uint8_t)(kid >> 8);
	info[2] = (uint8_t)kid;
	memcpy(info + 3, mi, 9);
	memset(cw, 0, P25P2_ESS_HEX + P25P2_ESS_PAR);
	for (uint8_t h = 0; h < P25P2_ESS_HEX; h++) {
		uint8_t v = 0;

		for (uint8_t b = 0; b < 6; b++) {
			uint16_t bit = (uint16_t)(h * 6 + b);

			v = (uint8_t)(v << 1 | ((info[bit / 8] >> (7 - bit % 8)) & 1));
		}
		cw[h] = v;
	}
	fec_rs63_encode(FEC_RS_44_16_29, cw);
}

// ── H-CPM modulation model ──
// Normalised frequency pulse g(x) in symbol-time units: integral over [0,4] is 1/2. The standard's G is a
// normalisation in seconds for T = 1/6000 s, so g_dimensionless = (T/G) * sinc(lambda*(x-L/2)) * cos^2(pi*(x-L/2)/L).
double p25p2_hcpm_g(double x)
{
	double t = 1.0 / P25P2_HCPM_SYM_RATE;
	double z = x - P25P2_HCPM_L / 2.0;
	double lam = (double)P25P2_HCPM_LAMBDA_NUM / P25P2_HCPM_LAMBDA_DEN;
	double a = lam * z;
	double sinc = fabs(a) < 1e-12 ? 1.0 : sin(M_PI * a) / (M_PI * a);
	double c = cos(M_PI * z / P25P2_HCPM_L);

	if (x <= 0.0 || x >= (double)P25P2_HCPM_L)
		return 0.0;
	return (t / P25P2_HCPM_G) * sinc * c * c;
}

double p25p2_hcpm_q(double x)
{
	double n, h, acc = 0.0, prev = 0.0;

	if (x <= 0.0)
		return 0.0;
	if (x >= (double)P25P2_HCPM_L)
		return 0.5;
	n = 2048.0;
	h = x / n;
	for (int i = 1; i <= (int)n; i++) {
		double xi = h * (i - 0.5);
		double cur = p25p2_hcpm_g(xi);

		acc += (i == 1 ? cur * 0.5 : (prev + cur) * 0.5) * h;
		prev = cur;
	}
	return acc;
}

bool p25p2_hcpm_open(p25p2_hcpm_t *m, uint32_t sample_rate_hz)
{
	uint32_t sps;
	double total;

	if (!m || sample_rate_hz % P25P2_HCPM_SYM_RATE != 0)
		return false;
	sps = sample_rate_hz / P25P2_HCPM_SYM_RATE;
	if (sps < 1 || sps > P25P2_HCPM_OSR_MAX)
		return false;
	memset(m, 0, sizeof *m);
	m->sample_rate = sample_rate_hz;
	m->sps = (uint16_t)sps;
	total = 0.0;
	m->q[0] = 0.0;
	for (uint32_t j = 1; j <= P25P2_HCPM_L * sps; j++) {
		double x0 = (double)(j - 1) / sps;
		double x1 = (double)j / sps;
		double step = (x1 - x0) / 16.0;
		double seg = 0.0;

		for (uint32_t k = 0; k < 16; k++)
			seg += p25p2_hcpm_g(x0 + (k + 0.5) * step) * step;
		total += seg;
		m->q[j] = total;
	}
	if (total > 0.0)
		for (uint32_t j = 1; j <= P25P2_HCPM_L * sps; j++)
			m->q[j] *= 0.5 / total;
	return true;
}

static int16_t clamp_i16(double v)
{
	long x = lround(v);

	if (x > 32767)
		x = 32767;
	if (x < -32768)
		x = -32768;
	return (int16_t)x;
}

uint16_t p25p2_hcpm_burst(const p25p2_hcpm_t *m, const int8_t levels[P25P2_BURST_SYMS], int16_t *iq_q15,
			  int16_t *dev_hz, uint16_t cap_samples)
{
	uint32_t sps, n;
	double h = (double)P25P2_HCPM_H_NUM / P25P2_HCPM_H_DEN;
	double rate = P25P2_HCPM_SYM_RATE;

	if (!m || !levels || !m->sps)
		return 0;
	sps = m->sps;
	n = P25P2_BURST_SYMS * sps;
	if (cap_samples < n)
		return 0;

	for (uint32_t s = 0; s < P25P2_BURST_SYMS; s++) {
		for (uint32_t ph = 0; ph < sps; ph++) {
			uint32_t idx = s * sps + ph;
			double phi = 0.0, freq = 0.0;

			if (s < P25P2_IN_GUARD_SYMS || s >= P25P2_IN_PILOT2_AT + P25P2_IN_PILOT_SYMS) {
				if (iq_q15) {
					iq_q15[2 * idx] = 0;
					iq_q15[2 * idx + 1] = 0;
				}
				if (dev_hz)
					dev_hz[idx] = 0;
				continue;
			}
			// Active span starts at burst symbol 6; t is in symbol periods from there
			uint32_t a = s - P25P2_IN_GUARD_SYMS;

			for (uint32_t k = 0; k <= a; k++) {
				int8_t lv = levels[P25P2_IN_GUARD_SYMS + k];
				double x;

				if (!lv)
					continue;
				x = (double)(a - k) + (double)ph / sps;
				if (x >= (double)P25P2_HCPM_L) {
					phi += TWO_PI * h * lv * 0.5;
				} else if (x > 0.0) {
					uint32_t qi = (uint32_t)((a - k) * sps + ph);

					phi += TWO_PI * h * lv * m->q[qi];
				}
				if (x > 0.0 && x < (double)P25P2_HCPM_L)
					freq += h * rate * lv * p25p2_hcpm_g(x);
			}
			if (iq_q15) {
				iq_q15[2 * idx] = clamp_i16(cos(phi) * P25P2_HCPM_AMP_Q15);
				iq_q15[2 * idx + 1] = clamp_i16(sin(phi) * P25P2_HCPM_AMP_Q15);
			}
			if (dev_hz)
				dev_hz[idx] = clamp_i16(freq);
		}
	}
	return (uint16_t)n;
}

// ── State machine ──
void p25p2_tx_init(p25p2_tx_t *tx)
{
	memset(tx, 0, sizeof *tx);
	tx->state = P25P2_TX_IDLE;
}

void p25p2_tx_open(p25p2_tx_t *tx, const p25p2_tx_cfg_t *cfg)
{
	p25p2_tx_init(tx);
	tx->cfg = *cfg;
	tx->cfg.slot &= 1;
	p25p2_ess_build(tx->ess, tx->cfg.algid, tx->cfg.kid, tx->cfg.mi);
}

void p25p2_tx_start(p25p2_tx_t *tx)
{
	if (tx->state != P25P2_TX_IDLE && tx->state != P25P2_TX_DONE)
		return;
	tx->state = P25P2_TX_PTT;
	tx->ptt_left = 2;
	tx->end_left = 0;
	tx->voice_seq = 0;
	tx->ess_b_n = 0;
	tx->have_pos = false;
	tx->last_pos = 0;
	tx->uf = 0;
	tx->voice_head = tx->voice_count = 0;
	tx->bursts = tx->ptt_bursts = tx->end_bursts = tx->sacch_bursts = tx->bursts_4v = tx->bursts_2v = 0;
	tx->voice_frames_sent = tx->voice_frames_pushed = tx->voice_underruns = 0;
}

void p25p2_tx_end(p25p2_tx_t *tx)
{
	if (tx->state == P25P2_TX_PTT || tx->state == P25P2_TX_VOICE) {
		tx->state = P25P2_TX_END;
		tx->end_left = 2;
	}
}

void p25p2_tx_abort(p25p2_tx_t *tx)
{
	tx->state = P25P2_TX_IDLE;
	tx->ptt_left = tx->end_left = 0;
	tx->voice_head = tx->voice_count = 0;
}

bool p25p2_tx_push_voice(p25p2_tx_t *tx, const uint8_t frame[P25P2_VOICE_BYTES])
{
	uint8_t tail;

	if (tx->voice_count >= P25P2_TX_VOICE_QUEUE)
		return false;
	tail = (uint8_t)((tx->voice_head + tx->voice_count) % P25P2_TX_VOICE_QUEUE);
	memcpy(tx->voice_q[tail], frame, P25P2_VOICE_BYTES);
	tx->voice_count++;
	tx->voice_frames_pushed++;
	return true;
}

static void voice_pop(p25p2_tx_t *tx, uint8_t frame[P25P2_VOICE_BYTES])
{
	if (!tx->voice_count) {
		memset(frame, 0, P25P2_VOICE_BYTES);
		tx->voice_underruns++;
		return;
	}
	memcpy(frame, tx->voice_q[tx->voice_head], P25P2_VOICE_BYTES);
	tx->voice_head = (uint8_t)((tx->voice_head + 1) % P25P2_TX_VOICE_QUEUE);
	tx->voice_count--;
	tx->voice_frames_sent++;
}

bool p25p2_tx_at(p25p2_tx_t *tx, uint8_t pos, p25p2_tx_burst_t *out)
{
	uint8_t pdu[P25P2_PDU_BYTES];

	if (!tx || !out || pos >= P25P2_SF_BURSTS)
		return false;
	if (tx->have_pos && tx->last_pos == P25P2_SF_BURSTS - 1 && pos == 0)
		tx->uf = (uint8_t)((tx->uf + 1) & 3);
	tx->last_pos = pos;
	tx->have_pos = true;
	if (tx->state == P25P2_TX_IDLE || tx->state == P25P2_TX_DONE)
		return false;
	if (p25p2_in_lch_of(pos) != tx->cfg.slot)
		return false;
	out->pos = pos;
	if (p25p2_in_is_sacch(tx->cfg.slot, pos)) {
		if (tx->state != P25P2_TX_VOICE || tx->uf == 3)
			return false;
		p25p2_pdu_active_vcu_build(pdu, tx->cfg.group, tx->cfg.svc, tx->cfg.src,
					   tx->cfg.group ? tx->cfg.dst : tx->cfg.dst_unit);
		p25p2_in_signal_build(out->burst, true, pdu, tx->cfg.seed, pos, true);
		out->kind = P25P2_BURST_SACCH;
		out->duid = P25P2_DUID_SACCH_S;
		out->scrambled = true;
		tx->sacch_bursts++;
	} else if (tx->state == P25P2_TX_PTT) {
		p25p2_pdu_ptt_build(pdu, tx->cfg.algid, tx->cfg.kid, tx->cfg.mi, tx->cfg.src,
				    tx->cfg.group ? tx->cfg.dst : 0);
		p25p2_in_signal_build(out->burst, false, pdu, tx->cfg.seed, pos, true);
		out->kind = P25P2_BURST_PTT;
		out->duid = P25P2_DUID_FACCH_S;
		out->scrambled = true;
		tx->ptt_bursts++;
		if (--tx->ptt_left == 0)
			tx->state = P25P2_TX_VOICE;
	} else if (tx->state == P25P2_TX_END) {
		p25p2_pdu_end_ptt_build(pdu, tx->cfg.cc, 0xFFFFFFu, tx->cfg.group ? tx->cfg.dst : 0);
		p25p2_in_signal_build(out->burst, false, pdu, tx->cfg.seed, pos, false);
		out->kind = P25P2_BURST_END;
		out->duid = P25P2_DUID_FACCH;
		out->scrambled = false;
		tx->end_bursts++;
		if (--tx->end_left == 0)
			tx->state = P25P2_TX_DONE;
	} else if (tx->state == P25P2_TX_VOICE) {
		uint8_t frames[4][P25P2_VOICE_BYTES];
		bool four = tx->voice_seq < 4;
		uint8_t nf = four ? 4 : 2;

		for (uint8_t i = 0; i < nf; i++)
			voice_pop(tx, frames[i]);
		p25p2_in_voice_build(out->burst, four, frames, tx->ess,
				     four ? tx->ess_b_n : 0, tx->cfg.seed, pos);
		if (four) {
			tx->ess_b_n = (uint8_t)((tx->ess_b_n + 1) & 3);
			tx->bursts_4v++;
			out->kind = P25P2_BURST_VOICE_4V;
			out->duid = P25P2_DUID_4V;
		} else {
			tx->ess_b_n = 0;
			tx->bursts_2v++;
			out->kind = P25P2_BURST_VOICE_2V;
			out->duid = P25P2_DUID_2V;
		}
		out->scrambled = true;
		tx->voice_seq = (uint8_t)((tx->voice_seq + 1) % 5);
	} else {
		return false;
	}
	tx->bursts++;
	p25p2_in_burst_levels(out->burst, out->levels);
	return true;
}

#endif
