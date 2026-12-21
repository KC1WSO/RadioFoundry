// SPDX-License-Identifier: MIT
#include "rt4d_record.h"
#include <string.h>

static void put_be16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v; }
static void put_be32(uint8_t *p, uint32_t v) { p[0]=(uint8_t)(v>>24); p[1]=(uint8_t)(v>>16); p[2]=(uint8_t)(v>>8); p[3]=(uint8_t)v; }

bool rt4d_record_init(rt4d_record_t *r, const rt4d_record_cfg_t *cfg)
{
	if (r == NULL || cfg == NULL || cfg->slots == NULL || cfg->slot_cap == 0u) {
		return false;
	}
	memset(r, 0, sizeof(*r));
	r->cfg = *cfg;
	return true;
}

uint32_t rt4d_record_tap_start_ms(const rt4d_record_t *r, uint8_t tap)
{
	return r == NULL || tap >= RT4D_RECORD_TAPS ? 0u : r->start_ms + (uint32_t)tap * RT4D_RECORD_WINDOW_MS;
}

bool rt4d_record_start(rt4d_record_t *r, uint32_t start_ms)
{
	if (r == NULL || r->started || r->stopped || r->cfg.slots == NULL || r->cfg.slot_cap == 0u) {
		return false;
	}
	r->start_ms = start_ms;
	r->started = true;
	return true;
}

int rt4d_record_offer(rt4d_record_t *r, uint8_t tap, uint32_t t_ms, const uint8_t *payload, uint8_t len)
{
	if (r == NULL) {
		return -1;
	}
	if (!r->started || r->stopped || tap >= RT4D_RECORD_TAPS || payload == NULL ||
	    len == 0u || len > RT4D_RECORD_PAYLOAD_MAX) {
		if (r->started) r->dropped++;
		return -1;
	}
	uint32_t window_start = r->start_ms + (uint32_t)tap * RT4D_RECORD_WINDOW_MS;
	uint32_t window_end = window_start + RT4D_RECORD_WINDOW_MS;
	uint32_t accept_start = window_start >= RT4D_RECORD_PREROLL_MS ? window_start - RT4D_RECORD_PREROLL_MS : 0u;
	if (t_ms < accept_start || t_ms >= window_end || (r->have_last[tap] && (int32_t)(t_ms - r->last_ms[tap]) <= 0)) {
		r->dropped++;
		return -1;
	}
	if (r->stored >= r->cfg.slot_cap) {
		r->dropped++;
		return -1;
	}
	rt4d_record_slot_t *s = &r->cfg.slots[r->stored];
	memset(s, 0, sizeof(*s));
	s->tap = tap;
	s->len = len;
	s->flags = (uint8_t)(t_ms < window_start ? 1u : 0u);
	s->seq = r->next_seq++;
	s->clock_ms = t_ms - r->start_ms;
	memcpy(s->payload, payload, len);
	r->last_ms[tap] = t_ms;
	r->have_last[tap] = true;
	r->accepted[tap]++;
	r->total_accepted++;
	r->stored++;
	return 0;
}

static void cable_frame(rt4d_record_t *r, const rt4d_record_slot_t *s, bool end)
{
	uint8_t hdr[16];
	put_be32(hdr, RT4D_RECORD_MAGIC);
	hdr[4] = 1u; /* version */
	hdr[5] = end ? 0xFFu : s->tap;
	hdr[6] = end ? 0u : s->len;
	hdr[7] = end ? 2u : (uint8_t)(s->flags & 1u);
	put_be16(hdr + 8, end ? (uint16_t)(r->next_seq) : s->seq);
	put_be32(hdr + 10, end ? r->stored : s->clock_ms);
	put_be16(hdr + 14, r->dropped > 65535u ? 65535u : (uint16_t)r->dropped);
	if (r->cfg.cable_send != NULL) {
		r->cfg.cable_send(r->cfg.cable_ctx, hdr, sizeof(hdr));
		if (!end && s->len != 0u) {
			r->cfg.cable_send(r->cfg.cable_ctx, s->payload, s->len);
		}
	}
	r->export_frames++;
	r->export_bytes += (uint32_t)(sizeof(hdr) + (end ? 0u : s->len));
}

bool rt4d_record_stop(rt4d_record_t *r, bool dump)
{
	if (r == NULL || !r->started || r->stopped) {
		return false;
	}
	r->stopped = true;
	if (dump && r->cfg.cable_send != NULL) {
		for (uint32_t i = 0u; i < r->stored; i++) {
			cable_frame(r, &r->cfg.slots[i], false);
		}
		rt4d_record_slot_t end;
		memset(&end, 0, sizeof(end));
		cable_frame(r, &end, true);
	}
	if (!r->fm_restored && r->cfg.restore_fm != NULL) {
		r->cfg.restore_fm(r->cfg.fm_ctx);
		r->fm_restored = true;
	}
	return true;
}

void rt4d_record_get_dropped(const rt4d_record_t *r, uint32_t *dropped, uint32_t *seq)
{
	if (dropped != NULL) *dropped = r != NULL ? r->dropped : 0u;
	if (seq != NULL) *seq = r != NULL ? r->next_seq : 0u;
}
