// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
#include "radio2_ysf_slots.h"
#include "dmr/ambe/ambeFec.h"

#if defined(R2_YSF_TARGET_SINK_ONLY) && R2_YSF_TARGET_SINK_ONLY && !YSF_MODEM_SINK
#error "R2_YSF_TARGET_SINK_ONLY requires YSF_MODEM_SINK"
#endif

bool radio2_ysf_slots_begin(radio2_ysf_slots_t *q, const radio2_ysf_config_t *cfg)
{
	if (!q || q->cfg || !cfg || !mode_profile_allows_extended(cfg->profile)) return false;
#if defined(YSF_MODEM_SINK) && YSF_MODEM_SINK
	if (cfg->frame_sink) {
		const radio2_ysf_frame_sink_t *sink = cfg->frame_sink;
		if (cfg->codec_ops || !sink->begin || !sink->frame || !sink->end ||
		    !sink->begin(cfg->frame_sink_ctx)) return false;
	} else
#endif
	{
#if defined(R2_YSF_TARGET_SINK_ONLY) && R2_YSF_TARGET_SINK_ONLY
		return false;
#else
		if (!cfg->codec_ops || !cfg->codec_ops->decode || !cfg->codec_state) return false;
		if (cfg->codec_ops->reset) cfg->codec_ops->reset(cfg->codec_state);
#endif
	}
	*q = (radio2_ysf_slots_t){.cfg=cfg, .cursor=5};
	return true;
}

void radio2_ysf_slots_end(radio2_ysf_slots_t *q)
{
	if (!q || !q->cfg) return;
#if defined(YSF_MODEM_SINK) && YSF_MODEM_SINK
	if (q->cfg->frame_sink) q->cfg->frame_sink->end(q->cfg->frame_sink_ctx);
#endif
	q->cfg = NULL;
	q->cursor = 5;
	q->valid = 0;
}

bool radio2_ysf_slots_push(radio2_ysf_slots_t *q, uint32_t first_ms, unsigned mask,
                            const uint8_t frames[5][9])
{
	if (!q || !q->cfg) return false;
	if (!mode_profile_allows_extended(q->cfg->profile)) {
		radio2_ysf_slots_end(q);
		return false;
	}
	if (q->cursor < 5 || mask > 31 || (mask && !frames) ||
	    (q->scheduled && (int32_t)(first_ms - q->due_ms) < 0)) {
		q->rejected++;
		return false;
	}
	q->scheduled = true;
	q->due_ms = first_ms;
	q->cursor = 0;
	q->valid = (uint8_t)mask;
	for (unsigned i = 0; i < 5; i++) {
		if (!(mask & (1u << i))) q->erasures++;
		else for (unsigned j = 0; j < 9; j++) q->frame[i][j] = frames[i][j];
	}
	return true;
}

static void silence(int16_t *pcm)
{
	if (pcm) for (unsigned i = 0; i < RADIO2_YSF_PCM_SAMPLES; i++) pcm[i] = 0;
}

bool radio2_ysf_slots_service(radio2_ysf_slots_t *q, uint32_t now_ms,
                               int16_t pcm[RADIO2_YSF_PCM_SAMPLES])
{
	silence(pcm);
	if (!q || !q->cfg) return false;
	const radio2_ysf_config_t *cfg = q->cfg;
	if (!mode_profile_allows_extended(cfg->profile)) {
		radio2_ysf_slots_end(q);
		return false;
	}
	while (q->cursor < 5) {
		int32_t age = (int32_t)(now_ms - q->due_ms);
		if (age < 0) return false;
		unsigned i = q->cursor++;
		q->due_ms += 20;
		if (!(q->valid & (1u << i))) continue;
		if (age >= 20) {
			q->missed++;
			continue;
		}
		bool ok;
#if defined(YSF_MODEM_SINK) && YSF_MODEM_SINK
		if (cfg->frame_sink)
			ok = cfg->frame_sink->frame(q->frame[i], cfg->frame_sink_ctx);
		else
#endif
		{
#if defined(R2_YSF_TARGET_SINK_ONLY) && R2_YSF_TARGET_SINK_ONLY
			ok = false;
#else
			uint8_t params[49];
			ok = pcm && ambeFecDecode(q->frame[i], params, NULL) == 0 &&
			     cfg->codec_ops->decode(cfg->codec_state, params, pcm) == 0;
#endif
		}
		if (!ok) {
			q->failures++;
			silence(pcm);
			radio2_ysf_slots_end(q);
			return false;
		}
		q->delivered++;
		return true;
	}
	return false;
}
