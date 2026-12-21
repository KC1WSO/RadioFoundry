// SPDX-License-Identifier: MIT
#pragma once
#include "ysf_d107_state.h"
#include "mode/radio2_ysf.h"

// Acquisition may pass its three intact prefixes to the timed receiver.
bool rt4d_ysf_repeat(rt4d_ysf_scan_t *scan, const uint8_t *block);
bool rt4d_ysf_adopt(radio2_ysf_service_t *s, const rt4d_ysf_prefix_t *prefix, uint32_t now);

// The exclusive sample owner feeds complete records. NULL signals loss.
bool rt4d_ysf_listen(radio2_ysf_service_t *s, uint32_t now);
bool rt4d_ysf_record(radio2_ysf_service_t *s, const uint8_t *block, unsigned length, uint32_t now);
void rt4d_ysf_poll(radio2_ysf_service_t *s, uint32_t now);

// For immutable or retained records. Use one zero-initialized job for the
// lifetime of the session. Keep the block and sample timestamp unchanged
// until stage returns to zero. Poll the sink independently in wall time.
bool rt4d_ysf_step(radio2_ysf_service_t *s, const uint8_t *block, unsigned length,
                    uint32_t sample_ms, rt4d_ysf_job_t *job);
