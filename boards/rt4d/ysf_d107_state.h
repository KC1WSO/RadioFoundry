// SPDX-License-Identifier: MIT
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "ysf_d107_fit.h"
#include "ysf/ysf_vd1_voice.h"
#include "ysf/ysf_fich_soft.h"

typedef struct {
	ysf_fich_fields_t fields;
	uint16_t offset;
	uint8_t stage, cursor;
	bool prime;
} rt4d_ysf_job_t;

// Three sync-aligned packed windows. The first two retain prefixes only.
// The third retains the lock record remainder for continuous reception.
typedef struct {
	uint8_t first[2][170], third[214], tail[34];
	uint16_t split[3], count;
	uint8_t gain[3][2], tail_gain, hits;
} rt4d_ysf_prefix_t;

typedef struct {
	rt4d_ysf_prefix_t prefix;
	rt4d_ysf_job_t job;
	uint16_t ysf_due;
	int8_t ysf_hits;
} rt4d_ysf_scan_t;

typedef union {
	ysf_d107_work_t fit;
	ysf_vd1_work_t drift;
	uint8_t payload[720];
} rt4d_ysf_work_t;

typedef struct {
	ysf_d107_fit_t acquisition, channel;
	int8_t samples[1242];
	union {
		ysf_fich_soft_work_t soft;
		int16_t vch[5][36];
	};
	uint8_t frames[5][9];
	uint16_t count;
	uint8_t prime, missed, mask;
	bool running, pending, scheduled;
	uint32_t next_ms, due_ms, last_ms, stream_ms;
	uint32_t valid, bad, gaps, submitted, overrun;
} rt4d_ysf_rx_t;
