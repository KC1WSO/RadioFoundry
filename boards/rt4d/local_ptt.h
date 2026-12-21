// SPDX-License-Identifier: MIT
#pragma once
#include <stdbool.h>
#include <stdint.h>
bool rt4d_bench_locked(void);
uint32_t rt4d_ptt_edges(void);
void rt4d_ptt_serial_evidence(uint8_t out[2]);
bool rt4d_local_ptt_held(void);
bool rt4d_local_dmr_start_allowed(uint8_t call_type, uint32_t call_id);
uint8_t rt4d_queue_key(uint16_t id);
void rt4d_key_evidence(uint8_t out[3]);
// Live flags, history since reset, UART line errors, debounced physical presses.
void rt4d_ptt_evidence(uint8_t out[4]);
