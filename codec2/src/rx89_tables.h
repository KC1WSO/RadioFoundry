// RX89 lean decoder internal read-only tables (LGPL-2.1 temp prototype).
#ifndef RX89_TABLES_H
#define RX89_TABLES_H
#include <stdint.h>
typedef struct { float r, i; } rx89_cpx_t;
extern const float rx89_codebookd[320];
extern const float rx89_pn[160];
extern const rx89_cpx_t rx89_twiddle_fwd[256];
extern const rx89_cpx_t rx89_super_fwd[128];
extern const int32_t rx89_factors[64];
#endif
