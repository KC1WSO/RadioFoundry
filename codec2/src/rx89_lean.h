/* RX89 lean 8 kHz Codec 2 3200 decoder with caller-supplied segmented arena.
 * LGPL-2.1 external temp prototype; not part of the tracked MIT tree. */
#ifndef RX89_LEAN_H
#define RX89_LEAN_H

#include <stddef.h>
#include <stdint.h>

#ifndef __CODEC2__
struct CODEC2;
#endif

/* Total bytes required across the caller's segments (each allocation is
 * 8-byte aligned; segments are consumed in order). */
size_t codec2_lean_arena_bytes(void);

/* Create a 3200-only decoder inside caller-owned memory.  seg_ptrs/seg_lens
 * describe up to nseg disjoint, 8-byte-aligned regions.  No malloc/free. */
struct CODEC2 *codec2_lean_create(void *const seg_ptrs[],
                                  const size_t seg_lens[], unsigned nseg);

/* Destroy the decoder view (caller owns all memory). */
void codec2_lean_destroy(struct CODEC2 *c2);

#endif
