// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// The UI's fonts. The bitmaps are Spleen 2.1.0 by Frederic Cambus (BSD-2-Clause, see core/ui/fonts/spleen_*.inc and
// LICENSES/BSD-2-Clause.txt). CONFIG_FONT_AA replaces the sizes from 6x12 up with JetBrains Mono Bold, anti-aliased,
// for color panels (font.h), and CONFIG_FONT_BIG adds its 9x18 (OFL-1.1, core/ui/fonts/jbmono_*.inc and
// LICENSES/OFL-1.1.txt). Both converted by tools/fontconv.py. CONFIG_LANG_ZH adds a 16x16 CJK face from Noto Sans
// CJK SC 2.004 (OFL-1.1, core/ui/cjk_font_data.c and LICENSES/OFL-1.1.txt), which tools/cjkfont.py builds from the
// catalogs themselves.
#include "font.h"

#define FONT(var, n, N, bpp) \
	const font_t var = { N##_W, N##_H, N##_ASCENT, N##_MISSING, bpp, FONT_LATIN1 && N##_LATIN1, n##_bits, n##_index }

#include "fonts/spleen_5x8.inc"
#if UI_FONT_COMPACT_MONO
static const uint8_t spleen_5x8_compact[] = {
	0, 7, 132, 16, 66, 0, 25, 80, 74, 89, 168, 175, 212, 87, 8, 196,
	81, 102, 12, 39, 8, 66, 82, 130, 148, 132, 7, 68, 41, 86, 101, 27,
	32, 132, 32, 8, 130, 16, 66, 68, 32, 32, 34, 132, 16, 4, 149, 72,
	230, 153, 44, 33, 228, 19, 50, 69, 8, 10, 242, 97, 4, 65, 8, 66,
	16, 130, 208, 130, 73, 171, 37, 179, 32, 140, 16, 226, 44, 152, 20, 12,
	122, 11, 38, 137, 144, 204, 2, 82, 234, 9, 177, 240, 144, 11, 193, 45,
	24, 228, 82, 50, 11, 47, 5, 65, 200, 130, 73, 38, 37, 179, 96, 82,
	58, 193, 104, 8, 0, 164, 134, 0, 66, 144, 133, 32, 8, 17, 49, 227,
	129, 183, 64, 68, 8, 130, 14, 152, 20, 4, 1, 100, 193, 164, 181, 208,
	89, 48, 41, 189, 148, 22, 92, 114, 41, 185, 133, 131, 16, 66, 103, 193,
	165, 148, 146, 91, 56, 200, 33, 116, 22, 14, 66, 14, 161, 133, 131, 86,
	74, 103, 33, 165, 151, 82, 90, 56, 66, 8, 113, 22, 142, 16, 66, 176,
	133, 148, 92, 74, 105, 1, 33, 132, 208, 89, 72, 239, 165, 148, 22, 82,
	107, 107, 165, 5, 147, 82, 74, 102, 193, 165, 228, 16, 94, 48, 41, 165,
	100, 198, 130, 75, 201, 165, 180, 112, 144, 9, 193, 45, 62, 33, 132, 16,
	11, 41, 165, 148, 206, 66, 74, 41, 25, 179, 144, 82, 122, 47, 45, 164,
	100, 76, 74, 11, 41, 165, 19, 220, 194, 11, 130, 160, 71, 112, 8, 33,
	132, 144, 67, 128, 16, 33, 66, 132, 64, 112, 66, 8, 33, 132, 155, 32,
	42, 198, 121, 1, 68, 74, 152, 112, 210, 29, 64, 200, 165, 148, 188, 196,
	65, 8, 221, 129, 16, 78, 74, 233, 74, 156, 244, 208, 29, 24, 132, 56,
	66, 200, 196, 73, 201, 4, 63, 128, 144, 75, 41, 165, 5, 1, 140, 16,
	115, 65, 0, 33, 132, 224, 3, 8, 37, 197, 84, 30, 32, 132, 16, 66,
	166, 68, 122, 47, 101, 9, 151, 82, 202, 18, 38, 165, 100, 38, 92, 74,
	14, 161, 137, 147, 210, 9, 81, 226, 36, 132, 176, 196, 65, 38, 248, 1,
	66, 28, 33, 100, 74, 164, 148, 210, 149, 72, 41, 25, 43, 145, 210, 123,
	89, 34, 25, 147, 210, 68, 74, 233, 4, 47, 241, 130, 32, 143, 96, 16,
	194, 24, 33, 131, 64, 8, 33, 132, 16, 130, 128, 9, 49, 134, 16, 44,
	147, 44, 0, 0, 0, 0, 0,
};
// Bit offset minus 36 bits per preceding glyph.
static const int8_t spleen_5x8_offset_delta[] = {
	0, -28, -21, -34, -32, -20, -8, -1, -14, -2, 10, 7, 4, -9, -32, -55,
	-43, -41, -39, -37, -35, -33, -31, -29, -27, -25, -23, -31, -34, -32, -45, -43,
	-36, -34, -32, -30, -28, -26, -24, -22, -20, -18, -16, -14, -12, -10, -8, -6,
	-4, -2, 5, 7, 9, 11, 13, 15, 17, 19, 21, 23, 35, 47, 59, 46,
	23, 5, 2, 9, 6, 13, 10, 17, 19, 26, 28, 35, 42, 49, 46, 43,
	40, 42, 44, 41, 38, 45, 42, 39, 36, 33, 35, 32, 44, 56, 68, 50,
	22, -6, -34,
};
const font_t font_5x8 = {
	SPLEEN_5X8_W, SPLEEN_5X8_H, SPLEEN_5X8_ASCENT, SPLEEN_5X8_MISSING, 1, false,
	spleen_5x8_compact, NULL
};
#else
FONT(font_5x8, spleen_5x8, SPLEEN_5X8, 1);
#endif

#if CONFIG_FONT_AA
#include "fonts/jbmono_6x12.inc"
#include "fonts/jbmono_8x16.inc"
#if UI_FONT_12X24
#include "fonts/jbmono_12x24.inc"
#endif
#if CONFIG_FONT_BIG
#include "fonts/jbmono_9x18.inc"
#endif
#if CONFIG_FONT_XL
#include "fonts/jbmono_16x32.inc"
#endif
#ifdef FONT_BOTH
bool font_aa_on = true;
#if CONFIG_FONT_BIG
bool font_big_on = true;
#endif
#define AA(n)	font_aa_##n
#else
#define AA(n)	font_##n
#endif
FONT(AA(6x12), jbmono_6x12, JBMONO_6X12, JBMONO_6X12_BPP);
FONT(AA(8x16), jbmono_8x16, JBMONO_8X16, JBMONO_8X16_BPP);
#if UI_FONT_12X24
FONT(AA(12x24), jbmono_12x24, JBMONO_12X24, JBMONO_12X24_BPP);
#endif
#if CONFIG_FONT_BIG
FONT(AA(9x18), jbmono_9x18, JBMONO_9X18, JBMONO_9X18_BPP);
#endif
#if CONFIG_FONT_XL
FONT(AA(16x32), jbmono_16x32, JBMONO_16X32, JBMONO_16X32_BPP);
#endif
#endif

#if !CONFIG_FONT_AA || defined(FONT_BOTH)
#include "fonts/spleen_6x12.inc"
#include "fonts/spleen_8x16.inc"
#if UI_FONT_12X24
#include "fonts/spleen_12x24.inc"
#endif
FONT(font_6x12, spleen_6x12, SPLEEN_6X12, 1);
#if UI_FONT_COMPACT_MONO
static const uint8_t spleen_8x16_compact[] = {
	0, 42, 17, 17, 17, 209, 17, 20, 111, 246, 102, 111, 246, 102, 42, 153,
	154, 153, 169, 153, 28, 15, 81, 15, 253, 208, 15, 125, 111, 241, 22, 111,
	241, 22, 248, 16, 42, 244, 102, 105, 17, 243, 54, 111, 182, 42, 158, 153,
	254, 112, 175, 253, 204, 207, 252, 122, 20, 17, 17, 28, 239, 16, 51, 187,
	187, 51, 241, 14, 28, 15, 23, 102, 68, 68, 102, 241, 112, 71, 111, 246,
	60, 241, 255, 241, 60, 111, 86, 21, 81, 17, 163, 17, 19, 87, 162, 17,
	28, 68, 102, 17, 51, 187, 34, 42, 7, 240, 206, 239, 253, 246, 111, 14,
	112, 42, 225, 143, 247, 88, 17, 17, 81, 42, 7, 68, 22, 179, 160, 42,
	7, 68, 207, 67, 68, 112, 42, 34, 207, 252, 204, 207, 252, 204, 106, 102,
	42, 10, 34, 72, 68, 112, 42, 7, 34, 8, 0, 112, 42, 10, 68, 22,
	51, 51, 42, 7, 0, 7, 0, 112, 42, 7, 0, 80, 68, 112, 87, 17,
	221, 29, 129, 21, 209, 221, 17, 163, 66, 22, 179, 59, 97, 68, 85, 221,
	165, 178, 19, 70, 100, 49, 171, 114, 64, 22, 51, 61, 147, 115, 47, 252,
	218, 175, 253, 218, 175, 253, 222, 114, 42, 7, 0, 10, 0, 0, 42, 8,
	0, 8, 0, 128, 42, 37, 34, 34, 34, 82, 42, 8, 0, 0, 0, 128,
	42, 37, 34, 143, 47, 34, 82, 42, 37, 34, 143, 47, 34, 34, 42, 37,
	34, 239, 13, 0, 80, 42, 0, 0, 10, 0, 0, 42, 21, 17, 17, 17,
	81, 42, 21, 17, 17, 17, 241, 240, 42, 0, 240, 204, 143, 255, 204, 0,
	0, 42, 34, 34, 34, 34, 82, 42, 240, 238, 202, 0, 0, 0, 42, 0,
	111, 254, 230, 204, 239, 252, 206, 0, 42, 7, 0, 0, 0, 112, 42, 8,
	0, 40, 34, 34, 44, 7, 0, 0, 192, 124, 97, 42, 8, 0, 8, 0,
	0, 42, 37, 34, 71, 68, 132, 42, 255, 31, 17, 17, 17, 17, 42, 0,
	0, 0, 0, 80, 42, 0, 0, 0, 144, 254, 16, 42, 0, 0, 0, 172,
	239, 14, 42, 0, 144, 158, 0, 0, 42, 0, 0, 69, 68, 132, 42, 74,
	100, 49, 43, 162, 28, 239, 51, 51, 51, 51, 51, 243, 62, 28, 34, 187,
	51, 17, 102, 68, 28, 103, 102, 102, 102, 102, 118, 20, 15, 225, 9, 225,
	58, 49, 97, 87, 71, 5, 0, 165, 34, 34, 8, 0, 0, 120, 85, 34,
	34, 82, 42, 68, 84, 0, 0, 80, 87, 5, 160, 34, 165, 242, 30, 51,
	115, 51, 51, 163, 85, 0, 0, 112, 68, 168, 34, 34, 8, 0, 0, 160,
	18, 209, 30, 17, 17, 207, 209, 18, 209, 17, 17, 17, 17, 241, 112, 42,
	34, 242, 204, 143, 253, 240, 15, 255, 216, 207, 12, 42, 51, 51, 51, 51,
	243, 28, 87, 207, 206, 204, 12, 112, 133, 0, 0, 0, 87, 7, 0, 0,
	167, 133, 0, 0, 128, 34, 162, 85, 0, 0, 80, 68, 116, 85, 32, 34,
	34, 87, 37, 114, 68, 168, 50, 51, 55, 51, 51, 239, 113, 5, 0, 0,
	80, 87, 0, 0, 233, 15, 113, 5, 192, 204, 252, 110, 87, 144, 238, 9,
	160, 5, 0, 0, 80, 68, 120, 165, 100, 49, 171, 28, 239, 16, 17, 241,
	112, 15, 23, 17, 241, 14, 28, 17, 17, 17, 17, 17, 17, 28, 15, 23,
	17, 241, 14, 239, 16, 17, 241, 112, 99, 47, 83, 207, 36, 250, 219, 191,
	45, 23, 81, 245, 8, 79, 160, 79, 240, 8, 20, 158, 233, 0,
};
// Offset in four-bit units minus 12 units per preceding glyph.
static const int8_t spleen_8x16_offset_delta[] = {
	0, -10, -10, -8, -8, 12, 18, 28, 22, 28, 34, 41, 36, 29, 20, 12,
	14, 22, 26, 26, 28, 36, 36, 36, 36, 36, 36, 33, 31, 31, 25, 25,
	25, 36, 36, 36, 36, 36, 38, 40, 42, 42, 42, 44, 50, 50, 52, 60,
	60, 60, 62, 62, 62, 64, 64, 66, 68, 68, 68, 68, 74, 76, 78, 74,
	65, 58, 55, 55, 52, 52, 49, 51, 51, 51, 53, 58, 70, 72, 71, 68,
	65, 65, 65, 62, 59, 61, 58, 57, 56, 53, 53, 50, 60, 62, 72, 69,
	65, 57, 60,
};
static const uint8_t compact_rows[] = {
	198, 24, 192, 48, 6, 126, 12, 124, 252, 108, 254, 96, 214, 0, 56,
};
const font_t font_8x16 = {
	SPLEEN_8X16_W, SPLEEN_8X16_H, SPLEEN_8X16_ASCENT, SPLEEN_8X16_MISSING, 1, false,
	spleen_8x16_compact, NULL
};
#else
FONT(font_8x16, spleen_8x16, SPLEEN_8X16, 1);
#endif
#if UI_FONT_12X24
FONT(font_12x24, spleen_12x24, SPLEEN_12X24, 1);
#endif
#if CONFIG_FONT_XL
#include "fonts/spleen_16x32.inc"
FONT(font_16x32, spleen_16x32, SPLEEN_16X32, 1);
#endif
#endif

// Latin-1 0xA0..0xFF as plain ASCII, for a font or a build without those glyphs
static const char fold[] = " !cLoY|S ca<--r-o+23'uP.,1o>///?"
			     "AAAAAAACEEEEIIIIDNOOOOOxOUUUUYPs"
			     "aaaaaaaceeeeiiiidnooooo/ouuuuypy";

char font_fold(char c)
{
	return (uint8_t)c >= FONT_LATIN1_FIRST ? fold[(uint8_t)c - FONT_LATIN1_FIRST] : c;
}

static int glyph_slot(const font_t *f, uint8_t c)
{
	unsigned slot;
	if (c >= 0x20 && c < 0x7F) {
		slot = c - 0x20u;
	} else if (c >= GLYPH_FIRST_EXTRA && c < GLYPH_FIRST_EXTRA + GLYPH_EXTRA_COUNT) {
		if (f->missing & (1u << (c - GLYPH_FIRST_EXTRA)))
			return -1;
		slot = 95u + (c - GLYPH_FIRST_EXTRA);
	} else if (c >= FONT_LATIN1_FIRST && f->latin1) {
		slot = 95u + GLYPH_EXTRA_COUNT + (c - FONT_LATIN1_FIRST);
	} else if (c >= FONT_LATIN1_FIRST) {
		slot = (unsigned)fold[c - FONT_LATIN1_FIRST] - 0x20u;	// the letter without its accent
	} else {
		return -1;
	}
	return (int)slot;
}

#if UI_FONT_COMPACT_MONO
static unsigned glyph_bits(const uint8_t *bits, unsigned *offset, unsigned count)
{
	unsigned bit = *offset;
	const uint8_t *p = bits + (bit >> 3);

	*offset = bit + count;
	return (((unsigned)p[0] | (unsigned)p[1] << 8) >> (bit & 7u)) & ((1u << count) - 1u);
}

const uint8_t *font_glyph_into(const font_t *f, uint8_t c, int *top, int *rows, uint8_t buffer[16])
{
	int slot = glyph_slot(f, c);
	if (slot < 0)
		return NULL;
	if (f != &font_5x8 && f != &font_8x16)
		return font_glyph(f, c, top, rows);

	unsigned offset = f == &font_5x8 ?
		(unsigned)(36 * slot + spleen_5x8_offset_delta[slot]) :
		(unsigned)(12 * slot + spleen_8x16_offset_delta[slot]) * 4u;
	unsigned header = glyph_bits(f->bits, &offset, 8);
	*top = (int)(header >> 4);
	*rows = (int)(header & 15u);
	for (int i = 0; i < *rows; ++i) {
		if (f == &font_5x8) {
			buffer[i] = (uint8_t)(glyph_bits(f->bits, &offset, 5) << 3);
		} else {
			unsigned token = glyph_bits(f->bits, &offset, 4);
			buffer[i] = token == 15u ? (uint8_t)glyph_bits(f->bits, &offset, 8) : compact_rows[token];
		}
	}
	return buffer;
}
#endif

const uint8_t *font_glyph(const font_t *f, uint8_t c, int *top, int *rows)
{
	int slot = glyph_slot(f, c);
	if (slot < 0)
		return NULL;
#if UI_FONT_COMPACT_MONO
	if (f == &font_5x8 || f == &font_8x16)
		return NULL; // Packed glyphs require caller-owned row storage.
#endif
	const uint8_t *g = f->bits + f->index[slot];
	*top = g[0];
	*rows = g[1];
	return g + 2;
}
