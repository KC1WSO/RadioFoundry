// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
#if RT4D_MIXED_CHANNEL_RX && CONFIG_RT4D_VFO_DUAL12
#include "vfo_m17_late.h"
#include <stdlib.h>
#include <string.h>

// 17-tap Q7 discriminator equalizer, fitted only on stream sync symbols.
// No callsign, link data, frame number or fixed phase is used.
static const int8_t taps[] = {-36,18,63,28,-29,-49,-41,-6,63,-12,-30,-11,30,44,-32,-8,38};


static int sample(const uint8_t *p, unsigned k)
{
	int nibble = (p[k/2] >> ((k&1) ? 0 : 4)) & 15;
	return (nibble ^ 8) - 8;
}

static void phase(rt4d_m17_late_t *s)
{
	// Collapse the eight sync projections into one 35-tap dot product.
	// Add sign[j]*taps[k] at floor(5*j/2)+k and ceil(5*j/2)+k.
	static const int16_t ref[35] = {
		72,-36,-90,-38,-23,79,47,0,-74,48,-62,90,162,-45,139,10,-236,-230,
		-115,75,128,22,-8,-199,-106,175,161,-142,-99,121,90,-64,-40,30,38
	};
	int best = 0;
	for (unsigned i=0; i<480; ++i) {
		int dot = 0;
		for (unsigned j=0; j<35; ++j)
			dot += ref[j]*s->fold[(i+j)%480];
		if (abs(dot)>abs(best)) {
			best = dot;
			s->skip = i;
		}
	}
	s->rejected = abs(best)<9000;
	s->polarity = best<0 ? -1 : 1;
	s->n = 0;
}

static int level(const rt4d_m17_late_t *s, unsigned symbol)
{
	unsigned first = 5*symbol/2;
	int value = 0;
	for (unsigned j=0; j<17; ++j)
		value += taps[j]*(s->fold[first+j]+s->fold[first+j+(symbol&1)]);
	return s->polarity*value-148;
}

static int counter(rt4d_m17_late_t *s)
{
	// Last 24 LICH bits after interleaving. pos maps to the air symbol
	// index. 0xa1df34 carries whitening signs, LSB first. Odd LICH bits use magnitude.
	static const uint8_t pos[24] = {156,40,17,85,62,130,107,175,152,36,13,81,58,126,103,171,148,32,9,77,54,122,99,167};
	int16_t bits[24];
	for (unsigned i=0; i<24; ++i) {
		int y = level(s,pos[i]);
		// A 1.75 level split allows for residual gain loss.
		int v = i&1 ? abs(y)-448 : -y;
		if ((0xa1df34u>>i)&1u) v=-v;
		// Samples span -8..7. Sum of tap magnitudes is 538 and
		// signed sum is 30, so |y| <= 15*538+30+148 = 8248.
		// Two magnitude bits per row bound |sum| by 4*8248-896.
		bits[i]=v;
	}
	// All frame projections are complete. Reuse the sample buffer.
	for (unsigned i=0; i<24; ++i) {
		int v = bits[i];
		int16_t *row=s->lut[i/4];
		unsigned width=1u<<(i%4);
		if (width==1) row[0]=0;
		for (unsigned j=width; j--;) {
			row[2*j+1]=row[j]+v;
			row[2*j]=row[j]-v;
		}
	}
	// Unrestricted weighted Golay(24,12) maximum, including all invalid
	// reserved bits and counters. Do not search again on a failed check.
	static const uint16_t delta[12]={0x8eb,0x1d5,0xb42,0x684,0x5e3,0x32e,
		0xeb7,0xd6d,0xad9,0x5b1,0x38a,0xfff};
	int best=-1000000, winner=-1;
	unsigned parity=0;
	for (unsigned i=0;i<4096;++i) {
		if (i) parity^=delta[__builtin_ctz(i)];
		unsigned word=(i<<12)|parity;
		int value=0;
		for (unsigned k=0;k<6;++k)
			value+=s->lut[k][(word>>(20-4*k))&15];
		if (value==best) winner=-1;
		if (value>best) {best=value; winner=(int)i;}
	}
	if (winner<0 || (winner&31) || (winner&255)>=192) return -1;
	return (winner&255)/32;
}

static bool confirm(rt4d_m17_late_t *s)
{
	int good=0, score=0;
	for (unsigned j=0;j<8;++j) {
		int v=level(s,j);
		if (!(0xb0u & (1u<<j))) v=-v; // Stream sync signs, LSB first.
		score+=v;
		good+=v>0;
	}
	if (good>=7 && score>=2560) {
		s->syncs++;
		if (good==8) ++s->exact;
		int c=counter(s);
		if (c>=0) {
			unsigned origin=((unsigned)c+12-s->frames)%6;
			if (s->seen && s->origin!=origin) s->rejected=true;
			s->origin=origin;
			s->seen |= 1u<<c;
		}
	}
	s->frames++;
	if (!s->rejected && s->exact && s->syncs>=5 && (s->seen & (s->seen-1))) return true;
	if (s->frames>=7) s->rejected=true;
	return false;
}

__attribute__((noinline)) bool rt4d_m17_late_feed(rt4d_m17_late_t *s, const uint8_t packed[180])
{
	if (s->rejected) memset(s, 0, sizeof(*s));
	for (unsigned j=0;j<360 && !s->rejected;++j) {
		int y=sample(packed,j);
		if (!s->polarity) {
			s->fold[s->n%480]+=y;
			if (++s->n==1440) phase(s);
		} else if (s->skip) --s->skip;
		else {
			s->fold[s->n]=y;
			if (++s->n==480) {
				s->n=0;
				if (confirm(s)) return true;
			}
		}
	}
	return false;
}
#endif
