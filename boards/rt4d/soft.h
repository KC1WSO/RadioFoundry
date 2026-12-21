// SPDX-License-Identifier: MIT
#pragma once
#include <stdint.h>
#include <string.h>
#include "ref.h"
// Match the changes in the discriminator after analog filtering. Score
// normalized, signed sync against each reference, then require repeated
// peaks of the same sign separated by the protocol frame interval.
typedef struct {
 int8_t delta[130], prev[3];
 uint8_t pos,phase,head;
 uint16_t hits[24]; // 2,3,6,12 blocks of history plus one
} soft_state;
typedef struct {
 const int8_t *w;
 uint16_t energy,period;
 uint8_t n,cut,mode,need,off,slots;
} soft_ref;
#define PAT(n,p,c,m,k,o,s) {ref_##n,E_##n,p,sizeof(ref_##n),c,m,k,o,s}
static const soft_ref patterns[]={
 PAT(nx96,480,70,3,4,0,2), PAT(nx48,960,76,7,4,2,3),
 PAT(p25,2160,70,2,2,5,6), PAT(dmr,4320,76,1,2,11,12)};
#undef PAT
static inline int soft_dot4(int acc, const int8_t *samples, const int8_t *ref)
{
#if defined(__ARM_FEATURE_DSP) && defined(__ARM_ARCH_7EM__)
 uint32_t a, b, x, y;
 memcpy(&a,samples,sizeof a);
 memcpy(&b,ref,sizeof b);
 __asm__("sxtb16 %[x],%[a]\n\t"
         "sxtb16 %[y],%[b]\n\t"
         "smlad %[acc],%[x],%[y],%[acc]\n\t"
         "sxtb16 %[x],%[a],ror #8\n\t"
         "sxtb16 %[y],%[b],ror #8\n\t"
         "smlad %[acc],%[x],%[y],%[acc]"
         : [acc] "+&r"(acc), [x] "=&r"(x), [y] "=&r"(y)
         : [a] "r"(a), [b] "r"(b) : "cc");
 return acc;
#else
 return acc+samples[0]*ref[0]+samples[1]*ref[1]+samples[2]*ref[2]+samples[3]*ref[3];
#endif
}

static inline uint8_t soft_feed(soft_state *s,const uint8_t *packed, uint8_t excluded){
 uint16_t peak[4]={0},at[4]={0};
 int energy[4]={0};
 // Seed each complete reference window from the existing history.
 for(int k=0;k<4;k++){
  const int8_t *prior=s->delta+s->pos+65-patterns[k].n;
  for(int a=0;a<patterns[k].n;a++)energy[k]+=prior[a]*prior[a];
 }
 for(int i=0;i<360;i++){
  int v=(packed[i/2]>>((i&1)?0:4))&15;
  if(v>=8)v-=16;
  int d=v-s->prev[i%3];s->prev[i%3]=v;
  unsigned j=s->pos;
  // Read the outgoing value before the longest window overwrites it.
  for(int k=0;k<4;k++){
   int outgoing=s->delta[j+65-patterns[k].n];
   energy[k]+=d*d-outgoing*outgoing;
  }
  s->delta[j]=s->delta[j+65]=d;
  s->pos=(j+1)%65;
  for(int k=0;k<4;k++){
   const soft_ref *r=patterns+k;
   if(excluded&(1u<<r->mode))continue;
   const int8_t *x=s->delta+j+66-r->n;
   int en=energy[k];
   if(en<r->n)continue;
   int dot=0;
   unsigned a=0;
   for(;a+4u<=r->n;a+=4u)dot=soft_dot4(dot,x+a,r->w+a);
   for(;a<r->n;a++)dot+=x[a]*r->w[a];
   uint32_t sq=(uint32_t)dot*dot;
   uint32_t norm=en*r->energy;
   if(sq<norm/3)continue;
   uint32_t q=sq/(norm/10000+1);
   if(q>peak[k]){peak[k]=q;at[k]=i|(dot<0?512:0);}
  }
 }
 int result=0;
 for(int k=0;k<4;k++){
  const soft_ref *r=patterns+k;
  uint16_t val=0;
  if(peak[k]>=r->cut*r->cut){
   int count=1;
   int delay=(r->period+359-(at[k]&511))/360;
   unsigned idx=(s->head+12-delay)%r->slots;
   uint16_t prev=s->hits[r->off+idx];
   int dt=delay*360+(at[k]&511)-(prev&511)-r->period;
   if(dt>=-2&&dt<=2&&!((prev^at[k])&512))count+=prev>>10;
   if(count>=r->need){result=result?9:r->mode;count=r->need;}
   val=at[k]|(count<<10);
  }
  s->hits[r->off+s->head%r->slots]=val;
 }
 s->head=(s->head+1)%12;
 return result;
}
