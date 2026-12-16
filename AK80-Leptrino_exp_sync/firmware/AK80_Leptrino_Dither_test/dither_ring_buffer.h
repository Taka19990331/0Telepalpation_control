#pragma once
#include "dither_sample.h"
#ifndef DMAMEM
#define DMAMEM
#endif
namespace DitherRing {
constexpr uint32_t CAPACITY=4096,MASK=CAPACITY-1;
static_assert((CAPACITY&MASK)==0,"Power of two required");
DMAMEM static DitherSample ringBuffer[CAPACITY];
static volatile uint32_t head=0,tail=0,attempted=0,dropped=0,highWatermark=0;
inline void memoryBarrier(){
#if defined(__arm__)
 asm volatile("dmb" ::: "memory");
#else
 __atomic_thread_fence(__ATOMIC_SEQ_CST);
#endif
}
// Reset only with producer and consumer stopped.
inline void reset(){head=tail=attempted=dropped=highWatermark=0;memoryBarrier();}
inline uint32_t available(){return uint32_t(head-tail);}
inline bool push(DitherSample s){s.sampleIndex=attempted++;const uint32_t h=head,t=tail;
 if(uint32_t(h-t)>=CAPACITY){++dropped;return false;}
 memoryBarrier();ringBuffer[h&MASK]=s;memoryBarrier();head=h+1;
 const uint32_t used=h+1-t;if(used>highWatermark)highWatermark=used;return true;
}
inline bool pop(DitherSample& s){const uint32_t t=tail,h=head;if(t==h)return false;
 memoryBarrier();s=ringBuffer[t&MASK];memoryBarrier();tail=t+1;return true;}
}
