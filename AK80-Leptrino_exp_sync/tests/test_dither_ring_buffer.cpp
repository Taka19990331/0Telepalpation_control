#include <assert.h>
#include "../firmware/AK80_Leptrino_Dither_test/dither_ring_buffer.h"
int main(){
 using namespace DitherRing;reset();DitherSample s{};
 for(unsigned i=0;i<4096;++i){s.ditherTick=i;assert(push(s));}
 assert(available()==4096&&highWatermark==4096);assert(!push(s));assert(attempted==4097&&dropped==1);
 for(unsigned i=0;i<128;++i){assert(pop(s));assert(s.sampleIndex==i&&s.ditherTick==i);}
 s.ditherTick=4097;assert(push(s));
 for(unsigned i=128;i<4096;++i){assert(pop(s));assert(s.sampleIndex==i);}
 assert(pop(s)&&s.sampleIndex==4097&&s.ditherTick==4097);assert(!pop(s));
 reset();head=tail=0xfffffff0;
 for(unsigned n=0;n<8192;++n){s.ditherTick=n;assert(push(s));assert(pop(s));assert(s.ditherTick==n&&s.sampleIndex==n);}
 assert(!available()&&head==tail&&attempted==8192);
}
