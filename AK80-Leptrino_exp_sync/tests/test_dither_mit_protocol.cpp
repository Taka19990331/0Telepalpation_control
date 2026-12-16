#include <assert.h>
#include <string.h>
#include <math.h>
#include "../firmware/AK80_Leptrino_Dither_test/dither_controller.h"
int main(){
 MITCommandRaw c{0x1234,0xabc,0xdef,0x567,0x890};uint8_t b[8];packMIT(c,b);
 const uint8_t expected[]={0x12,0x34,0xab,0xcd,0xef,0x56,0x78,0x90};assert(!memcmp(b,expected,8));
 const unsigned positions[]={0u,32767u,65535u}, raw12[]={0u,2047u,4095u};
 for(unsigned p:positions)for(unsigned v:raw12)for(unsigned t:raw12){
  c={uint16_t(p),uint16_t(v),0,0,uint16_t(t)};packMIT(c,b);
  // Standard AK80 branch of MIT_test::packRawCommand, without a production dependency.
  uint8_t legacy[]={uint8_t(p>>8),uint8_t(p),uint8_t(v>>4),uint8_t((v&15)<<4),0,0,uint8_t(t>>8),uint8_t(t)};
  assert(!memcmp(b,legacy,8));
 }
 assert(encodeMIT(-12.5,-12.5,12.5,16)==0&&encodeMIT(12.5,-12.5,12.5,16)==65535);
 assert(encodeMIT(0,-37.5,37.5,12)==2047&&encodeMIT(0,-32,32,12)==2047);
 assert(fabs(decodeMIT(2047,-32,32,12)+32./4095)<1e-12);
 assert(!validMIT(NAN,0,500)&&!validMIT(INFINITY,0,500)&&!validMIT(501,0,500));
 DitherConfig cfg;c=prepareCommand(cfg);c.p=32776;struct F{double positionRad,speedRadS;}fb{decodeMIT(32768,-12.5,12.5,16),.1};
 auto e=estimateMITCommand(c,fb);assert(c.t==2047&&c.v==2047);
 assert(fabs(e.tauTotal-(e.tauP+e.tauD+decodeMIT(2047,-32,32,12)))<1e-12);
 assert(fabs(e.tauP-decodeMIT(c.kp,0,500,12)*8*25/65535)<1e-12);
}

