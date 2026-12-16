#pragma once
#include <stdint.h>
#include <math.h>
#include "dither_parameters.h"
struct MITCommandRaw { uint16_t p,v,kp,kd,t; };
inline bool validMIT(double x,double lo,double hi){return isfinite(x)&&x>=lo&&x<=hi;}
// Call only after validating inputs; truncation matches MIT_test.
inline uint32_t encodeMIT(double x,double lo,double hi,unsigned bits){return static_cast<uint32_t>((x-lo)*((1u<<bits)-1u)/(hi-lo));}
inline double decodeMIT(uint32_t raw,double lo,double hi,unsigned bits){return lo+double(raw)*(hi-lo)/((1u<<bits)-1u);}
inline void packMIT(const MITCommandRaw& c,uint8_t data[8]){
 data[0]=uint8_t(c.p>>8);data[1]=uint8_t(c.p);data[2]=uint8_t(c.v>>4);
 data[3]=uint8_t(((c.v&15)<<4)|(c.kp>>8));data[4]=uint8_t(c.kp);
 data[5]=uint8_t(c.kd>>4);data[6]=uint8_t(((c.kd&15)<<4)|(c.t>>8));data[7]=uint8_t(c.t);
}
struct CommandEstimate { double tauP,tauD,tauTotal; };
template<class F> inline CommandEstimate estimateMITCommand(const MITCommandRaw& c,const F& f){
 using namespace DitherParameters;
 CommandEstimate e;
 e.tauP=decodeMIT(c.kp,KP_MIN,KP_MAX,12)*(decodeMIT(c.p,P_MIN,P_MAX,16)-f.positionRad);
 e.tauD=decodeMIT(c.kd,KD_MIN,KD_MAX,12)*(decodeMIT(c.v,V_MIN,V_MAX,12)-f.speedRadS);
 e.tauTotal=e.tauP+e.tauD+decodeMIT(c.t,T_MIN,T_MAX,12);return e;
}
