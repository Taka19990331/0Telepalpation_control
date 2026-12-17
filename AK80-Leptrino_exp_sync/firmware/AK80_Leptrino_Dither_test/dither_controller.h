#pragma once
#include <stdint.h>
#include <math.h>
#include <limits.h>
#include "dither_mit_protocol.h"
struct PDGains { double kp,kd; };
inline PDGains calculatePDGains(double fn,double zeta){const double wn=6.2831853071795864769*fn;return {DitherParameters::J*wn*wn,2*zeta*DitherParameters::J*wn-DitherParameters::B};}
struct DitherConfig;
inline PDGains scaledGains(const DitherConfig& c);
enum class DitherWave:uint8_t {SQUARE=0,SINE=1};
struct DitherConfig {
 uint16_t amplitudeSteps=8;double frequencyHz=2,naturalFrequencyHz=5,zeta=.9; //dither amplitude, initially 8
 double kp_scale=10.0,kd_scale=1.0;
 PDGains gains=calculatePDGains(5,.9);DitherWave wave=DitherWave::SQUARE;bool directGains=false;
};
inline PDGains scaledGains(const DitherConfig& c){return {c.gains.kp*c.kp_scale,c.gains.kd*c.kd_scale};}
inline bool validFrequency(double hz){
 if(!isfinite(hz)||hz<=0)return false;
 const double half=2000.0/(2*hz);
 return isfinite(half)&&half>=.5&&half<double(UINT32_MAX/2u)+.5;
}
inline uint32_t calculatePeriodTicks(double hz){return 2u*uint32_t(llround(2000.0/(2*hz)));}
inline bool validConfig(const DitherConfig& c){
 const PDGains effective=scaledGains(c);
 return c.amplitudeSteps>0&&c.amplitudeSteps<=32767&&validFrequency(c.frequencyHz)&&
 isfinite(c.naturalFrequencyHz)&&c.naturalFrequencyHz>0&&isfinite(c.zeta)&&c.zeta>0&&
 isfinite(c.kp_scale)&&c.kp_scale>=0&&isfinite(c.kd_scale)&&c.kd_scale>=0&&
 validMIT(effective.kp,0,500)&&validMIT(effective.kd,0,5);
}
inline bool validCenter(uint16_t center,uint16_t amplitude){return int32_t(center)-amplitude>=0&&uint32_t(center)+amplitude<=65535;}
inline int32_t squareOffsetSteps(uint32_t tick,uint32_t period,uint16_t amplitude){return tick%period<period/2?int32_t(amplitude):-int32_t(amplitude);}
inline int32_t offsetSteps(const DitherConfig& c,uint32_t tick,uint32_t period){return c.wave==DitherWave::SQUARE?squareOffsetSteps(tick,period,c.amplitudeSteps):int32_t(lround(c.amplitudeSteps*sin(6.2831853071795864769*(tick%period)/period)));}
inline MITCommandRaw prepareCommand(const DitherConfig& c){using namespace DitherParameters;const PDGains gains=scaledGains(c);return {0,uint16_t(encodeMIT(0,V_MIN,V_MAX,12)),uint16_t(encodeMIT(gains.kp,0,500,12)),uint16_t(encodeMIT(gains.kd,0,5,12)),uint16_t(encodeMIT(0,T_MIN,T_MAX,12))};}
struct CenterEstimator {
 uint64_t rawSum=0;uint32_t count=0,lastSequence=0;bool observed=false;
 void reset(){rawSum=0;count=lastSequence=0;observed=false;}
 void observe(uint16_t raw,uint32_t sequence){if(observed&&sequence==lastSequence)return;observed=true;lastSequence=sequence;rawSum+=raw;++count;}
 bool valid()const{return count>=2;}
 uint16_t centerRaw()const{return uint16_t((rawSum+count/2)/count);}
};
