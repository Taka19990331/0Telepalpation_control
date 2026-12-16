#include <assert.h>
#include <math.h>
#include "../firmware/AK80_Leptrino_Dither_test/dither_controller.h"
int main(){
 const double frequencies[]={5.,8.,10.,12.};
 for(double f:frequencies){auto g=calculatePDGains(f,.9);assert(fabs(g.kp-.0116806*pow(2*3.141592653589793*f,2))<1e-10);assert(fabs(g.kd-(2*.9*.0116806*2*3.141592653589793*f-.0222278))<1e-10);}
 DitherConfig c;assert(validConfig(c));assert(calculatePeriodTicks(2)==1000);
 assert(c.durationS*2000==40000);
 uint32_t positive=0,negative=0;
 for(uint32_t i=0;i<40000;++i){const int32_t x=offsetSteps(c,i,1000);assert(x==(i%1000<500?8:-8));if(x>0)++positive;else ++negative;assert(32768+x>=0&&32768+x<=65535);}
 assert(positive==20000&&negative==20000);
 assert(!validCenter(7,8)&&validCenter(8,8)&&validCenter(65527,8)&&!validCenter(65528,8));
 CenterEstimator e;e.observe(30000,1);e.observe(40000,1);assert(!e.valid());e.observe(30003,2);assert(e.valid()&&e.centerRaw()==30002);
 e.reset();e.observe(100,0xffffffff);e.observe(102,0);assert(e.centerRaw()==101);
 const double invalid[]={0.,-1.,INFINITY,NAN,1e-300,2001.};
 for(double bad:invalid)assert(!validFrequency(bad));
 assert(validFrequency(2000));assert(calculatePeriodTicks(2000)==2);
 c.gains.kp=501;assert(!validConfig(c));c=DitherConfig{};c.durationS=.0001;assert(!validConfig(c));
 c=DitherConfig{};c.wave=DitherWave::SINE;assert(offsetSteps(c,250,1000)==8&&offsetSteps(c,750,1000)==-8);
}

