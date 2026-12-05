#include <stdio.h>
#include <math.h>
#include "C:/0Telepalpation_control/build/rfob_v2_mixed_before/firmware/AK80_Leptrino_RFOB_test_v2/lugre_rfob.h"
int main(int argc,char** argv) {
  if(argc!=3) return 2;
  FILE* in=fopen(argv[1],"rb"); FILE* out=fopen(argv[2],"wb");
  if(!in||!out) return 3;
  LuGreRFOB<float> single;
  LuGreRFOB<double> precision;
  double input[3];
  while(fread(input,sizeof(input),1,in)==1) {
    auto a=single.update(float(input[0]),float(input[1]),float(input[2]));
    auto b=precision.update(input[0],input[1],input[2]);
    double result[]={a.torque,b.torque,a.velocity,b.velocity,a.friction,b.friction,double(a.fault),double(b.fault)};
    if(fwrite(result,sizeof(result),1,out)!=1) return 4;
  }
  fclose(in); fclose(out);
  // Reset must reproduce a fresh instance, including all velocity/LuGre/Q states.
  single.reset(); LuGreRFOB<float> fresh;
  for(int k=0;k<1000;++k) {
    float q=0.2f*sinf(k*0.02f),v=0.5f*cosf(k*0.03f),t=0.1f;
    auto a=single.update(q,v,t); auto b=fresh.update(q,v,t);
    if(a.torque!=b.torque || a.velocity!=b.velocity || a.friction!=b.friction) return 5;
  }
  if(!single.update(NAN,0,0).fault || !single.update(0,INFINITY,0).fault ||
     !single.update(0,0,INFINITY).fault) return 6;
  // The double instance must reset all states as well.
  precision.reset(); LuGreRFOB<double> freshDouble;
  for(int k=0;k<1000;++k) {
    auto a=precision.update(k*.00001,.2,.1);
    auto b=freshDouble.update(k*.00001,.2,.1);
    if(a.torque!=b.torque || a.velocity!=b.velocity || a.friction!=b.friction || a.fault!=b.fault) return 7;
  }
  // Invalid first input must not initialize or contaminate either estimator.
  LuGreRFOB<float> invalid, clean;
  if(!invalid.update(INFINITY,0,0).fault) return 8;
  auto a=invalid.update(3,.2,.1), b=clean.update(3,.2,.1);
  if(a.torque!=b.torque || a.velocity!=b.velocity || a.friction!=b.friction) return 9;
  return 0;
}
