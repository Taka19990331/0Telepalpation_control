#include <stdio.h>
#include <math.h>
#include <time.h>
#include "C:/0Telepalpation_control/build/rfob_v2_mixed_before/firmware/AK80_Leptrino_RFOB_test_v2/lugre_rfob.h"
int main() {
 float q[1024],v[1024],t[1024];
 for(int i=0;i<1024;++i){q[i]=3.0f+.2f*sinf(i*.01f);v[i]=2.f*cosf(i*.01f);t[i]=.1f*sinf(i*.02f);}
 LuGreRFOB<float> estimator;
 volatile float checksum=0;
 const int n=2000000;
 const clock_t start=clock();
 for(int k=0;k<n;++k){const int i=k&1023;auto x=estimator.update(q[i],v[i],t[i]);checksum=checksum+x.torque;}
 const double seconds=double(clock()-start)/CLOCKS_PER_SEC;
 printf("{\"object_bytes\":%llu,\"samples\":%d,\"seconds\":%.9f,\"checksum\":%.9g}\n",(unsigned long long)sizeof(estimator),n,seconds,double(checksum));
}
