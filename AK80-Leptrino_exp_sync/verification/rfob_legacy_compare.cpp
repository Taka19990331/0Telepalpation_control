#include <stdio.h>
#include <math.h>
#include "../../controller_implementation/trans_ctrl_RFOB_Gravity_Fric2/controller.h"
#include "../firmware/AK80_Leptrino_RFOB_control_v2/stribeck_rfob.h"
#include "../firmware/AK80_Leptrino_RFOB_control_v2/lugre_rfob.h"
// Frozen pre-change LuGre is byte-identical in the existing test firmware.
#undef RFOB_PARAMETER_METADATA
#define RFOBParameterValues BaselineParameterValues
#define RFOBParameters BaselineParameters
#define LuGreRFOB BaselineLuGreRFOB
#define rfob_math baseline_rfob_math
#include "../firmware/AK80_Leptrino_RFOB_test_v2/lugre_rfob.h"
#undef rfob_math
#undef LuGreRFOB
int main() {
  ControlAlgorithm::Controller reference;
  StribeckRFOB<float> legacy;
  LuGreRFOB<float> lugre;
  BaselineLuGreRFOB<float> baseline;
  unsigned count=0;
  for (unsigned run=0;run<3;++run) {
    reference.resetObserver(); legacy.reset(); lugre.reset(); baseline.reset();
    for (unsigned i=0;i<100000;++i) {
      const float q=0.8f*sinf(i*0.001f),v=i%17 ? 4.0f*sinf(i*0.017f) : 0;
      const float tau=0.7f*cosf(i*0.031f);
      reference.update(1,v,tau,0);
      const auto a=legacy.update(q,v,tau);
      if (a.fault || a.torque!=reference.signals.external || a.velocity!=reference.signals.velocity || a.friction!=reference.signals.friction) return 1;
      const auto b=lugre.update(q,v,tau); const auto c=baseline.update(q,v,tau);
      if (b.torque!=c.torque || b.velocity!=c.velocity || b.friction!=c.friction || b.fault!=c.fault) return 2;
      if (i==0 && a.torque!=0) return 3;
      ++count;
    }
  }
  if (!legacy.update(0,NAN,0).fault || !legacy.update(0,0,0).fault) return 4;
  legacy.reset(); if (legacy.update(0,1,0).fault) return 5;
  printf("PASS: %u exact legacy and LuGre samples; initialization, reset, fault latch\n",count);
}
