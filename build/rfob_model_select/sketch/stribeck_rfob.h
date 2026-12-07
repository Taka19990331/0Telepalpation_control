#line 1 "C:\\0Telepalpation_control\\AK80-Leptrino_exp_sync\\firmware\\AK80_Leptrino_RFOB_control_v2\\stribeck_rfob.h"
#pragma once
#include <math.h>
#include "stribeck_parameters.h"
// Faithful Motor ID2 observer from trans_ctrl_RFOB_Gravity_Fric2/controller.h.
// No gravity, torque bias, external feedforward, velocity filter or deadband.
template<class T> class StribeckRFOB {
  static_assert(sizeof(T)==sizeof(float), "Legacy observer uses float32");
  float state=0;
  bool initialized=false, faulted=false;
  const float alpha=1.0f-expf(-LegacyParameters::g*LegacyParameters::dt_s);
public:
  struct Output { float torque, velocity, friction; bool fault; };
  void reset() { state=0; initialized=faulted=false; }
  Output update(T positionRad, T velocity, T motorTorque) {
    using namespace LegacyParameters;
    (void)positionRad;
    if (faulted || !isfinite(velocity) || !isfinite(motorTorque)) {
      faulted=true; return {NAN,velocity,NAN,true};
    }
    const float tc=velocity>0 ? positive_tc : negative_tc;
    const float ts=velocity>0 ? positive_ts : negative_ts;
    const float vs=velocity>0 ? positive_vs : negative_vs;
    const float b=velocity>0 ? positive_b : negative_b;
    const float ratio=velocity/vs;
    const float magnitude=tc+(ts-tc)*expf(-ratio*ratio);
    const float friction=velocity==0 ? 0 : (velocity>0 ? magnitude : -magnitude)+b*velocity;
    const float input=motorTorque-0.0f-friction-0.0f+inertia_kg_m2*g*velocity;
    if (!initialized) { state=inertia_kg_m2*g*velocity; initialized=true; }
    else state+=alpha*(input-state);
    const float external=inertia_kg_m2*g*velocity-state;
    faulted=!isfinite(alpha)||!isfinite(friction)||!isfinite(input)||!isfinite(state)||!isfinite(external);
    return {external,velocity,friction,faulted};
  }
};
