#line 1 "C:\\0Telepalpation_control\\AK80-Leptrino_exp_sync\\firmware\\AK80_Leptrino_RFOB_test_v2\\lugre_rfob.h"
#pragma once
#include <math.h>
namespace rfob_math {
inline float exp(float x) { return expf(x); }
inline double exp(double x) { return ::exp(x); }
inline float expm1(float x) { return expm1f(x); }
inline double expm1(double x) { return ::expm1(x); }
inline float abs(float x) { return fabsf(x); }
inline double abs(double x) { return fabs(x); }
}
#include "rfob_parameters.h"

// Python reference ZOH, train_v2 Q2. One call per 500 us, including held CAN samples.
// T=double is used by the host replay only; the Teensy uses float.
template<class T> class LuGreRFOB {
  using P = RFOBParameters<T>;
  T q0{}, qd{}, vq{}, v_lp{}, vf{}, z{}, x1{}, x2{};
  bool initialized=false;
  static T deadzone(T a, T d) {
    if (a!=a) return a; // Preserve NaN for the diagnostic record.
    return a > d ? a-d : (a < -d ? a+d : T(0));
  }
public:
  struct Output { T torque{}, velocity{}, friction{}; bool fault=false; };
  void reset() { q0=qd=vq=v_lp=vf=z=x1=x2=T(0); initialized=false; }
  Output update(T q, T dq, T tau_fb) {
    if (!__builtin_isfinite(q) || !__builtin_isfinite(dq) || !__builtin_isfinite(tau_fb))
      return {T(NAN),T(NAN),T(NAN),true};
    if (!initialized) {
      q0=q; qd=vq=z=x1=x2=T(0);
      v_lp=deadzone(dq,P::delta_v); vf=P::w0*v_lp;
    }
    const T step=deadzone((q-q0)-qd,P::delta_q);
    qd+=step;
    const T vm=deadzone(dq,P::delta_v);
    vq=P::rho*vq+P::k_mix*step/P::dt;
    v_lp+=P::k_mix*(vm-v_lp);
    const T v_mix=P::w0*vm+(T(1)-P::w0)*(vm-v_lp+vq);
    vf+=P::k_v*(v_mix-vf);
    const T v=deadzone(vf,P::delta_vhat);
    const T ratio=v/P::vs;
    const T h=P::tc+(P::ts-P::tc)*rfob_math::exp(-(ratio*ratio));
    const T lam=P::sigma0*rfob_math::abs(v)/h;
    const T zdot=v-lam*z;
    const T friction=P::sigma0*z+P::sigma1*zdot+P::sigma2*v;
    const T r=friction-tau_fb;
    if (!initialized) {
      x1=r; x2=T(2)*P::zeta*r-P::J*P::g*v; initialized=true;
    }
    // Output uses the old states. Both next states use the same old pair.
    const T tau_hat=deadzone(x1,P::delta_tau);
    const T nx1=P::a00*x1+P::a01*x2+P::b00*v+P::b01*r;
    const T nx2=P::a10*x1+P::a11*x2+P::b10*v+P::b11*r;
    x1=nx1; x2=nx2;
    if (lam==T(0)) z+=v*P::dt;
    else z+=(-rfob_math::expm1(-lam*P::dt)/lam)*zdot;
    const bool fault=!(__builtin_isfinite(tau_hat) && __builtin_isfinite(v) &&
      __builtin_isfinite(friction) && __builtin_isfinite(qd) && __builtin_isfinite(vq) &&
      __builtin_isfinite(v_lp) && __builtin_isfinite(vf) && __builtin_isfinite(z) && __builtin_isfinite(x1) && __builtin_isfinite(x2));
    return {tau_hat,v,friction,fault};
  }
};
