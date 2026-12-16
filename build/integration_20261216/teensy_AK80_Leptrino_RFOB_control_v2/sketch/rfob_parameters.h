#line 1 "C:\\0Telepalpation_control\\AK80-Leptrino_exp_sync\\firmware\\AK80_Leptrino_RFOB_control_v2\\rfob_parameters.h"
#pragma once
// Frozen JSON + scipy ZOH coefficients. ISR performs no discretization.
// Preserve the source estimator identity; control firmware has separate IDs.
#define RFOB_ESTIMATOR_IMPLEMENTATION_ID "sha256:d82b116964142ace660d22d05e58966a4c393649ba616d444d7fd2cdba005e49"
#define RFOB_CONTROL_IMPLEMENTATION_ID "trans_controller_manual_v2"
#define RFOB_PARAMETER_METADATA \
  "# firmware_variant=AK80_Leptrino_RFOB_test_v2\n" \
  "# control_firmware_id=AK80_Leptrino_RFOB_control_v2\n" \
  "# control_implementation_id=" RFOB_CONTROL_IMPLEMENTATION_ID "\n" \
  "# model_id=v2_Q2\n" \
  "# estimator=lugre-rfob-reference-zoh-v1\n" \
  "# q_order=2\n" \
  "# parameter_dataset=train_v2\n" \
  "# n_trials=10000\n" \
  "# best_trial=8356\n" \
  "# parameter_sha256=9700a1e46f4f42197f04cf513ebe4f2690320ae7a785220573ebbc4039458323\n" \
  "# implementation_id=" RFOB_ESTIMATOR_IMPLEMENTATION_ID "\n" \
  "# estimator_implementation_id=" RFOB_ESTIMATOR_IMPLEMENTATION_ID "\n" \
  "# numeric_precision=mixed_float32_float64\n"
template<class T> struct RFOBParameterValues {
  static constexpr T J=T(0.0088996619060346237);
  static constexpr T tc=T(0.26750682266419179);
  static constexpr T delta_ts=T(0.99997114186123381);
  static constexpr T vs=T(0.032614410513212906);
  static constexpr T sigma0=T(2227.3377537452093);
  static constexpr T sigma1=T(0.69954307381162439);
  static constexpr T sigma2=T(3.0893609498085117e-06);
  static constexpr T delta_q=T(1.5330459123334776e-05);
  static constexpr T delta_v=T(0.0923217442211898);
  static constexpr T delta_vhat=T(3.4721756702995471e-08);
  static constexpr T delta_tau=T(0.035073113530918971);
  static constexpr T f_mix=T(98.961055101870912);
  static constexpr T w0=T(0.037026034181310882);
  static constexpr T f_v=T(22.184319116491025);
  static constexpr T f_q=T(109.54209361019227);
  static constexpr T zeta=T(1.4999193009639527);
  static constexpr T ts=T(1.2674779645254257);
  static constexpr T dt=T(0.00050000000000000001);
  static constexpr T g=T(688.27327308925089);
  static constexpr T rho=T(0.73279057766151967);
  static constexpr T k_mix=T(0.26720942233848033);
  static constexpr T k_v=T(0.067320911563600025);
  static constexpr T a00=T(0.32580188303881075);
  static constexpr T a01=T(0.21048389996369782);
  static constexpr T a10=T(-0.21048389996369773);
  static constexpr T a11=T(0.95721961123424282);
  static constexpr T b00=T(1.2892979607469235);
  static constexpr T b01=T(0.04278038876575721);
  static constexpr T b10=T(-0.26204696893759677);
  static constexpr T b11=T(0.33881816158869904);
};
template<class T> struct RFOBParameters : RFOBParameterValues<T> {};
