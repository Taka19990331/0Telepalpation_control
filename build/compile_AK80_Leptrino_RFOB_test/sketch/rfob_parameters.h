#line 1 "C:\\0Telepalpation_control\\AK80-Leptrino_exp_sync\\firmware\\AK80_Leptrino_RFOB_test\\rfob_parameters.h"
#pragma once
// Generated frozen parameter snapshot; do not read live training results.
// Source SHA256: 25559d3b5d889a911903c699a9b3911551075c98c4162840ca7a7e68d8ff7909
#define RFOB_PARAMETER_METADATA \
  "# estimator=lugre-rfob-reference-zoh-v1\n" \
  "# q_order=1\n" \
  "# n_trials=10000\n" \
  "# parameter_dataset=backdrive_20261204_094420_477084\n" \
  "# best_trial=5816\n" \
  "# parameter_sha256=25559d3b5d889a911903c699a9b3911551075c98c4162840ca7a7e68d8ff7909\n"
template<class T> struct RFOBParameterValues {
  static constexpr T J=T(0.0083021223801159616);
  static constexpr T tc=T(0.29906558056691035);
  static constexpr T delta_ts=T(0.99996184663873833);
  static constexpr T vs=T(0.10148323794572002);
  static constexpr T sigma0=T(613.18962541258088);
  static constexpr T sigma1=T(0.99988924189600281);
  static constexpr T sigma2=T(1.0620733094641442e-06);
  static constexpr T delta_q=T(0.0018336813612672977);
  static constexpr T delta_v=T(0.0065580320389136788);
  static constexpr T delta_vhat=T(7.1100364886781389e-07);
  static constexpr T delta_tau=T(0.08022354382868338);
  static constexpr T f_mix=T(3.1179423278000669);
  static constexpr T w0=T(0.074695984258455833);
  static constexpr T f_v=T(20.43788527440374);
  static constexpr T f_q=T(44.825514691578562);
  static constexpr T ts=T(1.2990274272056488);
  static constexpr T dt=T(0.00050000000000000001);
  static constexpr T g=T(281.64701529688909);
  static constexpr T rho=T(0.99025251302872086);
  static constexpr T k_mix=T(0.0097474869712791644);
  static constexpr T k_v=T(0.062189625911173711);
  static constexpr T alpha=T(0.13135739305408831);
};

template<class T> struct RFOBParameters : RFOBParameterValues<T> {};
// float32 coefficient evaluation, precomputed outside the periodic ISR.
template<> struct RFOBParameters<float> : RFOBParameterValues<float> {
  static constexpr float g=281.64703369140625f;
  static constexpr float alpha=0.13135741651058197f;
  static constexpr float rho=0.99025249481201172f;
  static constexpr float k_mix=0.0097474874928593636f;
  static constexpr float k_v=0.062189631164073944f;
};
