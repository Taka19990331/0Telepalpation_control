#line 1 "C:\\0Telepalpation_control\\AK80-Leptrino_exp_sync\\firmware\\AK80_Leptrino_RFOB_control_v2\\rfob_models.h"
#pragma once
#include <stdint.h>
#include "rfob_parameters.h"
#include "stribeck_parameters.h"
#include "lugre_model_metadata.h"
enum class RFOBModel : uint8_t { LEGACY_STRIBECK, LUGRE_V2_Q2 };
volatile RFOBModel selectedRFOBModel=RFOBModel::LUGRE_V2_Q2;
inline const char* rfobEstimatorImplementationId() {
  return selectedRFOBModel==RFOBModel::LEGACY_STRIBECK ? "sha256:871356f87b967d51285dae2c3fc8a74257f83a54cda4418d3d188bd7086b8679" : RFOB_ESTIMATOR_IMPLEMENTATION_ID;
}
inline const char* rfobModelId() {
  return selectedRFOBModel==RFOBModel::LEGACY_STRIBECK ? "legacy_Stribeck_Q1" : "v2_Q2";
}
inline const char* rfobParameterHash() {
  return selectedRFOBModel==RFOBModel::LEGACY_STRIBECK ? LegacyParameters::SHA256 : "9700a1e46f4f42197f04cf513ebe4f2690320ae7a785220573ebbc4039458323";
}
inline const char* rfobModelMetadata() {
  return selectedRFOBModel==RFOBModel::LEGACY_STRIBECK ? LegacyParameters::METADATA : LUGRE_CONTROL_MODEL_METADATA;
}

struct EstimatorOutput { float torque, velocity, friction; bool fault; };
template<class O> EstimatorOutput adaptEstimate(const O& o) { return {o.torque,o.velocity,o.friction,o.fault}; }
