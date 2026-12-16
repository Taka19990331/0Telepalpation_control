#line 1 "C:\\0Telepalpation_control\\AK80-Leptrino_exp_sync\\firmware\\AK80_Leptrino_RFOB_control_v2\\trans_controller.h"
#pragma once

#include <math.h>
#include <stdint.h>

// Hardware independent RFOB transparency controller.
struct TransControllerConfig {
  float initialKr = 0.5f;
  // KR accepts any finite value; torque saturation remains the output bound.
  float torqueLimitNm = 7.5f;
  float slewLimitNmS = 0.0f; // Zero disables slew limiting.
  float rampDurationS = 1.0f;
  float periodS = 0.0005f;
};

struct TransControllerOutput {
  float effectiveKr = 0.0f;
  float unlimitedTorqueNm = 0.0f;
  float limitedTorqueNm = 0.0f;
  bool feedbackEnabled = false;
  bool saturated = false;
  bool slewLimited = false;
  bool fault = false;
};

class TransController {
 public:
  explicit TransController(const TransControllerConfig &config = TransControllerConfig())
      : config_(config) { reset(); }

  void reset() {
    configuredKr_ = config_.initialKr;
    effectiveKr_ = 0.0f;
    rampFromKr_ = 0.0f;
    rampTargetKr_ = config_.initialKr;
    rampElapsedS_ = 0.0f;
    previousTorque_ = 0.0f;
    feedbackEnabled_ = false;
    faulted_ = false;
  }

  bool setGain(float value) {
    if (!isfinite(value)) return false;
    configuredKr_ = value;
    if (feedbackEnabled_) beginRamp(effectiveKr_,configuredKr_);
    return true;
  }

  void setFeedback(bool enabled) {
    const bool nextEnabled=enabled && !faulted_;
    if (nextEnabled && !feedbackEnabled_) {
      feedbackEnabled_=true;
      beginRamp(effectiveKr_,configuredKr_);
    } else if (!nextEnabled) {
      feedbackEnabled_ = false;
      effectiveKr_ = 0.0f;
      previousTorque_ = 0.0f;
      beginRamp(0.0f,configuredKr_);
    }
  }

  void faultStop() {
    faulted_ = true;
    feedbackEnabled_ = false;
    effectiveKr_ = 0.0f;
    previousTorque_ = 0.0f;
    beginRamp(0.0f,configuredKr_);
  }

  float configuredKr() const { return configuredKr_; }
  float effectiveKr() const { return effectiveKr_; }
  bool feedbackEnabled() const { return feedbackEnabled_; }
  bool faulted() const { return faulted_; }

  TransControllerOutput update(float tauExtHatNm) {
    TransControllerOutput out{};
    out.feedbackEnabled = feedbackEnabled_;
    if (!isfinite(tauExtHatNm) || !validConfig()) {
      faultStop(); out.fault = true; return out;
    }
    if (!feedbackEnabled_) return out;

    rampElapsedS_=fminf(config_.rampDurationS,rampElapsedS_+config_.periodS);
    const float fraction=fminf(1.0f,rampElapsedS_/config_.rampDurationS);
    effectiveKr_=rampFromKr_+(rampTargetKr_-rampFromKr_)*fraction;
    out.effectiveKr = effectiveKr_;
    out.unlimitedTorqueNm = effectiveKr_ * tauExtHatNm;
    if (!isfinite(out.effectiveKr) || !isfinite(out.unlimitedTorqueNm)) {
      faultStop(); out.fault = true; return out;
    }
    const float saturated = fmaxf(-config_.torqueLimitNm,
                                  fminf(config_.torqueLimitNm, out.unlimitedTorqueNm));
    out.saturated = saturated != out.unlimitedTorqueNm;
    float requested = saturated;
    if (config_.slewLimitNmS > 0.0f) {
      const float step = config_.slewLimitNmS * config_.periodS;
      requested = fmaxf(previousTorque_ - step,
                        fminf(previousTorque_ + step, saturated));
      out.slewLimited = requested != saturated;
    }
    out.limitedTorqueNm = requested;
    previousTorque_ = requested;
    return out;
  }

 private:
  void beginRamp(float from, float to) {
    rampFromKr_=from;
    rampTargetKr_=to;
    rampElapsedS_=0.0f;
  }

  bool validConfig() const {
    return isfinite(config_.initialKr) && isfinite(configuredKr_) &&
        isfinite(config_.torqueLimitNm) && isfinite(config_.slewLimitNmS) &&
        isfinite(config_.rampDurationS) && isfinite(config_.periodS) &&
        config_.torqueLimitNm > 0 && config_.slewLimitNmS >= 0 &&
        config_.rampDurationS > 0 && config_.periodS > 0;
  }
  TransControllerConfig config_;
  float configuredKr_ = 0.5f;
  float effectiveKr_ = 0.0f;
  float rampFromKr_ = 0.0f;
  float rampTargetKr_ = 0.5f;
  float rampElapsedS_ = 0.0f;
  float previousTorque_ = 0.0f;
  bool feedbackEnabled_ = false;
  bool faulted_ = false;
};

// Floor quantizer for MIT's unsigned 12-bit [-32, 32] Nm torque field.
// The chosen code is constrained before conversion so its decoded value itself
// remains within the transparency-controller limit.
inline uint16_t transTorqueCode(float torqueNm, float limitNm = 7.5f) {
  if (!isfinite(torqueNm) || !isfinite(limitNm) || limitNm <= 0 || limitNm > 32) return 0;
  const float clamped = fmaxf(-limitNm, fminf(limitNm, torqueNm));
  long code = (long)((clamped + 32.0f) * (4095.0f / 64.0f));
  const long low = (long)ceilf((32.0f - limitNm) * (4095.0f / 64.0f));
  const long high = (long)floorf((32.0f + limitNm) * (4095.0f / 64.0f));
  if (code < low) code = low;
  if (code > high) code = high;
  return (uint16_t)code;
}

inline float transTorqueFromCode(uint16_t code) {
  return (float)code * (64.0f / 4095.0f) - 32.0f;
}
