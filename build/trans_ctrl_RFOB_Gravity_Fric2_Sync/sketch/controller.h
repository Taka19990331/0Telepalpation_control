#line 1 "C:\\0Telepalpation_control\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\controller.h"

#pragma once

#include <math.h>
#include <stdint.h>

// All adjustable controller, model, and link communication settings live here.
namespace ControlConfig {
struct ModeGains { float kr1, kr2, kf1, kf2; };
constexpr ModeGains GRAVITY_ONLY = {0.0f, 0.0f, 0.0f, 0.0f};
constexpr ModeGains GRAVITY_FF = {0.0f, 0.0f, 1.0f, 1.0f};
constexpr ModeGains FULL_CONTROL = {0.7f, 1.0f, 0.1f, 1.0f};
constexpr bool INITIAL_ENABLED = false;
constexpr float INITIAL_K_R1 = FULL_CONTROL.kr1;
constexpr float INITIAL_K_R2 = FULL_CONTROL.kr2;
constexpr float INITIAL_K_F1 = FULL_CONTROL.kf1;
constexpr float INITIAL_K_F2 = 1.0f;
constexpr float KG1 = 1.0f;
constexpr float KG2 = 1.0f;
constexpr float Q_HZ = 600.0f;
constexpr float J = 0.0116806f;
constexpr float OMEGA_0 = 0.8f;
constexpr float G1 = 2.6215f;
constexpr float G2 = 0.0542f * 7.0f;
constexpr float M1E = -0.825322046f;
constexpr float M2E = -2.424051670f;
constexpr float q1E = -0.304722562f;
constexpr float q2E = 0.735973234f;
constexpr float theta_off = 0.075099897f;
constexpr uint32_t GRAVITY_RAMP_MS = 1000;
constexpr float TORQUE_LIMIT = 5.0f;
constexpr float MAX_ABS_COMMAND_TORQUE_NM = 10.0f;
constexpr float BIAS_STATIONARY_SPEED = 0.05f;

// Jia polling schedule and communication settings.
constexpr uint32_t CONTROL_PERIOD_US = 500;
constexpr uint32_t RX_POLL_PERIOD_US = 100;
constexpr uint8_t RX_BUDGET_PER_POLL = 4;
constexpr uint32_t CAN_BAUD = 1000000;
constexpr uint32_t INITIAL_RX_TIMEOUT_US = 500000;
constexpr uint32_t RX_MAX_AGE_US = 3000;
constexpr uint32_t TX_QUEUE_FAULT_COUNT = 2;
constexpr uint8_t ISR_PRIORITY = 96;
constexpr uint8_t CAN_IRQ_PRIORITY = 128;
constexpr uint32_t SERIAL_BAUD = 115200;
constexpr uint8_t COMMAND_BUFFER_BYTES = 48;
constexpr float US_TO_SECONDS = 1.0e-6f;
constexpr float G = 6.2831853071795864769f * Q_HZ;

// Jia MIT feedback/command ranges.
constexpr float POSITION_MIN = -12.5f, POSITION_MAX = 12.5f;
constexpr float VELOCITY_MIN = -37.5f, VELOCITY_MAX = 37.5f;
constexpr float TORQUE_MIN = -32.0f, TORQUE_MAX = 32.0f;
constexpr float MIT_KP_MAX = 500.0f, MIT_KD_MAX = 5.0f;

struct FrictionParameters {
  float tc, ts, vs, b;
};

struct MotorFrictionParameters {
  FrictionParameters positive;
  FrictionParameters negative;
};

// M1 Stribeck friction model.
// Identified from three Motor ID1 sweep experiments.
//
// Symmetric model for positive and negative rotation.
// tc = 0.16417 Nm
// ts = 0.45324 Nm
// vs = 0.2 rad/s (provisional)
// b  = 0.001727 Nm*s/rad
//
// Effective inertia used during offline identification:
// J_eff = 0.008395 kg*m^2
// This does not modify the controller's DOB/RFOB J above.
constexpr MotorFrictionParameters M1_FRICTION = {
  {0.16417f, 0.45324f, 0.2f, 0.001727f},
  {0.16417f, 0.45324f, 0.2f, 0.001727f}
};

constexpr MotorFrictionParameters M2_FRICTION = {
  {0.459212f, 0.526341f, 0.474762f, 0.00218903f},
  {0.410719f, 0.527041f, 0.473325f, 0.00341074f}
};

constexpr MotorFrictionParameters MOTOR_FRICTION[2] = {
  M1_FRICTION,
  M2_FRICTION
};

static_assert(CONTROL_PERIOD_US == 500 && RX_POLL_PERIOD_US == 100,
              "This controller expects 2 kHz control and 10 kHz RX polling");
static_assert((CONTROL_PERIOD_US % RX_POLL_PERIOD_US) == 0,
              "RX period must divide control period");
static_assert(TORQUE_LIMIT > 0.0f && TORQUE_LIMIT <= TORQUE_MAX,
              "Invalid RFOB torque limit");
}

namespace ControlAlgorithm {

struct Signals {
  float velocity = 0.0f;
  float friction = 0.0f;
  float gravity = 0.0f;
  float input = 0.0f;
  float state = 0.0f;
  float external = 0.0f;
  float torqueR = 0.0f;
  float unsaturated = 0.0f;
  float command = 0.0f;
  bool saturated = false;
};

struct TorqueComponents {
  float tauR = 0.0f;
  float tauG = 0.0f;
  float tauFriction = 0.0f;
  float tauCommand = 0.0f;
};

inline float stribeckFriction(
    float velocity,
    const ControlConfig::FrictionParameters &p) {

  if (!isfinite(velocity)) return NAN;
  if (velocity == 0.0f) return 0.0f;

  const float ratio = velocity / p.vs;
  const float magnitude =
      p.tc + (p.ts - p.tc) * expf(-ratio * ratio);

  return (velocity > 0.0f ? magnitude : -magnitude)
         + p.b * velocity;
}

inline float tanhFriction(uint8_t motorIndex, float omega) {
  const ControlConfig::MotorFrictionParameters &model =
      ControlConfig::MOTOR_FRICTION[motorIndex];

  const ControlConfig::FrictionParameters &p =
      omega > 0.0f ? model.positive : model.negative;

  return p.tc * tanhf(omega / ControlConfig::OMEGA_0)
         + p.b * omega;
}

inline bool gravityModel(
    float m1Raw,
    float m2Raw,
    float &tauM1,
    float &tauM2) {

  using namespace ControlConfig;

  const float theta1 = -(m2Raw - M2E) + q1E;
  const float theta2 = (m1Raw - M1E) - q2E - theta_off;

  if (!isfinite(theta1) || !isfinite(theta2))
    return false;

  tauM1 = G2 * cosf(theta2) * KG1;
  tauM2 = -G1 * cosf(theta1) * KG2;

  return isfinite(tauM1) && isfinite(tauM2);
}

inline float gravityRamp(uint32_t elapsedUs) {
  return fminf(
      1.0f,
      float(elapsedUs) /
      float(ControlConfig::GRAVITY_RAMP_MS * 1000UL)
  );
}

inline TorqueComponents calculateCommand(
    bool enabled,
    float torqueR,
    float kf,
    float gravityModelValue,
    float ramp,
    float frictionFeedForward) {

  TorqueComponents out{};

  if (!enabled) return out;

  out.tauR = torqueR;
  out.tauG = gravityModelValue * ramp;
  out.tauFriction = kf * frictionFeedForward;

  out.tauCommand =
      out.tauR + out.tauG + out.tauFriction;

  return out;
}

class Controller {
 public:
  Signals signals;
  float torqueBias = 0.0f;

  Controller()
      : qAlpha(
            1.0f - expf(
                -ControlConfig::G *
                (float(ControlConfig::CONTROL_PERIOD_US) *
                 ControlConfig::US_TO_SECONDS)
            )
        ) {}

  void resetObserver() {
    signals = Signals{};
    initialized = false;
    numericFault = false;
  }

  bool ready() const {
    return initialized && !numericFault;
  }

  bool faulted() const {
    return numericFault;
  }

  void zeroOutput() {
    signals.torqueR = 0.0f;
    signals.unsaturated = 0.0f;
    signals.command = 0.0f;
    signals.saturated = false;
  }

  void trip() {
    numericFault = true;
    zeroOutput();
  }

  // Called only for a newly received feedback frame;
  // raw velocity is unchanged.
  void update(
      uint8_t motorIndex,
      float velocity,
      float motorTorque,
      float gravityModelValue) {

    using namespace ControlConfig;

    if (numericFault) return;

    if (!isfinite(velocity) ||
        !isfinite(motorTorque) ||
        !isfinite(gravityModelValue) ||
        !isfinite(torqueBias) ||
        !finiteState() ||
        motorIndex > 1) {
      trip();
      return;
    }

    updateWithFriction(
        velocity,
        motorTorque,
        gravityModelValue,
        MOTOR_FRICTION[motorIndex]
    );
  }

  float command(bool enabled, float kr) {
    using namespace ControlConfig;

    if (numericFault) {
      zeroOutput();
      return 0.0f;
    }

    if (!isfinite(kr) || !finiteState()) {
      trip();
      return 0.0f;
    }

    if (!enabled || !ready()) {
      zeroOutput();
      return 0.0f;
    }

    signals.torqueR = kr * signals.external;
    signals.unsaturated = signals.torqueR;

    if (!finiteState()) {
      trip();
      return 0.0f;
    }

    signals.command = fmaxf(
        -TORQUE_LIMIT,
        fminf(TORQUE_LIMIT, signals.unsaturated)
    );

    signals.saturated =
        (signals.command != signals.unsaturated);

    if (!isfinite(signals.command)) trip();

    return signals.command;
  }

 private:
  bool initialized = false;
  bool numericFault = false;
  const float qAlpha;

  void updateWithFriction(
      float velocity,
      float motorTorque,
      float gravityModelValue,
      const ControlConfig::MotorFrictionParameters &model) {

    using namespace ControlConfig;

    signals.velocity = velocity;
    signals.gravity = gravityModelValue;

    const FrictionParameters &p =
        velocity > 0.0f
            ? model.positive
            : model.negative;

    signals.friction = stribeckFriction(velocity, p);

    signals.input =
        motorTorque
        - torqueBias
        - signals.friction
        - signals.gravity
        + J * G * signals.velocity;

    if (!initialized) {
      signals.state = J * G * signals.velocity;
      initialized = true;
    } else {
      // Exact zero-order-hold discretization
      // of the original first-order Q filter.
      signals.state +=
          qAlpha * (signals.input - signals.state);
    }

    signals.external =
        J * G * signals.velocity - signals.state;

    if (!finiteState()) trip();
  }

  bool finiteState() const {
    return
        isfinite(qAlpha) &&
        isfinite(torqueBias) &&
        isfinite(signals.velocity) &&
        isfinite(signals.friction) &&
        isfinite(signals.gravity) &&
        isfinite(signals.input) &&
        isfinite(signals.state) &&
        isfinite(signals.external) &&
        isfinite(signals.torqueR) &&
        isfinite(signals.unsaturated) &&
        isfinite(signals.command);
  }
};

}
