#line 1 "C:\\0Telepalpation_control\\AK80-Leptrino_exp_sync\\firmware\\AK80_Leptrino_RFOB_control_v2\\AK80_Leptrino_RFOB_control_v2.ino"
// LuGre-RFOB manual transparency and synchronized acquisition for Teensy 4.1.
#include <Arduino.h>
#include <IntervalTimer.h>
#include <FlexCAN_T4.h>
#include <stdint.h>
#include <math.h>
#include <float.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

struct MotorFrame;
struct MotorFeedback;
enum Phase : uint32_t;
enum RunState : uint32_t;
enum class OperationMode : uint8_t;
#include <stdint.h>
#include <math.h>
#include <float.h>

// Select hardware here: "80A" = CAN1/ID1, "80B" = CAN2/ID2, "60" = CAN3/ID3.
constexpr char MOTOR_SELECT[] = "80B";
#line 23 "C:\\0Telepalpation_control\\AK80-Leptrino_exp_sync\\firmware\\AK80_Leptrino_RFOB_control_v2\\AK80_Leptrino_RFOB_control_v2.ino"
constexpr bool sameText(const char *a, const char *b);
#line 130 "C:\\0Telepalpation_control\\AK80-Leptrino_exp_sync\\firmware\\AK80_Leptrino_RFOB_control_v2\\AK80_Leptrino_RFOB_control_v2.ino"
float calculateChirp(double t, double amplitude);
#line 139 "C:\\0Telepalpation_control\\AK80-Leptrino_exp_sync\\firmware\\AK80_Leptrino_RFOB_control_v2\\AK80_Leptrino_RFOB_control_v2.ino"
Phase phaseAt(uint32_t controlTick);
#line 144 "C:\\0Telepalpation_control\\AK80-Leptrino_exp_sync\\firmware\\AK80_Leptrino_RFOB_control_v2\\AK80_Leptrino_RFOB_control_v2.ino"
float pdTorque(float targetDeg, float positionDeg, float speedRadS);
#line 166 "C:\\0Telepalpation_control\\AK80-Leptrino_exp_sync\\firmware\\AK80_Leptrino_RFOB_control_v2\\AK80_Leptrino_RFOB_control_v2.ino"
constexpr uint32_t encode(float x, float low, float high, unsigned bits);
#line 169 "C:\\0Telepalpation_control\\AK80-Leptrino_exp_sync\\firmware\\AK80_Leptrino_RFOB_control_v2\\AK80_Leptrino_RFOB_control_v2.ino"
constexpr float decode(uint32_t x, float low, float high, unsigned bits);
#line 176 "C:\\0Telepalpation_control\\AK80-Leptrino_exp_sync\\firmware\\AK80_Leptrino_RFOB_control_v2\\AK80_Leptrino_RFOB_control_v2.ino"
double unwrapPosition(double wrappedPositionRad);
#line 190 "C:\\0Telepalpation_control\\AK80-Leptrino_exp_sync\\firmware\\AK80_Leptrino_RFOB_control_v2\\AK80_Leptrino_RFOB_control_v2.ino"
constexpr MotorFrame packRawCommand(uint32_t p, uint32_t v, uint32_t t);
#line 214 "C:\\0Telepalpation_control\\AK80-Leptrino_exp_sync\\firmware\\AK80_Leptrino_RFOB_control_v2\\AK80_Leptrino_RFOB_control_v2.ino"
constexpr bool isTargetFeedback(const MotorFrame &f);
#line 219 "C:\\0Telepalpation_control\\AK80-Leptrino_exp_sync\\firmware\\AK80_Leptrino_RFOB_control_v2\\AK80_Leptrino_RFOB_control_v2.ino"
constexpr int32_t signed16(uint32_t x);
#line 220 "C:\\0Telepalpation_control\\AK80-Leptrino_exp_sync\\firmware\\AK80_Leptrino_RFOB_control_v2\\AK80_Leptrino_RFOB_control_v2.ino"
constexpr MotorFeedback decodeMotorFeedback(const MotorFrame &f);
#line 270 "C:\\0Telepalpation_control\\AK80-Leptrino_exp_sync\\firmware\\AK80_Leptrino_RFOB_control_v2\\AK80_Leptrino_RFOB_control_v2.ino"
bool controlSessionActive();
#line 334 "C:\\0Telepalpation_control\\AK80-Leptrino_exp_sync\\firmware\\AK80_Leptrino_RFOB_control_v2\\AK80_Leptrino_RFOB_control_v2.ino"
bool controlling();
#line 370 "C:\\0Telepalpation_control\\AK80-Leptrino_exp_sync\\firmware\\AK80_Leptrino_RFOB_control_v2\\AK80_Leptrino_RFOB_control_v2.ino"
void processReceivedFrame(const CAN_message_t &m);
#line 392 "C:\\0Telepalpation_control\\AK80-Leptrino_exp_sync\\firmware\\AK80_Leptrino_RFOB_control_v2\\AK80_Leptrino_RFOB_control_v2.ino"
void receivePollISR();
#line 408 "C:\\0Telepalpation_control\\AK80-Leptrino_exp_sync\\firmware\\AK80_Leptrino_RFOB_control_v2\\AK80_Leptrino_RFOB_control_v2.ino"
void communicationISR();
#line 457 "C:\\0Telepalpation_control\\AK80-Leptrino_exp_sync\\firmware\\AK80_Leptrino_RFOB_control_v2\\AK80_Leptrino_RFOB_control_v2.ino"
void simulateFeedback(uint32_t now, uint32_t index);
#line 464 "C:\\0Telepalpation_control\\AK80-Leptrino_exp_sync\\firmware\\AK80_Leptrino_RFOB_control_v2\\AK80_Leptrino_RFOB_control_v2.ino"
void stopBeforeSample(uint32_t reason,uint32_t entry);
#line 664 "C:\\0Telepalpation_control\\AK80-Leptrino_exp_sync\\firmware\\AK80_Leptrino_RFOB_control_v2\\AK80_Leptrino_RFOB_control_v2.ino"
void startRun();
#line 684 "C:\\0Telepalpation_control\\AK80-Leptrino_exp_sync\\firmware\\AK80_Leptrino_RFOB_control_v2\\AK80_Leptrino_RFOB_control_v2.ino"
void reportStoppedRun();
#line 779 "C:\\0Telepalpation_control\\AK80-Leptrino_exp_sync\\firmware\\AK80_Leptrino_RFOB_control_v2\\AK80_Leptrino_RFOB_control_v2.ino"
bool setupCAN();
#line 785 "C:\\0Telepalpation_control\\AK80-Leptrino_exp_sync\\firmware\\AK80_Leptrino_RFOB_control_v2\\AK80_Leptrino_RFOB_control_v2.ino"
void serviceCanErrors();
#line 795 "C:\\0Telepalpation_control\\AK80-Leptrino_exp_sync\\firmware\\AK80_Leptrino_RFOB_control_v2\\AK80_Leptrino_RFOB_control_v2.ino"
void reportCommunicationState();
#line 817 "C:\\0Telepalpation_control\\AK80-Leptrino_exp_sync\\firmware\\AK80_Leptrino_RFOB_control_v2\\AK80_Leptrino_RFOB_control_v2.ino"
void serviceIdleCommunication();
#line 857 "C:\\0Telepalpation_control\\AK80-Leptrino_exp_sync\\firmware\\AK80_Leptrino_RFOB_control_v2\\AK80_Leptrino_RFOB_control_v2.ino"
void setup();
#line 877 "C:\\0Telepalpation_control\\AK80-Leptrino_exp_sync\\firmware\\AK80_Leptrino_RFOB_control_v2\\AK80_Leptrino_RFOB_control_v2.ino"
const char * modeName(OperationMode mode);
#line 880 "C:\\0Telepalpation_control\\AK80-Leptrino_exp_sync\\firmware\\AK80_Leptrino_RFOB_control_v2\\AK80_Leptrino_RFOB_control_v2.ino"
const char * runStateName(RunState state);
#line 886 "C:\\0Telepalpation_control\\AK80-Leptrino_exp_sync\\firmware\\AK80_Leptrino_RFOB_control_v2\\AK80_Leptrino_RFOB_control_v2.ino"
bool beginControlSession(OperationMode mode);
#line 919 "C:\\0Telepalpation_control\\AK80-Leptrino_exp_sync\\firmware\\AK80_Leptrino_RFOB_control_v2\\AK80_Leptrino_RFOB_control_v2.ino"
bool parseKrArgument(const String &command, const char *prefix, float &value);
#line 930 "C:\\0Telepalpation_control\\AK80-Leptrino_exp_sync\\firmware\\AK80_Leptrino_RFOB_control_v2\\AK80_Leptrino_RFOB_control_v2.ino"
void handleCommand(String command);
#line 1106 "C:\\0Telepalpation_control\\AK80-Leptrino_exp_sync\\firmware\\AK80_Leptrino_RFOB_control_v2\\AK80_Leptrino_RFOB_control_v2.ino"
void loop();
#line 23 "C:\\0Telepalpation_control\\AK80-Leptrino_exp_sync\\firmware\\AK80_Leptrino_RFOB_control_v2\\AK80_Leptrino_RFOB_control_v2.ino"
constexpr bool sameText(const char *a, const char *b) {
  return *a == *b && (*a == '\0' || sameText(a+1,b+1));
}
constexpr bool IS_80A = sameText(MOTOR_SELECT,"80A");
constexpr bool IS_80B = sameText(MOTOR_SELECT,"80B");
constexpr bool IS_60 = sameText(MOTOR_SELECT,"60");
static_assert(IS_80A || IS_80B || IS_60, "MOTOR_SELECT must be 80A, 80B or 60");
constexpr uint32_t CAN_PORT_NUMBER = IS_60 ? 3 : (IS_80A ? 1 : 2);
constexpr uint32_t MOTOR_ID = IS_60 ? 3 : (IS_80A ? 1 : 2);
constexpr uint32_t MOTOR_PROTOCOL = IS_60 ? 1 : 0; // 0=AK80 standard, 1=AK60 extended.
constexpr uint32_t CAN_BITRATE = 1000000;
constexpr uint32_t RX_POLL_PERIOD_US = 100;
constexpr uint8_t RX_BUDGET_PER_POLL = 4;
constexpr uint32_t TX_QUEUE_FAULT_COUNT = 2;
constexpr uint8_t CAN_IRQ_PRIORITY = 128;

// Experiment conditions: edit these values together with the hold times.
constexpr double SAMPLING_FREQUENCY_HZ = 2000.0;
constexpr double SWEEP_DURATION_S = 20.0;
constexpr double START_FREQUENCY_HZ = 0.5;
constexpr double END_FREQUENCY_HZ = 100.0;
constexpr double TRIAL_AMPLITUDES_NM[] = {0.3, 0.5, 0.7, 1.0, 3.0, 5.0};
constexpr uint32_t REPETITIONS_PER_AMPLITUDE = 3;
constexpr double PRE_HOLD_DURATION_S = 1.0;
constexpr double POST_HOLD_DURATION_S = 1.0;
// One automatic run contains all six amplitudes, three trials each.
constexpr uint32_t AMPLITUDE_COUNT = sizeof(TRIAL_AMPLITUDES_NM) / sizeof(TRIAL_AMPLITUDES_NM[0]);
constexpr uint32_t CYCLE_COUNT = AMPLITUDE_COUNT * REPETITIONS_PER_AMPLITUDE;
constexpr uint32_t EXPERIMENT_CHIRP_COUNT = CYCLE_COUNT;

// P: virtual spring about the average position measured during zero-torque startup.
// 0.00278 Nm/deg gives about 1 Nm at 360 deg; this trial uses three times that.
// 0.00834 Nm/deg gives 3.0024 Nm at 360 deg, 1.5012 Nm at 180 deg,
// and about 0.478 Nm/rad. Do not mix deg and rad.
// About +/- one turn is intended; this gain does NOT enforce a rotation range.
constexpr float KP_PD = 0.0f; // MIT torque mode: no position feedback.
// D: virtual damper opposing measured rotation; fixed target => target velocity 0.
// 0.1 Nm/(rad/s): 0.1 Nm at 1 rad/s, 1 Nm at 10 rad/s,
// about 0.628 Nm at one revolution/s. Initial tuning value only:
// neither optimal tuning nor stability on the real machine is guaranteed.
constexpr float KD_PD = 0.0f; // MIT torque mode: no velocity feedback.
constexpr float TORQUE_LIMIT_NM = 7.5f; // Shared MIT torque clamp for this controller.

// AK80 profiles retain the requested legacy AK80-8 KV60 ranges;
// AK60 uses the existing AK80_timer_test / Mode1_Motor3 profile.
// Ranges match manual v1.0.18 p.63 and Jia motor1ak80. Boundary behavior
// and the motor-side timeout remain unverified on the physical motor.
// Never mix this +/-37.5 rad/s profile with the +/-45 rad/s implementation.
constexpr float POSITION_MIN_RAD = IS_60 ? -12.56f : -12.5f, POSITION_MAX_RAD = -POSITION_MIN_RAD;
constexpr float VELOCITY_MAX_RAD_S = IS_60 ? 60.0f : 37.5f;
constexpr float MIT_TORQUE_MAX_NM = IS_60 ? 12.0f : 32.0f; // Encoding range, NOT experiment limit.
constexpr float POSITION_WRAP_RANGE_RAD = IS_60
    ? (65536.0f * 0.1f * (3.14159265358979323846f / 180.0f))
    : (POSITION_MAX_RAD - POSITION_MIN_RAD);
// AK60 conversions copied from AK80_timer_test and integrated Mode1_Motor3.
// Nominal estimate only, NOT an external torque sensor measurement.
constexpr float AK60_POLE_PAIRS = 14.0f, AK60_GEAR_RATIO = 6.0f;
constexpr float AK60_KT_NM_PER_A = 0.5994f;
#ifndef CHIRP_NO_MOTOR
#define CHIRP_NO_MOTOR 0
#endif
constexpr bool NO_MOTOR_TEST = CHIRP_NO_MOTOR != 0;
// Documentary evidence, not a claim of physical-machine validation.
constexpr bool MOTOR_PROFILE_DOCUMENTED = true; // Manual/project evidence, not physical-machine validation.
// Record actual motor-side timeout after verification; 0 means UNKNOWN, not disabled.
constexpr uint32_t VERIFIED_MOTOR_TIMEOUT_MS = 0;

// Each PRE_HOLD_DURATION_S interval is a ZERO TORQUE position-average interval,
// with PD disabled. No return-to-zero or settling requirement. Never reset origin.
constexpr uint32_t MIN_REFERENCE_SAMPLES = 2;
constexpr uint8_t ISR_PRIORITY = 96;
constexpr uint32_t FEEDBACK_TIMEOUT_US = 20000, START_TIMEOUT_US = 500000;
constexpr uint32_t STOP_TIMEOUT_US = 100000;
constexpr uint32_t COMMAND_IDLE_TIMEOUT_US = 150000;

static_assert(SAMPLING_FREQUENCY_HZ > 0 && SAMPLING_FREQUENCY_HZ <= 1000000, "Invalid fs");
constexpr double SAMPLING_PERIOD_S = 1.0 / SAMPLING_FREQUENCY_HZ;
constexpr double TIMER_PERIOD_US = 1000000.0 / SAMPLING_FREQUENCY_HZ;
constexpr uint32_t PERIOD_US = static_cast<uint32_t>(TIMER_PERIOD_US);
static_assert(PERIOD_US == 500, "RFOB requires a 500 us update period");
static_assert(KP_PD == 0 && KD_PD == 0, "Estimation-only zero-torque experiment");
static_assert(PERIOD_US == TIMER_PERIOD_US && PERIOD_US > 0, "Period must be integer us");
constexpr double SWEEP_STEPS = SWEEP_DURATION_S * SAMPLING_FREQUENCY_HZ;
constexpr double PRE_STEPS_VALUE = PRE_HOLD_DURATION_S * SAMPLING_FREQUENCY_HZ;
constexpr double POST_STEPS_VALUE = POST_HOLD_DURATION_S * SAMPLING_FREQUENCY_HZ;
static_assert(SWEEP_STEPS >= 1 && SWEEP_STEPS < UINT32_MAX &&
              PRE_STEPS_VALUE >= 0 && PRE_STEPS_VALUE < UINT32_MAX &&
              POST_STEPS_VALUE >= 0 && POST_STEPS_VALUE < UINT32_MAX, "Invalid duration");
constexpr uint32_t STEPS = static_cast<uint32_t>(SWEEP_STEPS);
constexpr uint32_t PRE_STEPS = static_cast<uint32_t>(PRE_STEPS_VALUE);
constexpr uint32_t POST_STEPS = static_cast<uint32_t>(POST_STEPS_VALUE);
static_assert(STEPS == SWEEP_STEPS && PRE_STEPS == PRE_STEPS_VALUE &&
              POST_STEPS == POST_STEPS_VALUE, "Durations must contain integer steps");
constexpr uint64_t CYCLE_STEPS_64 = uint64_t(PRE_STEPS) + STEPS + POST_STEPS;
constexpr uint64_t TOTAL_STEPS_64 = CYCLE_STEPS_64 * CYCLE_COUNT;

constexpr uint32_t DURATION_US = STEPS * PERIOD_US;
constexpr uint32_t MAX_CONTROL_GAP_US = 4 * PERIOD_US;
static_assert(0 < START_FREQUENCY_HZ && START_FREQUENCY_HZ < END_FREQUENCY_HZ &&
              END_FREQUENCY_HZ < SAMPLING_FREQUENCY_HZ / 2, "Invalid sweep frequencies");
static_assert(TRIAL_AMPLITUDES_NM[0] > 0 && TRIAL_AMPLITUDES_NM[5] <= TORQUE_LIMIT_NM,
              "Invalid trial amplitude or torque limit");
static_assert(TORQUE_LIMIT_NM > 0 && TORQUE_LIMIT_NM <= MIT_TORQUE_MAX_NM, "Invalid torque limit");
static_assert(KP_PD >= 0 && KP_PD <= FLT_MAX && KD_PD >= 0 && KD_PD <= FLT_MAX, "Invalid PD gains");
const double CHIRP_K = log(END_FREQUENCY_HZ / START_FREQUENCY_HZ) / SWEEP_DURATION_S;

// Same amplitude and phase equations as the original calculateChirp().
inline float calculateChirp(double t, double amplitude) {
  if (t < 0 || t >= SWEEP_DURATION_S) return 0;
  const double growth = expm1(CHIRP_K * t);
  const double phase = 6.2831853071795864769 * START_FREQUENCY_HZ * growth / CHIRP_K;
  return amplitude * sin(phase);
}

enum Phase : uint32_t { PRE_HOLD=0, SWEEP=1, POST_HOLD=2 };
enum RunState : uint32_t { IDLE, WAIT_FEEDBACK, AVERAGING, RUNNING, STOPPING, STOPPED };
inline Phase phaseAt(uint32_t controlTick) {
  const uint32_t withinCycle = controlTick % (PRE_STEPS + STEPS + POST_STEPS);
  return withinCycle < PRE_STEPS ? PRE_HOLD :
         withinCycle < PRE_STEPS + STEPS ? SWEEP : POST_HOLD;
}
inline float pdTorque(float targetDeg, float positionDeg, float speedRadS) {
  return KP_PD * (targetDeg - positionDeg) - KD_PD * speedRadS;
}
enum Status : uint32_t {
 COMPLETE=0, USER_ABORT=1, TX_FAILED=2, FEEDBACK_LOST=3, MOTOR_ERROR=4,
 POSITION_INVALID=5, TORQUE_LIMIT=6, CONTROL_DEADLINE=7, CAN_ERROR=8,
 START_TIMEOUT=9, STOP_FAILED=10, REFERENCE_INVALID=11, NONFINITE_CONTROL=12
};


// Hardware-independent protocol helpers; the Arduino adapter only moves bytes.
struct MotorFrame {
  uint32_t id;
  bool extended, remote, overrun;
  uint8_t len;
  uint8_t data[8];
};
struct MotorFeedback {
  bool valid;
  float positionRad, speedRadS, torqueEstimateNm;
  uint32_t error, raw;
};
inline constexpr uint32_t encode(float x, float low, float high, unsigned bits) {
  return uint32_t((fmaxf(low, fminf(high, x)) - low) * ((1u << bits) - 1) / (high-low));
}
inline constexpr float decode(uint32_t x, float low, float high, unsigned bits) {
  return x * (high-low) / ((1u << bits) - 1) + low;
}
double previousWrappedPositionRad = 0.0;
double unwrappedPositionRad = 0.0;
double positionUnwrapOffsetRad = 0.0;
bool positionUnwrapInitialized = false;
inline double unwrapPosition(double wrappedPositionRad) {
  if (!positionUnwrapInitialized) {
    previousWrappedPositionRad = wrappedPositionRad;
    unwrappedPositionRad = wrappedPositionRad;
    positionUnwrapInitialized = true;
    return unwrappedPositionRad;
  }
  float delta = wrappedPositionRad - previousWrappedPositionRad;
  if (delta > POSITION_WRAP_RANGE_RAD * 0.5f) delta -= POSITION_WRAP_RANGE_RAD;
  else if (delta < -POSITION_WRAP_RANGE_RAD * 0.5f) delta += POSITION_WRAP_RANGE_RAD;
  unwrappedPositionRad += delta;
  previousWrappedPositionRad = wrappedPositionRad;
  return unwrappedPositionRad;
}
inline constexpr MotorFrame packRawCommand(uint32_t p, uint32_t v, uint32_t t) {
  MotorFrame f = {IS_60 ? ((8u<<8)|MOTOR_ID) : MOTOR_ID, IS_60, false, false, 8, {}};
  if (IS_60) {
    // Extended MIT order: kp(12), kd(12), p(16), v(12), t(12); kp=kd=0.
    f.data[0]=0; f.data[1]=0; f.data[2]=0;
    f.data[3]=p>>8; f.data[4]=p; f.data[5]=v>>4;
    f.data[6]=(v&15)<<4 | (t>>8); f.data[7]=t;
  } else {
    f.data[0]=p>>8; f.data[1]=p; f.data[2]=v>>4;
    f.data[3]=(v&15)<<4; f.data[4]=0; f.data[5]=0;
    f.data[6]=t>>8; f.data[7]=t;
  }
  return f;
}
inline constexpr MotorFrame torqueFrame(float torque, float limit = TORQUE_LIMIT_NM) {
  const uint32_t p=encode(0,POSITION_MIN_RAD,POSITION_MAX_RAD,16);
  const uint32_t v=encode(0,-VELOCITY_MAX_RAD_S,VELOCITY_MAX_RAD_S,12);
  uint32_t t=encode(torque,-MIT_TORQUE_MAX_NM,MIT_TORQUE_MAX_NM,12);
  const uint32_t low=uint32_t(ceil((MIT_TORQUE_MAX_NM-limit)*4095.0/(2*MIT_TORQUE_MAX_NM)));
  const uint32_t high=uint32_t(floor((MIT_TORQUE_MAX_NM+limit)*4095.0/(2*MIT_TORQUE_MAX_NM)));
  if (t<low) t=low;
  if (t>high) t=high;
  return packRawCommand(p,v,t);
}
inline constexpr bool isTargetFeedback(const MotorFrame &f) {
  return !f.remote && f.len==8 && (IS_60 ?
      (f.extended && f.id==((0x29u<<8)|MOTOR_ID)) :
      (!f.extended && (f.id==MOTOR_ID || f.data[0]==MOTOR_ID)));
}
inline constexpr int32_t signed16(uint32_t x) { return x&0x8000 ? int32_t(x)-65536 : int32_t(x); }
inline constexpr MotorFeedback decodeMotorFeedback(const MotorFrame &f) {
  if (!isTargetFeedback(f)) return {};
  MotorFeedback out={true,0,0,0,f.data[7],0};
  if (IS_60) {
    const int32_t p=signed16((uint32_t(f.data[0])<<8)|f.data[1]);
    const int32_t v=signed16((uint32_t(f.data[2])<<8)|f.data[3]);
    out.raw=(uint32_t(f.data[4])<<8)|f.data[5]; // Store uint16 bits, including negative currents.
    out.positionRad=p*0.1f*(3.14159265358979323846f/180.0f);
    out.speedRadS=v*10.0f/AK60_POLE_PAIRS/AK60_GEAR_RATIO*(2.0f*3.14159265358979323846f/60.0f);
    out.torqueEstimateNm=signed16(out.raw)*0.01f*AK60_KT_NM_PER_A;
  } else {
    out.positionRad=decode((uint32_t(f.data[1])<<8)|f.data[2],POSITION_MIN_RAD,POSITION_MAX_RAD,16);
    out.speedRadS=decode((uint32_t(f.data[3])<<4)|(f.data[4]>>4),-VELOCITY_MAX_RAD_S,VELOCITY_MAX_RAD_S,12);
    out.raw=((uint32_t(f.data[4])&15)<<8)|f.data[5];
    out.torqueEstimateNm=decode(out.raw,-MIT_TORQUE_MAX_NM,MIT_TORQUE_MAX_NM,12);
  }
  return out;
}


// Each fresh CAN response is counted once, not repeatedly at the control rate.
struct ReferenceAverage {
  double sumRad = 0;
  uint32_t count = 0, lastSequence = 0;
  float minRad = 0, maxRad = 0;
  constexpr void reset() { sumRad = 0; count = lastSequence = 0; minRad = maxRad = 0; }
  constexpr bool observe(float positionRad, uint32_t sequence) {
    if (sequence == lastSequence || !sequence) return true;
    if (!__builtin_isfinite(positionRad) || count == UINT32_MAX) return false;
    if (!count) minRad = maxRad = positionRad;
    if (positionRad < minRad) minRad = positionRad;
    if (positionRad > maxRad) maxRad = positionRad;
    sumRad += positionRad; ++count; lastSequence = sequence;
    return __builtin_isfinite(sumRad);
  }
  constexpr bool valid() const { return count >= MIN_REFERENCE_SAMPLES && __builtin_isfinite(sumRad); }
  constexpr float meanRad() const { return count ? float(sumRad/count) : 0; }
};

#include <Arduino.h>
#include <IntervalTimer.h>
#include <FlexCAN_T4.h>
// Firmware-only safety settings. GUI cannot raise these bounds.
constexpr float INITIAL_KR=0.5f;
constexpr float CONTROL_TORQUE_LIMIT_NM=7.5f, CONTROL_SLEW_NM_S=0.0f;
constexpr float CONTROL_VELOCITY_LIMIT=0.0f, CONTROL_POSITION_LIMIT=0.0f; // Metadata only; no experiment-specific cutoff.
constexpr uint32_t GAIN_RAMP_MS=1000, KEEPALIVE_TIMEOUT_MS=2000;
constexpr uint32_t MANUAL_LIMIT_MS=0, MANUAL_FEEDBACK_LIMIT_MS=0; // Zero means unlimited.
enum class OperationMode : uint8_t { NONE, ACQUISITION, MANUAL };
volatile OperationMode operationMode=OperationMode::NONE;
inline bool controlSessionActive() { return operationMode!=OperationMode::NONE; }
volatile float acqKr=INITIAL_KR, manualKr=INITIAL_KR;
volatile bool acqFeedback=false, manualFeedback=false;
volatile uint32_t lastKeepaliveUs=0;
float previousControlTorque=0;
bool krConfigured=false, feedbackConfigured=false;
#include "rfob_sd_logger.h"
#include "lugre_rfob.h"
#include "trans_controller.h"
TransController transController;
#include "stribeck_rfob.h"
LuGreRFOB<float> estimator;
StribeckRFOB<float> legacyEstimator;

static uint64_t estimatorTotalUs=0, controlTotalUs=0;
static uint32_t estimatorCalls=0, estimatorMaxUs=0, estimatorFaults=0;
static uint32_t controlCalls=0, controlMaxUs=0, controlOverruns=0;

#if !defined(ARDUINO_TEENSY41)
#error "Select Teensy 4.1"
#endif

constexpr CAN_DEV_TABLE MOTOR_CAN_BUS = IS_60 ? CAN3 : (IS_80A ? CAN1 : CAN2);
FlexCAN_T4<MOTOR_CAN_BUS, RX_SIZE_256, TX_SIZE_16> MotorCan;
struct Feedback {
  float positionRad, speedRadS, torqueEstimateNm;
  uint32_t rxUs, sequence, error, raw;
};
Feedback feedback = {};
volatile uint32_t rxFault = COMPLETE;
volatile RunState runState = IDLE;
volatile uint32_t status=COMPLETE, stopFlags=0;
volatile uint32_t txFailPoint=0;
volatile uint32_t txFailDetail=0;
volatile uint32_t canErrorSource=0, canErrorSnapshot=0;
volatile uint32_t canFaultState=0;
volatile uint32_t canErrorEvents=0, canAckErrorEvents=0;
volatile uint32_t canTxErrorCount=0, canRxErrorCount=0;
volatile uint32_t rxSeenCount=0, rxValidCount=0, rxRejectedCount=0, rxBudgetHits=0;
volatile bool userStopRequested=false, startRequested=false;

volatile bool backdriveAcquisition=false;
volatile uint32_t completedChirps=0;
volatile bool communicationOnline=false, communicationProbing=false;
volatile bool communicationRetryRequested=false, chirpStartReport=false;
volatile uint32_t communicationValidFrames=0;
enum CommunicationFailure : uint32_t {
  COMM_FAILURE_NONE=0, COMM_FAILURE_BUS_OFF=1, COMM_FAILURE_RX_FAULT=2,
  COMM_FAILURE_PROBE_TIMEOUT=3, COMM_FAILURE_PROBE_TX=4,
  COMM_FAILURE_FEEDBACK_TIMEOUT=5, COMM_FAILURE_STANDBY_TX=6,
  COMM_FAILURE_RUN_FINISHED=7
};
volatile uint32_t communicationFailure=COMM_FAILURE_NONE;
bool timerReady=false, canReady=false;
volatile bool restartLocked=false;
uint32_t previousTickUs=0, waitStartedUs=0, stopStartedUs=0;
uint32_t communicationProbeStartedUs=0, nextCommunicationAttemptMs=0;
bool communicationStatusReported=false, lastReportedCommunicationOnline=false;
volatile uint32_t controlTick=0; uint32_t stopStage=0;
ReferenceAverage referenceAverage; uint32_t sweepStartTick=0;
float sessionStartPositionRad=NAN;
float lastTauExtHatNm=0, lastVelocityHatRadS=0, lastFrictionHatNm=0, lastUnlimitedTorqueNm=0;
float lastRequestedTorqueNm=0, lastMitTorqueNm=0;
bool lastTorqueSaturated=false, lastTorqueSlewLimited=false;
bool controlling(){return runState==AVERAGING||runState==RUNNING;}
bool zeroSent=false;
float holdDeg=NAN;
IntervalTimer controlTimer;
uint8_t controlDivider=0;

volatile uint32_t backdriveControlCycles=0;
volatile uint32_t firstSampleTimestampUs=0, lastSampleTimestampUs=0;
volatile bool haveBackdriveSample=false, endRequested=false;

bool sendFrame(const CAN_message_t &frame, bool allowBacklog = false) {
  if (NO_MOTOR_TEST) return false; // No CAN write at all in test mode.
  // Use FlexCAN_T4's queue-backed write path, as in the RFOB controller.
  const int result = MotorCan.write(frame);
  if (result != 1 && result != -1) { if (!txFailDetail) txFailDetail = 1; return false; }
  if (!allowBacklog && MotorCan.getTXQueueCount() >= TX_QUEUE_FAULT_COUNT) {
    if (!txFailDetail) txFailDetail = 2;
    return false;
  }
  return true;
}
bool sendTorque(float torque, float limit = TORQUE_LIMIT_NM, bool allowBacklog = false) {
  const MotorFrame frame=torqueFrame(torque, limit);
  CAN_message_t m = {};
  m.id=frame.id; m.flags.extended=frame.extended; m.len=frame.len;
  memcpy(m.buf,frame.data,8);
  return sendFrame(m, allowBacklog);
}
bool sendSpecial(uint8_t code, bool allowBacklog = false) {
  if (IS_60) return false; // AK60 has no verified AK80 FC/FD commands.
  CAN_message_t m = {}; m.id = MOTOR_ID; m.len = 8;
  for (unsigned i = 0; i < 7; ++i) m.buf[i] = 0xff;
  m.buf[7] = code;
  return sendFrame(m, allowBacklog);
}

void processReceivedFrame(const CAN_message_t &m) {
  ++rxSeenCount;
  const uint32_t now = micros(); // Poll timestamp, not hardware bus timestamp.
  if (m.flags.overrun) { canErrorSource = 1; rxFault = CAN_ERROR; return; }
  MotorFrame frame={m.id,m.flags.extended,m.flags.remote,m.flags.overrun,m.len,{}};
  memcpy(frame.data,m.buf,8);
  const MotorFeedback decoded=decodeMotorFeedback(frame);
  if (!decoded.valid) { ++rxRejectedCount; return; }
  ++rxValidCount;
  Feedback next = {};
  next.positionRad=float(unwrapPosition(decoded.positionRad)-positionUnwrapOffsetRad);
  next.speedRadS=decoded.speedRadS;
  next.torqueEstimateNm=decoded.torqueEstimateNm; next.raw=decoded.raw;
  // Both torque fields are internal estimates, never external sensor readings.
  next.rxUs=now; next.sequence=feedback.sequence+1; next.error=decoded.error;
  if (next.error) rxFault = MOTOR_ERROR;
  feedback = next;
  if (runState == IDLE && communicationProbing && communicationValidFrames < UINT32_MAX)
    ++communicationValidFrames;
  __asm__ volatile("dmb" ::: "memory");
}

void receivePollISR() {
  const bool active = runState == WAIT_FEEDBACK || controlling() ||
      communicationProbing || communicationOnline;
  uint8_t count = 0;
  for (; count < RX_BUDGET_PER_POLL; ++count) {
    CAN_message_t m = {};
    if (!MotorCan.read(m)) break;
    if (active) processReceivedFrame(m); // Drain stale traffic while idle.
    if (rxFault != COMPLETE) break;
  }
  if (count == RX_BUDGET_PER_POLL) ++rxBudgetHits;
}

void controlISR();
void beginStop(uint32_t reason, uint32_t now);
void serviceStop(uint32_t now);
void communicationISR() {
  const uint32_t started = micros();
  const bool measureCycle=backdriveAcquisition && runState!=STOPPED &&
      uint32_t(controlDivider)+1u >= PERIOD_US/RX_POLL_PERIOD_US;
  if (!NO_MOTOR_TEST) receivePollISR();
  if (++controlDivider >= PERIOD_US / RX_POLL_PERIOD_US) {
    controlDivider = 0;
    controlISR();
  }
  const uint32_t elapsed = micros() - started;
  if (measureCycle) {
    controlTotalUs+=elapsed; ++controlCalls;
    if (elapsed>controlMaxUs) controlMaxUs=elapsed;
    if (elapsed>=PERIOD_US) ++controlOverruns;
  }
  if (controlling() && elapsed > RX_POLL_PERIOD_US) {
    const uint32_t now = micros();
    beginStop(CONTROL_DEADLINE, now);
    if (runState == STOPPING) serviceStop(now);
  }
}

void beginStop(uint32_t reason, uint32_t now) {
  if (runState == STOPPING || runState == STOPPED || runState == IDLE) return;
  if (status == COMPLETE) status = reason; // Retain first cause.
  runState = STOPPING; stopStartedUs = now; stopStage = 0;
  if (NO_MOTOR_TEST) { stopFlags = 16; runState = STOPPED; return; }
}
void serviceStop(uint32_t now) {
  if (NO_MOTOR_TEST) { stopFlags = 16; runState = STOPPED; return; }
  if (stopStage == 0 && sendTorque(0, TORQUE_LIMIT_NM, true)) {
    stopFlags |= 1;
    stopStage = 1;
  } else if (stopStage == 1 && MotorCan.getTXQueueCount() == 0) {
    stopFlags |= 2;
    if (IS_60) runState = STOPPED; // Zero torque only; no verified AK60 exit command.
    else if (sendSpecial(0xfd, true)) { stopFlags |= 4; stopStage = 2; }
  } else if (stopStage == 2 && MotorCan.getTXQueueCount() == 0) {
    stopFlags |= 8;
    runState = STOPPED;
  }
  if (runState != STOPPED && now - stopStartedUs >= STOP_TIMEOUT_US) {
    // Keep the original cause, expose failed stop in stopFlags, lock restart.
    if (status == COMPLETE) status = STOP_FAILED;
    restartLocked = true;
    runState = STOPPED;
  }
}

void simulateFeedback(uint32_t now, uint32_t index) {
  const double t = index * SAMPLING_PERIOD_S;
  feedback.positionRad = (5.0 * exp(-2*t) + 0.05 * sin(0.7*t)) * (3.141592653589793 / 180);
  feedback.speedRadS = (-10.0 * exp(-2*t) + 0.035 * cos(0.7*t)) * (3.141592653589793 / 180);
  feedback.torqueEstimateNm = 0; feedback.raw = 0;
  feedback.rxUs = now; feedback.sequence++; feedback.error = 0;
}
void stopBeforeSample(uint32_t reason,uint32_t entry){beginStop(reason,entry);if(runState==STOPPING)serviceStop(entry);}
void controlISR() {
  const uint32_t entry = micros();
  if (runState == IDLE && startRequested && (communicationOnline || NO_MOTOR_TEST)) {
    startRequested = false;
    feedback = {}; rxFault = COMPLETE;
    status = COMPLETE; stopFlags = 0; holdDeg = NAN;
    sweepStartTick = controlTick = 0; referenceAverage.reset();
    zeroSent = false; waitStartedUs = entry; runState = WAIT_FEEDBACK;
    txFailPoint = txFailDetail = 0;
    canErrorSource = canErrorSnapshot = canFaultState = 0;
    canErrorEvents = canAckErrorEvents = canTxErrorCount = canRxErrorCount = 0;
    rxSeenCount = rxValidCount = rxRejectedCount = rxBudgetHits = 0;
    chirpStartReport = !backdriveAcquisition;
  }
  if (runState == STOPPED) return;
  if (runState == IDLE) {
    if (NO_MOTOR_TEST || !canReady) return;
    const uint32_t esr = FLEXCANb_ESR1(MOTOR_CAN_BUS);
    canErrorSnapshot = esr;
    canFaultState = FLEXCAN_ESR_get_fault_code(esr);
    if (canFaultState == CAN_ERROR_BUS_OFF) {
      canErrorSource = 2; communicationFailure = COMM_FAILURE_BUS_OFF;
      communicationOnline = false;
      communicationProbing = false; communicationRetryRequested = true;
      return;
    }
    if (rxFault != COMPLETE) {
      communicationFailure = COMM_FAILURE_RX_FAULT;
      communicationOnline = false;
      communicationProbing = false; communicationRetryRequested = true;
      return;
    }
    if (communicationProbing) {
      // A transient ACK error is diagnostic evidence, not by itself proof that
      // the motor link is down. Require live feedback and a healthy CAN state
      // before declaring the link online; bus-off is handled above.
      if (canFaultState == CAN_ERROR_BUS_OFF) {
        communicationProbing = false;
        communicationRetryRequested = true;
        return;
      }
      if (communicationValidFrames >= 2 && feedback.sequence &&
          entry - feedback.rxUs <= FEEDBACK_TIMEOUT_US &&
          canFaultState == CAN_ERROR_ACTIVE &&
          MotorCan.getTXQueueCount() < TX_QUEUE_FAULT_COUNT) {
        communicationProbing = false;
        communicationOnline = true;
        if (!sendTorque(0)) {
          communicationFailure = COMM_FAILURE_PROBE_TX;
          communicationOnline = false;
          communicationRetryRequested = true;
        }
      } else if (entry - communicationProbeStartedUs >= START_TIMEOUT_US) {
        communicationFailure = COMM_FAILURE_PROBE_TIMEOUT;
        communicationProbing = false;
        communicationRetryRequested = true;
      } else if ((feedback.sequence || IS_60) && !sendTorque(0)) {
        communicationFailure = COMM_FAILURE_PROBE_TX;
        communicationProbing = false;
        communicationRetryRequested = true;
      }
      return;
    }
    if (communicationOnline) {
      // Do not flap offline on a single transient ACK error while valid motor
      // feedback is still arriving. A stale feedback stream or bus-off is the
      // actual loss-of-link signal in standby.
      if (canFaultState == CAN_ERROR_BUS_OFF ||
          !feedback.sequence || entry - feedback.rxUs > FEEDBACK_TIMEOUT_US) {
        communicationFailure = canFaultState == CAN_ERROR_BUS_OFF
            ? COMM_FAILURE_BUS_OFF : COMM_FAILURE_FEEDBACK_TIMEOUT;
        communicationOnline = false;
        communicationRetryRequested = true;
      } else if (!sendTorque(0)) {
        communicationFailure = COMM_FAILURE_STANDBY_TX;
        communicationOnline = false;
        communicationRetryRequested = true;
      }
    }
    return;
  }
  if (controlSessionActive() && runState != STOPPING && runState != STOPPED &&
      ((operationMode==OperationMode::MANUAL &&
        !Serial) ||
       (operationMode==OperationMode::ACQUISITION && entry-lastKeepaliveUs >= KEEPALIVE_TIMEOUT_MS*1000UL))) {
    acqFeedback=false; manualFeedback=false; transController.faultStop();
    stopBeforeSample(CONTROL_DEADLINE,entry); return;
  }
  if (userStopRequested) { userStopRequested = false; stopBeforeSample(USER_ABORT, entry); return; }
  if (runState == STOPPING) { serviceStop(entry); return; }
  if (!NO_MOTOR_TEST) {
    const uint32_t esr = FLEXCANb_ESR1(MOTOR_CAN_BUS);
    canErrorSnapshot = esr;
    canFaultState = FLEXCAN_ESR_get_fault_code(esr);
    if (canFaultState == CAN_ERROR_BUS_OFF) {
      canErrorSource = 2; canErrorSnapshot = esr;
      stopBeforeSample(CAN_ERROR, entry); return;
    }
  }
  if (rxFault != COMPLETE) { stopBeforeSample(rxFault, entry); return; }
  if (runState == STOPPING) { serviceStop(entry); return; }
  if (NO_MOTOR_TEST) {
    simulateFeedback(entry, controlTick);
  }
  if (runState == WAIT_FEEDBACK) {
    if (entry - waitStartedUs >= START_TIMEOUT_US) { beginStop(START_TIMEOUT, entry); return; }
    if (!NO_MOTOR_TEST && !zeroSent) {
      if (!sendTorque(0)) { txFailPoint=3; beginStop(TX_FAILED, entry); }
      else zeroSent = true;
      return;
    }
    if (!feedback.sequence || entry - feedback.rxUs > FEEDBACK_TIMEOUT_US) {
      if (!NO_MOTOR_TEST && !sendTorque(0)) { txFailPoint=4; beginStop(TX_FAILED, entry); }
      return;
    }
    // Capture initial position under zero commanded torque; no homing/PD here.
    previousTickUs = entry;
    controlTick = 0; sweepStartTick = PRE_STEPS;
    sessionStartPositionRad=feedback.positionRad;
    runState = AVERAGING;
  }
  const Feedback fb = feedback; // Same-priority ISR snapshot, never a mixed frame.
  const uint32_t age = entry - fb.rxUs;
  if (age > FEEDBACK_TIMEOUT_US) { stopBeforeSample(FEEDBACK_LOST, entry); return; }
  if (controlTick && entry - previousTickUs > MAX_CONTROL_GAP_US) {
    stopBeforeSample(CONTROL_DEADLINE, entry); return;
  }
  previousTickUs = entry;
  if (!backdriveAcquisition && (!isfinite(fb.positionRad) || !isfinite(fb.speedRadS) || !isfinite(fb.torqueEstimateNm))) {
    stopBeforeSample(NONFINITE_CONTROL, entry); return;
  }
  if (backdriveAcquisition) {

    // Hold the latest complete CAN snapshot and advance on EVERY 2 kHz tick.
    const uint32_t estimateStart=micros();
    const EstimatorOutput estimate=selectedRFOBModel==RFOBModel::LEGACY_STRIBECK
        ? adaptEstimate(legacyEstimator.update(fb.positionRad,fb.speedRadS,fb.torqueEstimateNm))
        : adaptEstimate(estimator.update(fb.positionRad,fb.speedRadS,fb.torqueEstimateNm));
    const uint32_t estimateUs=micros()-estimateStart;
    estimatorTotalUs+=estimateUs; ++estimatorCalls;
    if (estimateUs>estimatorMaxUs) estimatorMaxUs=estimateUs;
    if (estimate.fault) ++estimatorFaults;
    if (estimate.fault) transController.faultStop();
    const bool feedbackEnabled=(operationMode==OperationMode::MANUAL) ? manualFeedback : acqFeedback;
    TransControllerOutput control{};
    if (feedbackEnabled && !estimate.fault) control=transController.update(estimate.torque);
    else if (feedbackEnabled && estimate.fault) control.fault=true;
    const float effectiveKr=control.effectiveKr;
    const float unlimited=control.unlimitedTorqueNm;
    float requested=feedbackEnabled && !estimate.fault && !control.fault ? control.limitedTorqueNm : 0.0f;
    if (!isfinite(requested) || !isfinite(unlimited) || !isfinite(fb.positionRad) || !isfinite(fb.speedRadS) ||
        estimate.fault || control.fault ||
        (operationMode==OperationMode::ACQUISITION &&
         (!BackdriveSDLogger::isRecording() || BackdriveSDLogger::dropped()!=0))) {
      acqFeedback=false; manualFeedback=false; transController.faultStop();
      stopBeforeSample(NONFINITE_CONTROL,entry); return;
    }
    const uint32_t pCode=encode(0,POSITION_MIN_RAD,POSITION_MAX_RAD,16);
    const uint32_t vCode=encode(0,-VELOCITY_MAX_RAD_S,VELOCITY_MAX_RAD_S,12);
    const uint16_t torqueCode=transTorqueCode(requested,CONTROL_TORQUE_LIMIT_NM);
    const MotorFrame outputFrame=packRawCommand(pCode,vCode,torqueCode);
    const float quantized=transTorqueFromCode(torqueCode);
    CAN_message_t canOut={}; canOut.id=outputFrame.id; canOut.flags.extended=outputFrame.extended;
    canOut.len=outputFrame.len; memcpy(canOut.buf,outputFrame.data,8);
    if (!sendFrame(canOut)) { txFailPoint=5; beginStop(TX_FAILED,entry); return; }
    requested=quantized;
    lastTauExtHatNm=estimate.torque; lastVelocityHatRadS=estimate.velocity; lastFrictionHatNm=estimate.friction;
    lastUnlimitedTorqueNm=unlimited; lastRequestedTorqueNm=control.limitedTorqueNm;
    lastMitTorqueNm=quantized; lastTorqueSaturated=control.saturated;
    lastTorqueSlewLimited=control.slewLimited;
    previousControlTorque=requested;
    ++backdriveControlCycles;
    if (!haveBackdriveSample) { firstSampleTimestampUs=entry; haveBackdriveSample=true; }
    lastSampleTimestampUs=entry;
    if (operationMode==OperationMode::ACQUISITION) {
    BackdriveSDLogger::LogSample r{};
    r.timestampUs=entry; r.chirpIndex=0; r.phase=0;
    r.feedbackRxTimestampUs=fb.rxUs; r.feedbackSequence=fb.sequence;
    r.feedbackAgeUs=entry-fb.rxUs; r.feedbackRaw=fb.raw;
    r.positionRad=fb.positionRad; r.speedRadS=fb.speedRadS;
    r.commandNm=requested; r.akTorqueNm=fb.torqueEstimateNm;
    r.tauExtHatNm=estimate.torque; r.velocityHatRadS=estimate.velocity;
    r.tauFrictionHatNm=estimate.friction; r.estimatorExecutionTimeUs=estimateUs;
    r.estimatorFault=estimate.fault?1:0;
    r.effectiveKr=effectiveKr; r.torqueUnlimitedNm=unlimited;
    r.mitEncodedTorqueNm=requested;
    r.rfobFeedbackEnabled=feedbackEnabled; r.torqueSaturated=control.saturated;
    r.torqueSlewLimited=control.slewLimited;
    BackdriveSDLogger::push(r);
    }
    ++controlTick;
    if (estimate.fault) beginStop(NONFINITE_CONTROL,micros());
    if (micros()-entry >= PERIOD_US) beginStop(CONTROL_DEADLINE, micros());
    if (runState == STOPPING) serviceStop(entry);
    return;
  }
  stopBeforeSample(USER_ABORT,entry); // Acquisition-only firmware, no excitation path.
}

void startRun() {
  if (backdriveAcquisition) {
    Serial.println("ERROR,CHIRP_DISABLED_IN_BACKDRIVE_ACQUISITION"); return;
  }
  if (!controlSessionActive() || completedChirps >= EXPERIMENT_CHIRP_COUNT) {
    Serial.println("ERROR,NO_ACTIVE_EXPERIMENT"); return;
  }
  if (!timerReady || restartLocked || runState != IDLE || startRequested) {
    Serial.println("ERROR,NOT_READY"); return;
  }
  if (!NO_MOTOR_TEST && !canReady) {
    Serial.println("ERROR,CAN_INIT");
    return;
  }
  userStopRequested = false;
  startRequested = true;
  if (!NO_MOTOR_TEST && !communicationOnline)
    Serial.println("CHIRP_WAITING_FOR_COMMUNICATION");
}

void reportStoppedRun() {
  if (runState != STOPPED) return;
  // Snapshot CAN diagnostics before the idle reconnect path resets counters.
  const uint32_t finalStatus=status, finalStopFlags=stopFlags;
  const uint32_t finalCycles=backdriveControlCycles;
  const uint32_t finalFirst=firstSampleTimestampUs, finalLast=lastSampleTimestampUs;
  const uint32_t finalCanErrors=canErrorEvents, finalAckErrors=canAckErrorEvents;
  const uint32_t finalTxErrors=canTxErrorCount, finalRxErrors=canRxErrorCount;
  const bool acquisitionMode=operationMode==OperationMode::ACQUISITION;
  const bool manualSession=operationMode==OperationMode::MANUAL;
  const bool requestedNormalEnd=acquisitionMode && endRequested && finalStatus==USER_ABORT &&
      !restartLocked && (finalStopFlags & (1|2|4|8)) == (1|2|4|8);
  const bool sdSaved=acquisitionMode &&
      BackdriveSDLogger::stop(requestedNormalEnd?COMPLETE:finalStatus,micros());
  const uint32_t finalGenerated=acquisitionMode?BackdriveSDLogger::attempted():0;
  const uint32_t finalRecorded=acquisitionMode?BackdriveSDLogger::recorded():0;
  const uint32_t finalDropped=acquisitionMode?BackdriveSDLogger::dropped():0;
  const bool normalEnd=requestedNormalEnd && sdSaved && finalGenerated==finalRecorded && finalDropped==0;
  Serial.print("RFOB_TIMING,ESTIMATOR_CALLS,"); Serial.print(estimatorCalls);
  Serial.print(",ESTIMATOR_MEAN_US,"); Serial.print(estimatorCalls?double(estimatorTotalUs)/estimatorCalls:0,6);
  Serial.print(",ESTIMATOR_MAX_US,"); Serial.print(estimatorMaxUs);
  Serial.print(",CONTROL_CALLS,"); Serial.print(controlCalls);
  Serial.print(",CONTROL_MEAN_US,"); Serial.print(controlCalls?double(controlTotalUs)/controlCalls:0,6);
  Serial.print(",CONTROL_MAX_US,"); Serial.print(controlMaxUs);
  Serial.print(",PERIOD_OVERRUNS,"); Serial.print(controlOverruns);
  Serial.print(",ESTIMATOR_FAULTS,"); Serial.println(estimatorFaults);
  Serial.print("CHIRP_RESULT,Status,");
  Serial.print(status);
  Serial.print(",StopFlags,");
  Serial.println(stopFlags);
  Serial.print("TX_FAIL_POINT,");
  Serial.println(txFailPoint);
  Serial.print("TX_FAIL_DETAIL,");
  Serial.println(txFailDetail);
  Serial.print("CAN_ERROR_SOURCE,");
  Serial.print(canErrorSource);
  Serial.print(",ESR1,");
  Serial.print(canErrorSnapshot, HEX);
  Serial.print(",CAN_FAULT_STATE,"); Serial.println(canFaultState);
  Serial.print("CAN_ERROR_EVENTS,"); Serial.print(canErrorEvents);
  Serial.print(",ACK_ERROR_EVENTS,"); Serial.print(canAckErrorEvents);
  Serial.print(",TX_ERROR_COUNT,"); Serial.print(canTxErrorCount);
  Serial.print(",RX_ERROR_COUNT,"); Serial.println(canRxErrorCount);
  Serial.print("RX_SEEN,"); Serial.print(rxSeenCount);
  Serial.print(",RX_VALID,"); Serial.print(rxValidCount);
  Serial.print(",RX_REJECTED,"); Serial.print(rxRejectedCount);
  Serial.print(",RX_BUDGET_HITS,"); Serial.println(rxBudgetHits);
  if (restartLocked) Serial.println("STOP_UNCONFIRMED; POWER_OFF_AND_CHECK_BUS");
  if (IS_60 && !NO_MOTOR_TEST)
    Serial.println("AK60_STOP_IS_ZERO_TORQUE_KEEPALIVE_NOT_MODE_EXIT");
  if (acquisitionMode) {
    Serial.print("ACQUISITION_RESULT,"); Serial.print(normalEnd ? "NORMAL" : (endRequested ? "FAULT" : "ABORT"));
    Serial.print(",STATUS,"); Serial.print(normalEnd?COMPLETE:finalStatus); Serial.print(",STOP_FLAGS,"); Serial.print(finalStopFlags);
    Serial.print(",CONTROL_CYCLES,"); Serial.print(finalCycles); Serial.print(",GENERATED,"); Serial.print(finalGenerated);
    Serial.print(",RECORDED,"); Serial.print(finalRecorded); Serial.print(",DROPPED,"); Serial.print(finalDropped);
    Serial.print(",SD_OK,"); Serial.print(sdSaved?1:0);
    Serial.print(",SD_FILE,"); Serial.print(BackdriveSDLogger::finalFilenameSaved());
    Serial.print(",FIRST_US,"); Serial.print(finalFirst); Serial.print(",LAST_US,"); Serial.print(finalLast);
    Serial.print(",CAN_ERRORS,"); Serial.print(finalCanErrors); Serial.print(",ACK_ERRORS,"); Serial.print(finalAckErrors);
    Serial.print(",TX_ERRORS,"); Serial.print(finalTxErrors); Serial.print(",RX_ERRORS,"); Serial.print(finalRxErrors);
    Serial.print(",FINAL_KR,"); Serial.print(acqKr,9);
    Serial.print(",FINAL_FEEDBACK,0,FINAL_MODE,ACQUISITION"); Serial.println();
    backdriveAcquisition=false;
    
    acqFeedback=false; acqKr=INITIAL_KR; manualFeedback=false; manualKr=INITIAL_KR;
    transController.reset(); krConfigured=feedbackConfigured=false;
    endRequested=false; operationMode=OperationMode::NONE;
  } else if (manualSession) {
    manualFeedback=false; transController.setFeedback(false); transController.reset();
    operationMode=OperationMode::NONE; backdriveAcquisition=false; 
    Serial.print("MANUAL_STOPPED,STATUS,"); Serial.print(finalStatus);
    Serial.print(",STOP_FLAGS,"); Serial.println(finalStopFlags);
    Serial.println(restartLocked?"STOP_UNCONFIRMED; POWER_OFF_AND_CHECK_BUS":"STOP_CONFIRMED");
  } else if (controlSessionActive() && status == COMPLETE) {
    completedChirps=CYCLE_COUNT;
    Serial.print("CHIRP_DONE,"); Serial.print(completedChirps); Serial.print('/');
    Serial.println(EXPERIMENT_CHIRP_COUNT);
    if (completedChirps >= EXPERIMENT_CHIRP_COUNT) {
      
      Serial.println("EXPERIMENT_DONE");
    }
  } else if (controlSessionActive()) {
    
    Serial.print("EXPERIMENT_ERROR,"); Serial.println(status);
  }
  if (!NO_MOTOR_TEST && !IS_60) {
    communicationFailure = COMM_FAILURE_RUN_FINISHED;
    communicationOnline = false;
    communicationProbing = false;
    communicationRetryRequested = !restartLocked;
    nextCommunicationAttemptMs = millis() + 100;
  }
  runState = IDLE;
}

bool setupCAN() {
  MotorCan.begin();
  MotorCan.setBaudRate(CAN_BITRATE);
  NVIC_SET_PRIORITY(IS_60 ? IRQ_CAN3 : (IS_80A ? IRQ_CAN1 : IRQ_CAN2), CAN_IRQ_PRIORITY);
  return true;
}
void serviceCanErrors() {
  for (uint8_t n = 0; n < 4; ++n) {
    CAN_error_t snapshot{};
    if (!MotorCan.error(snapshot, false)) break;
    ++canErrorEvents;
    if (snapshot.ACK_ERR) ++canAckErrorEvents;
    if (snapshot.TX_ERR_COUNTER > canTxErrorCount) canTxErrorCount = snapshot.TX_ERR_COUNTER;
    if (snapshot.RX_ERR_COUNTER > canRxErrorCount) canRxErrorCount = snapshot.RX_ERR_COUNTER;
  }
}
void reportCommunicationState() {
  if (NO_MOTOR_TEST) return;
  const bool online = communicationOnline;
  if (!communicationStatusReported || online != lastReportedCommunicationOnline) {
    Serial.println(online ? "communication online" : "communication offline");
    if (!online && communicationStatusReported && lastReportedCommunicationOnline) {
      const uint32_t reason = communicationFailure;
      const uint32_t ageUs = feedback.sequence ? micros() - feedback.rxUs : UINT32_MAX;
      Serial.print("COMM_OFFLINE_DIAG,REASON,"); Serial.print(reason);
      Serial.print(",ESR1,"); Serial.print(FLEXCANb_ESR1(MOTOR_CAN_BUS), HEX);
      Serial.print(",ECR,"); Serial.print(FLEXCANb_ECR(MOTOR_CAN_BUS), HEX);
      Serial.print(",CAN_FAULT_STATE,"); Serial.print(canFaultState);
      Serial.print(",RX_FAULT,"); Serial.print(rxFault);
      Serial.print(",RX_SEQUENCE,"); Serial.print(feedback.sequence);
      Serial.print(",RX_AGE_US,"); Serial.print(ageUs);
      Serial.print(",ACK_ERRORS,"); Serial.print(canAckErrorEvents);
      Serial.print(",TX_QUEUE,"); Serial.println(MotorCan.getTXQueueCount());
    }
    lastReportedCommunicationOnline = online;
    communicationStatusReported = true;
  }
}
void serviceIdleCommunication() {
  if (NO_MOTOR_TEST || runState != IDLE || communicationOnline ||
      communicationProbing || restartLocked || !canReady) return;
  if (communicationRetryRequested) {
    communicationRetryRequested = false;
    nextCommunicationAttemptMs = millis() + 100;
  }
  if (int32_t(millis() - nextCommunicationAttemptMs) < 0) return;

  controlTimer.end();
  timerReady = false;
  canReady = setupCAN(); // Reset the FlexCAN queues and error state before retrying.
  for (uint16_t i = 0; i < 256; ++i) {
    CAN_message_t stale = {};
    if (!MotorCan.read(stale)) break;
  }
  feedback = {};
  rxFault = COMPLETE;
  communicationValidFrames = 0;
  txFailPoint = txFailDetail = 0;
  canErrorSource = 0;
  canErrorEvents = canAckErrorEvents = 0;
  canTxErrorCount = canRxErrorCount = 0;
  canErrorSnapshot = 0;
  canFaultState = CAN_ERROR_ACTIVE;
  communicationProbeStartedUs = micros();
  controlDivider = 0;
  communicationProbing = true;
  if (!IS_60 && !sendSpecial(0xfc, true)) {
    communicationProbing = false;
    communicationRetryRequested = true;
  }
  controlTimer.priority(ISR_PRIORITY);
  timerReady = controlTimer.begin(communicationISR, RX_POLL_PERIOD_US);
  if (!timerReady) {
    communicationProbing = false;
    restartLocked = true;
    Serial.println("ERROR,TIMER_INIT");
  }
}
void setup() {
  Serial.begin(115200);
  const uint32_t started = millis();
  while (!Serial && millis()-started < 5000) {}
  if (!NO_MOTOR_TEST) {
    canReady = setupCAN();
  }
  controlTimer.priority(ISR_PRIORITY);
  timerReady = controlTimer.begin(communicationISR, RX_POLL_PERIOD_US);
  Serial.print(NO_MOTOR_TEST ? "RFOB_SD,NO_MOTOR_TEST,MOTOR," : "RFOB_SD,MOTOR,");
  Serial.print(MOTOR_SELECT);
  Serial.print(",CAN,");
  Serial.print(CAN_PORT_NUMBER);
  Serial.print(",ID,");
  Serial.println(MOTOR_ID);
  Serial.println(timerReady && (NO_MOTOR_TEST || canReady)
      ? "READY: S, ON, OFF, KR <finite value>, STATUS, X, ABORT, HELP; MANUAL_START=S, STOP/RFOB_OFF=X; ACQ_CONFIG, INIT_ACQUISITION, END_ACQUISITION, SYNC"
      : "ERROR,CAN_OR_TIMER_INIT");
}

const char* modeName(OperationMode mode) {
  return mode==OperationMode::MANUAL?"MANUAL":mode==OperationMode::ACQUISITION?"ACQUISITION":"NONE";
}
const char* runStateName(RunState state) {
  switch(state) { case IDLE:return "IDLE"; case WAIT_FEEDBACK:return "WAIT_FEEDBACK";
    case AVERAGING:return "RUNNING"; case RUNNING:return "RUNNING"; case STOPPING:return "STOPPING";
    case STOPPED:return "STOPPED"; }
  return "UNKNOWN";
}
bool beginControlSession(OperationMode mode) {
  if(mode==OperationMode::NONE || !timerReady || restartLocked || runState!=IDLE ||
     controlSessionActive() || (!communicationOnline && !NO_MOTOR_TEST) || (!canReady && !NO_MOTOR_TEST)) return false;
  noInterrupts();
  operationMode=mode;
  backdriveAcquisition=true;
  
  positionUnwrapOffsetRad=unwrappedPositionRad;
  feedback.positionRad=0.0f;
  manualFeedback=false;
  transController.reset();
  const float gain=mode==OperationMode::MANUAL?manualKr:acqKr;
  transController.setGain(gain);
  acqFeedback=mode==OperationMode::ACQUISITION && acqFeedback;
  if(acqFeedback) transController.setFeedback(true);
  lastKeepaliveUs=micros();
  previousControlTorque=0; sessionStartPositionRad=NAN;
  startRequested=true; userStopRequested=false; endRequested=false;
  status=COMPLETE; stopFlags=0; stopStage=0;
  estimator.reset(); legacyEstimator.reset();
  completedChirps=0;
  estimatorTotalUs=controlTotalUs=0;
  estimatorCalls=estimatorMaxUs=estimatorFaults=0;
  controlCalls=controlMaxUs=controlOverruns=0;
  backdriveControlCycles=0;
  firstSampleTimestampUs=lastSampleTimestampUs=0; haveBackdriveSample=false;
  lastTauExtHatNm=lastVelocityHatRadS=lastFrictionHatNm=lastUnlimitedTorqueNm=0;
  lastRequestedTorqueNm=lastMitTorqueNm=0;
  lastTorqueSaturated=lastTorqueSlewLimited=false;
  interrupts();
  return true;
}

bool parseKrArgument(const String &command, const char *prefix, float &value) {
  const size_t prefixLength=strlen(prefix);
  if(command.length()<=prefixLength || command[prefixLength]!=' ') return false;
  const char *start=command.c_str()+prefixLength+1; char *end=nullptr;
  const float parsed=strtof(start,&end);
  if(end==start || !isfinite(parsed)) return false;
  while(*end==' ' || *end=='\t') ++end;
  if(*end) return false;
  value=parsed; return true;
}

void handleCommand(String command) {
  command.trim();
  command.toUpperCase();
  if(command=="HELP") {
    Serial.println("MANUAL: S, ON, OFF, KR <finite value>, STATUS, X, ABORT, HELP; MANUAL_START=S, STOP/RFOB_OFF=X");
    Serial.println("ACQUISITION: INIT_ACQUISITION; ON, OFF, KR <finite value>, STATUS while running; END_ACQUISITION to save and stop");
    Serial.println("ACQUISITION SETUP: ACQ_KR <finite value>, ACQ_RFOB <0|1>, ACQ_MODEL <LUGRE|LEGACY>, ACQ_CONFIG, KEEPALIVE, SYNC");
  } else if (command == "ACQ_CONFIG") {
    Serial.print("ACQ_CONFIG,firmware,AK80_Leptrino_RFOB_control_v2,control_firmware_id,AK80_Leptrino_RFOB_control_v2,control_implementation_id,");
    Serial.print(RFOB_CONTROL_IMPLEMENTATION_ID); Serial.print(",estimator_implementation_id,");
    Serial.print(rfobEstimatorImplementationId());
    Serial.print(",model_id,"); Serial.print(rfobModelId());
    Serial.print(",parameter_sha256,"); Serial.print(rfobParameterHash()); Serial.print(",schema,RFOB002,kr,");
    Serial.print(operationMode==OperationMode::MANUAL?manualKr:acqKr,9); Serial.print(",feedback,"); Serial.print((operationMode==OperationMode::MANUAL?manualFeedback:acqFeedback)?1:0);
    Serial.print(",torque_limit_nm,"); Serial.print(CONTROL_TORQUE_LIMIT_NM,9);
    Serial.print(",slew_nm_s,"); Serial.print(CONTROL_SLEW_NM_S,9);
    Serial.print(",ramp_ms,"); Serial.print(GAIN_RAMP_MS);
    Serial.print(",velocity_limit_rad_s,"); Serial.print(CONTROL_VELOCITY_LIMIT,9);
    Serial.print(",position_limit_rad,"); Serial.print(CONTROL_POSITION_LIMIT,9);
    Serial.print(",keepalive_ms,"); Serial.print(KEEPALIVE_TIMEOUT_MS);
    Serial.print(",manual_limit_ms,"); Serial.print(MANUAL_LIMIT_MS);
    Serial.print(",manual_feedback_limit_ms,"); Serial.print(MANUAL_FEEDBACK_LIMIT_MS);
    Serial.print(",feedback_timeout_us,"); Serial.print(FEEDBACK_TIMEOUT_US);
    Serial.print(",control_gap_us,"); Serial.print(MAX_CONTROL_GAP_US);
    Serial.print(",period_us,500,kp,0,kd,0,mode,");
    Serial.println(operationMode==OperationMode::NONE?"IDLE":modeName(operationMode));
  } else if (command=="ACQ_MODEL" || command.startsWith("ACQ_MODEL ")) {
    if (operationMode!=OperationMode::NONE || runState!=IDLE || startRequested || BackdriveSDLogger::isRecording()) {
      Serial.println("ERROR,NOT_IDLE"); return;
    }
    RFOBModel model;
    if (command=="ACQ_MODEL LEGACY") model=RFOBModel::LEGACY_STRIBECK;
    else if (command=="ACQ_MODEL LUGRE") model=RFOBModel::LUGRE_V2_Q2;
    else { Serial.println("ERROR,INVALID_MODEL"); return; }
    noInterrupts();
    selectedRFOBModel=model;
    estimator.reset(); legacyEstimator.reset();
    interrupts();
    Serial.println("ACK,ACQ_MODEL");
  } else if (command == "KEEPALIVE") {
    if(operationMode==OperationMode::ACQUISITION) lastKeepaliveUs=micros();
    Serial.println("ACK,KEEPALIVE");
  } else if (command.startsWith("ACQ_KR ")) {
    float value;
    if (!parseKrArgument(command,"ACQ_KR",value)) { Serial.println("ERROR,INVALID_KR"); return; }
    if(operationMode==OperationMode::ACQUISITION && controlSessionActive() &&
       runState!=STOPPING && runState!=STOPPED) {
      noInterrupts(); acqKr=value; transController.setGain(value); interrupts();
    } else if(operationMode==OperationMode::NONE && !controlSessionActive() && runState==IDLE) {
      acqKr=value; krConfigured=true;
    } else { Serial.println("ERROR,NOT_IDLE"); return; }
    Serial.println("ACK,ACQ_KR");
  } else if (command=="ACQ_RFOB 0" || command=="ACQ_RFOB 1") {
    const bool enable=command.endsWith("1");
    if(operationMode==OperationMode::ACQUISITION && controlSessionActive() &&
       runState!=STOPPING && runState!=STOPPED) {
      if(enable && (!communicationOnline || !canReady || rxFault!=COMPLETE || transController.faulted())) {
        Serial.println("ERROR,NOT_READY"); return;
      }
      noInterrupts(); acqFeedback=enable; transController.setFeedback(enable); previousControlTorque=0; interrupts();
    } else if(operationMode==OperationMode::NONE && !controlSessionActive() && runState==IDLE) {
      acqFeedback=enable; feedbackConfigured=true;
    } else { Serial.println("ERROR,NOT_IDLE"); return; }
    Serial.println("ACK,ACQ_RFOB");
  } else if (command=="S" || command=="MANUAL_START") {
    if (!beginControlSession(OperationMode::MANUAL)) { Serial.println("ERROR,NOT_READY"); return; }
    Serial.println("MANUAL_ACCEPTED");
  } else if (command=="ON") {
    if((operationMode!=OperationMode::MANUAL && operationMode!=OperationMode::ACQUISITION) ||
       !controlSessionActive() || runState==STOPPING || runState==STOPPED ||
       !communicationOnline || !canReady || rxFault!=COMPLETE || transController.faulted()) {
      Serial.println("ERROR,NOT_READY"); return;
    }
    noInterrupts();
    if(operationMode==OperationMode::MANUAL) manualFeedback=true; else acqFeedback=true;
    transController.setFeedback(true); interrupts();
    Serial.println("ACK,ON");
  } else if (command=="OFF") {
    if(operationMode!=OperationMode::MANUAL && operationMode!=OperationMode::ACQUISITION) { Serial.println("ERROR,NO_CONTROL_SESSION"); return; }
    noInterrupts();
    if(operationMode==OperationMode::MANUAL) manualFeedback=false; else acqFeedback=false;
    transController.setFeedback(false); previousControlTorque=0; interrupts();
    Serial.println("ACK,OFF");
  } else if (command.startsWith("KR")) {
    float value;
    if(!parseKrArgument(command,"KR",value)) { Serial.println("ERROR,INVALID_KR"); return; }
    if((operationMode!=OperationMode::MANUAL && operationMode!=OperationMode::ACQUISITION) ||
       !controlSessionActive() || runState==STOPPING || runState==STOPPED) {
      Serial.println("ERROR,NO_CONTROL_SESSION"); return;
    }
    noInterrupts();
    if(operationMode==OperationMode::MANUAL) manualKr=value; else acqKr=value;
    transController.setGain(value);
    interrupts();
    Serial.println("ACK,KR");
  } else if (command=="X" || command=="STOP" || command=="RFOB_OFF") {
    if(operationMode!=OperationMode::MANUAL || !controlSessionActive()) { Serial.println("ERROR,NO_MANUAL_SESSION"); return; }
    noInterrupts(); manualFeedback=false; transController.setFeedback(false); previousControlTorque=0;
    userStopRequested=true; interrupts();
    Serial.println("STOP_REQUEST_ACCEPTED");
  } else if (command == "SYNC") {
    const uint32_t syncTimestampUs = micros(); Serial.print("SYNC,"); Serial.println(syncTimestampUs);
  } else if (command == "STATUS") {
    Feedback fb; float qstart,tau,velocityHat,friction,unlimited,requested,mit,kr,effective;
    bool enabled,saturated,slew,estimatorError;
    noInterrupts(); fb=feedback; qstart=sessionStartPositionRad; tau=lastTauExtHatNm; velocityHat=lastVelocityHatRadS;
    friction=lastFrictionHatNm; unlimited=lastUnlimitedTorqueNm; requested=lastRequestedTorqueNm;
    mit=lastMitTorqueNm; kr=operationMode==OperationMode::MANUAL?manualKr:acqKr;
    effective=transController.effectiveKr(); enabled=operationMode==OperationMode::MANUAL?manualFeedback:acqFeedback;
    saturated=lastTorqueSaturated; slew=lastTorqueSlewLimited; estimatorError=transController.faulted();
    interrupts();
    const uint32_t age=fb.sequence?micros()-fb.rxUs:UINT32_MAX;
    Serial.print("STATUS,ACTIVE,"); Serial.print(controlSessionActive()?1:0);
    Serial.print(",DONE,"); Serial.print(completedChirps);
    Serial.print(",RUNNING,"); Serial.print(controlling() || runState==WAIT_FEEDBACK?1:0);
    Serial.print(",COMM,"); Serial.print(communicationOnline?1:0);
    Serial.print(",FAULT,"); Serial.print(status); Serial.print(",QUEUE_OVERRUNS,");
    Serial.print(operationMode==OperationMode::MANUAL?0:BackdriveSDLogger::dropped());
    Serial.print(",SD_DROPPED,"); Serial.print(operationMode==OperationMode::MANUAL?0:BackdriveSDLogger::dropped());
    Serial.print(",MOTOR,"); Serial.print(MOTOR_SELECT); Serial.print(",CAN,"); Serial.print(CAN_PORT_NUMBER); Serial.print(",ID,"); Serial.println(MOTOR_ID);
    Serial.print("DETAIL,MODE,"); Serial.print(modeName(operationMode)); Serial.print(",RUN_STATE,"); Serial.print(runStateName(runState));
    Serial.print(",MODEL,"); Serial.print(rfobModelId()); Serial.print(",FEEDBACK,"); Serial.print(enabled?1:0); Serial.print(",KR,"); Serial.print(kr,6);
    Serial.print(",KR_EFFECTIVE,"); Serial.print(effective,6); Serial.print(",POSITION,"); Serial.print(fb.positionRad,6);
    Serial.print(",Q_START,"); Serial.print(qstart,6); Serial.print(",SPEED,"); Serial.print(fb.speedRadS,6);
    Serial.print(",VELOCITY_HAT,"); Serial.print(velocityHat,6);
    Serial.print(",AK_TORQUE_ESTIMATE,"); Serial.print(fb.torqueEstimateNm,6); Serial.print(",TAU_FRICTION_HAT,"); Serial.print(friction,6);
    Serial.print(",TAU_EXT_HAT,"); Serial.print(tau,6); Serial.print(",UNLIMITED_TORQUE,"); Serial.print(unlimited,6);
    Serial.print(",REQUESTED_TORQUE,"); Serial.print(requested,6); Serial.print(",MIT_TORQUE,"); Serial.print(mit,6);
    Serial.print(",SATURATED,"); Serial.print(saturated?1:0); Serial.print(",SLEW_LIMITED,"); Serial.print(slew?1:0);
    Serial.print(",CAN_AGE_US,"); Serial.print(age); Serial.print(",CAN_FRESH,"); Serial.print(age<=FEEDBACK_TIMEOUT_US?1:0);
    Serial.print(",FAULT_STATE,"); Serial.print(status); Serial.print(",ESTIMATOR_FAULT,"); Serial.print(estimatorError?1:0);
    Serial.print(",CONTROL_OVERRUNS,"); Serial.print(controlOverruns); Serial.print(",SD_LOGGING,"); Serial.println(BackdriveSDLogger::isRecording()?1:0);
  } else if (command == "INIT_ACQUISITION") {
    if (operationMode!=OperationMode::NONE || runState!=IDLE || !communicationOnline || restartLocked || controlSessionActive()) {
      Serial.println("ERROR,NOT_READY"); return;
    }
    if (!krConfigured || !feedbackConfigured) { Serial.println("ERROR,CONFIG_REQUIRED"); return; }
    if (!BackdriveSDLogger::begin() || !BackdriveSDLogger::beginLog(micros(),BackdriveSDLogger::getRtcEpoch())) {
      Serial.println("ERROR,SD_LOG_PREPARE"); return;
    }
    krConfigured=feedbackConfigured=false;
    if(!beginControlSession(OperationMode::ACQUISITION)) {
      BackdriveSDLogger::stop(NONFINITE_CONTROL,micros()); Serial.println("ERROR,NOT_READY"); return;
    }
    Serial.println("ACQUISITION_ACCEPTED");

  } else if (command == "START_CHIRP") {
    Serial.println("ERROR,CHIRP_DISABLED_IN_BACKDRIVE_ACQUISITION");
  } else if (command == "ABORT") {
    noInterrupts();
    manualFeedback=false; acqFeedback=false; transController.faultStop();
    endRequested=false;
    if (backdriveAcquisition && runState != IDLE && runState != STOPPED) {
      startRequested=false; userStopRequested=true;
    } else if (backdriveAcquisition && runState==IDLE) {
      startRequested=false; status=USER_ABORT; stopFlags=15; runState=STOPPED;
    } else if (operationMode==OperationMode::NONE) {
      
    }
    interrupts();
    Serial.println("ABORT_ACCEPTED");
  } else if (command == "END_ACQUISITION") {
    if (!controlSessionActive() || operationMode!=OperationMode::ACQUISITION) {
      Serial.println("ERROR,NO_ACTIVE_ACQUISITION"); return;
    }
    if (runState == IDLE && startRequested) {
      startRequested=false; status=USER_ABORT; stopFlags=15; runState=STOPPED;
    }
    endRequested=true; acqFeedback=false; transController.setFeedback(false);
    if(runState!=STOPPED) userStopRequested=true;
    Serial.println("STOP_REQUEST_ACCEPTED");
  } else if (command.length() > 0) {
    Serial.println("ERROR,UNKNOWN_COMMAND");
  }
}

void loop() {
  static String command;
  static uint32_t lastCommandByteUs=0;
  while (Serial.available()) {
    const char raw=Serial.read();
    const char c=(raw>='a' && raw<='z') ? char(raw-'a'+'A') : raw;
    if (operationMode==OperationMode::NONE && runState==IDLE &&
        SDlog::consumeCommandByte(c,BackdriveSDLogger::FIRMWARE_ID,
        BackdriveSDLogger::SCHEMA_ID,BackdriveSDLogger::fetch)) continue;
    if (c=='\n' || c=='\r') {
      if (command.length() > 0) { handleCommand(command); command=""; }
      lastCommandByteUs=0;
    }
    else if (command.length()<64) { command += c; lastCommandByteUs=micros(); }
    else { command=""; lastCommandByteUs=0; }
  }
  // Serial Monitor configurations without a line ending still dispatch a
  // complete command after a short quiet period (including HELP).
  if(command.length()>0 && lastCommandByteUs &&
     uint32_t(micros()-lastCommandByteUs)>=COMMAND_IDLE_TIMEOUT_US) {
    handleCommand(command); command=""; lastCommandByteUs=0;
  }
  if(operationMode==OperationMode::ACQUISITION) BackdriveSDLogger::service();
  if (!NO_MOTOR_TEST && canReady) serviceCanErrors();
  reportStoppedRun();
  reportCommunicationState();
  serviceIdleCommunication();
  if (chirpStartReport) {
    chirpStartReport = false;
    Serial.println("CHIRP_START");
  }
}




