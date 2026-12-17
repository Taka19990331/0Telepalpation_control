// AK80-8 KV60 / ID2 internal MIT PD dither, Teensy 4.1; MANUAL or ACQUISITION.
#include <Arduino.h>
#include <IntervalTimer.h>
#include <FlexCAN_T4.h>
#include <stdint.h>
#include <math.h>
#include <float.h>
#include <string.h>
#include <ctype.h>
#include <stdlib.h>

struct MotorFrame;
struct MotorFeedback;

#include <stdint.h>
#include <math.h>
#include <float.h>

#include "dither_controller.h"
#include "dither_ring_buffer.h"
#include "dither_diagnostics.h"
#include "dither_sd_logger.h"
constexpr char MOTOR_SELECT[]="80B";
constexpr uint32_t MOTOR_ID=2,CAN_PORT_NUMBER=2,CAN_BITRATE=1000000;
constexpr uint32_t RX_POLL_PERIOD_US=100,PERIOD_US=500,CONTROL_DIVIDER=5;
constexpr uint8_t RX_BUDGET_PER_POLL=4,CAN_IRQ_PRIORITY=128,ISR_PRIORITY=96;
constexpr uint32_t TX_QUEUE_FAULT_COUNT=2;
constexpr uint32_t FEEDBACK_TIMEOUT_US=20000,START_TIMEOUT_US=500000,STOP_TIMEOUT_US=100000;
constexpr uint32_t MAX_CONTROL_GAP_US=4*PERIOD_US;
constexpr float POSITION_MIN_RAD=-12.5f,POSITION_MAX_RAD=12.5f,VELOCITY_MAX_RAD_S=37.5f;
constexpr float POSITION_BOUNDARY_MARGIN_RAD=.05f,POSITION_JUMP_TOLERANCE_RAD=.05f;
#ifndef DITHER_NO_MOTOR
#define DITHER_NO_MOTOR 0
#endif
constexpr bool NO_MOTOR_TEST=DITHER_NO_MOTOR!=0;
enum RunState:uint32_t {IDLE,START_DELAY,WAIT_FEEDBACK,REFERENCE_AVERAGING,DITHER_RUNNING,STOPPING,STOPPED};
enum Status:uint32_t {COMPLETE=0,USER_ABORT=1,TX_FAILED=2,FEEDBACK_LOST=3,MOTOR_ERROR=4,
 POSITION_INVALID=5,SD_FAILED=6,CONTROL_DEADLINE=7,CAN_ERROR=8,START_TIMEOUT=9,
 STOP_FAILED=10,REFERENCE_INVALID=11,NONFINITE_CONTROL=12};
enum class OperationMode:uint8_t {MANUAL,ACQUISITION};
static OperationMode operationMode=OperationMode::MANUAL;
static DitherConfig config;
static MITCommandRaw preparedCommand;
static uint32_t periodTicks=1000,startDelayMs=5000;
static uint32_t startDelayUs=0,averageStartedUs=0,lastFeedbackSequence=0;
static uint16_t centerRaw=0;
static CenterEstimator referenceAverage;
static char runToken[40]="unset";
static uint32_t logStartUs=0;
static bool sdFinalized=false;
static volatile bool sdStopRequested=false;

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
inline MotorFeedback decodeMotorFeedback(const MotorFrame& f){
 if(f.remote||f.len!=8||f.extended||!(f.id==MOTOR_ID||f.data[0]==MOTOR_ID))return {};
 MotorFeedback out={true,0,0,0,f.data[7],0};
 out.positionRad=decodeMIT((uint32_t(f.data[1])<<8)|f.data[2],-12.5,12.5,16);
 out.speedRadS=decodeMIT((uint32_t(f.data[3])<<4)|(f.data[4]>>4),-37.5,37.5,12);
 out.raw=((uint32_t(f.data[4])&15)<<8)|f.data[5];
 out.torqueEstimateNm=decodeMIT(out.raw,-32,32,12);return out;
}

#include <Arduino.h>
#include <IntervalTimer.h>
#include <FlexCAN_T4.h>

#if !defined(ARDUINO_TEENSY41)
#error "Select Teensy 4.1"
#endif

constexpr CAN_DEV_TABLE MOTOR_CAN_BUS=CAN2;
FlexCAN_T4<MOTOR_CAN_BUS, RX_SIZE_256, TX_SIZE_16> MotorCan;
struct Feedback {
  float positionRad, speedRadS, torqueEstimateNm;
  uint32_t rxUs, sequence, error, raw;
  uint16_t positionRaw,velocityRaw,torqueRaw;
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
volatile bool experimentActive=false;
volatile uint32_t completedRuns=0;
volatile bool communicationOnline=false, communicationProbing=false;
volatile bool communicationRetryRequested=false, runStartReport=false;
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
volatile uint32_t controlTick=0; uint32_t phaseTick=0,stopStage=0;

bool controlling(){return runState==REFERENCE_AVERAGING||runState==DITHER_RUNNING;}
bool zeroSent=false;

IntervalTimer controlTimer;
uint8_t controlDivider=0;

bool sendFrame(const CAN_message_t &frame, bool allowBacklog = false) {
  if (NO_MOTOR_TEST) return true; // Simulated success; never calls CAN write.
  // Use FlexCAN_T4's queue-backed write path, as in the RFOB controller.
  const int result = MotorCan.write(frame);
  const uint32_t queued=MotorCan.getTXQueueCount();
  if(queued>diagnostics.txQueueMax)diagnostics.txQueueMax=queued;
  if (result != 1 && result != -1) { if (!txFailDetail) txFailDetail = 1; ++diagnostics.txFailures; return false; }
  if (!allowBacklog && MotorCan.getTXQueueCount() >= TX_QUEUE_FAULT_COUNT) {
    ++diagnostics.txFailures;
    if (!txFailDetail) txFailDetail = 2;
    return false;
  }
  return true;
}
bool sendMITCommand(const MITCommandRaw& cmd,bool allowBacklog=false){
 CAN_message_t m{};m.id=2;m.flags.extended=false;m.len=8;packMIT(cmd,m.buf);return sendFrame(m,allowBacklog);
}
// Zero gains and nominal zero FF; preserve truncating zero encoding.
bool sendTorque(float unused=0,bool allowBacklog=false){
 (void)unused;MITCommandRaw c{32767,2047,0,0,2047};return sendMITCommand(c,allowBacklog);
}
bool sendSpecial(uint8_t code, bool allowBacklog = false) {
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
  next.positionRad=decoded.positionRad; next.speedRadS=decoded.speedRadS;
  next.torqueEstimateNm=decoded.torqueEstimateNm; next.raw=decoded.raw;
  // Both torque fields are internal estimates, never external sensor readings.
  next.positionRaw=(uint16_t(m.buf[1])<<8)|m.buf[2];
  next.velocityRaw=(uint16_t(m.buf[3])<<4)|(m.buf[4]>>4);
  next.torqueRaw=decoded.raw;
  next.rxUs=now; next.sequence=feedback.sequence+1; next.error=decoded.error;
  if (next.error) rxFault = MOTOR_ERROR;
  // NO 360-degree or 25-rad unwrapping: actual firmware wrap is unknown.
  // Within the encoded multi-turn range raw position is used directly. Refuse
  // boundary approach or a nonphysical jump rather than invent a revolution.
  if (next.positionRad <= POSITION_MIN_RAD + POSITION_BOUNDARY_MARGIN_RAD ||
      next.positionRad >= POSITION_MAX_RAD - POSITION_BOUNDARY_MARGIN_RAD)
    rxFault = POSITION_INVALID;
  if (feedback.sequence) {
    const float bound = VELOCITY_MAX_RAD_S * ((now - feedback.rxUs) * 1e-6f) +
                        POSITION_JUMP_TOLERANCE_RAD;
    if (fabsf(next.positionRad - feedback.positionRad) > bound) rxFault = POSITION_INVALID;
  }
  feedback = next;
  if (runState == IDLE && communicationProbing && communicationValidFrames < UINT32_MAX)
    ++communicationValidFrames;
  if(runState==REFERENCE_AVERAGING&&rxFault==COMPLETE)
    referenceAverage.observe(next.positionRaw,next.sequence);
  DitherRing::memoryBarrier();
}

void receivePollISR() {
  const bool active = runState == WAIT_FEEDBACK || controlling() ||
      communicationProbing || communicationOnline;
  const uint32_t began=micros();
  uint8_t count = 0;
  for (; count < RX_BUDGET_PER_POLL; ++count) {
    CAN_message_t m = {};
    if (!MotorCan.read(m)) break;
    if (active) processReceivedFrame(m); // Drain stale traffic while idle.
    if (rxFault != COMPLETE) break;
  }
  if (count == RX_BUDGET_PER_POLL) ++rxBudgetHits;
  const uint32_t us=micros()-began;if(us>diagnostics.rxMax)diagnostics.rxMax=us;
}

void controlISR();
void beginStop(uint32_t reason, uint32_t now);
void serviceStop(uint32_t now);
void communicationISR() {
  const uint32_t started = micros();
  if (!NO_MOTOR_TEST) receivePollISR();
  if (++controlDivider >= CONTROL_DIVIDER) {
    controlDivider = 0;
    controlISR();
  }
  const uint32_t elapsed = micros() - started;
  if(elapsed>diagnostics.commMax)diagnostics.commMax=elapsed;
  if (controlling() && elapsed > RX_POLL_PERIOD_US) {
    ++diagnostics.overruns;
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
  if (stopStage == 0 && sendTorque(0,true)) {
    stopFlags |= 1;
    stopStage = 1;
  } else if (stopStage == 1 && MotorCan.getTXQueueCount() == 0) {
    stopFlags |= 2;
    if (sendSpecial(0xfd, true)) { stopFlags |= 4; stopStage = 2; }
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

void simulateFeedback(uint32_t now,uint32_t index){
 (void)index;feedback.positionRaw=32768;feedback.velocityRaw=2047;feedback.torqueRaw=2047;
 feedback.positionRad=decodeMIT(32768,-12.5,12.5,16);feedback.speedRadS=decodeMIT(2047,-37.5,37.5,12);
 feedback.torqueEstimateNm=decodeMIT(2047,-32,32,12);feedback.rxUs=now;++feedback.sequence;feedback.error=0;
 if(runState==REFERENCE_AVERAGING)referenceAverage.observe(feedback.positionRaw,feedback.sequence);
}
void stopBeforeSample(uint32_t reason,uint32_t entry){beginStop(reason,entry);if(runState==STOPPING)serviceStop(entry);}
struct ControlTimingScope {
 uint32_t entry;bool active;
 ~ControlTimingScope(){if(active){const uint32_t us=micros()-entry;diagnostics.execution(us);
 if(us>=PERIOD_US){++diagnostics.overruns;if(controlling())beginStop(CONTROL_DEADLINE,micros());}}}
};
void controlISR() {
  const uint32_t entry = micros();
  ControlTimingScope timing{entry,experimentActive&&runState!=STOPPED};
  if(runState==IDLE&&startRequested){
    startRequested=false;status=COMPLETE;stopFlags=0;controlTick=0;referenceAverage.reset();
    lastFeedbackSequence=0;previousTickUs=0;zeroSent=false;startDelayUs=entry;runState=START_DELAY;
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
      } else if (feedback.sequence && !sendTorque(0)) {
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
  if(sdStopRequested){sdStopRequested=false;stopBeforeSample(SD_FAILED,entry);return;}
  if(userStopRequested){userStopRequested=false;stopBeforeSample(USER_ABORT,entry);return;}
  if(runState==STOPPING){serviceStop(entry);return;}
  if(!NO_MOTOR_TEST){
    const uint32_t esr=FLEXCANb_ESR1(MOTOR_CAN_BUS);canErrorSnapshot=esr;canFaultState=FLEXCAN_ESR_get_fault_code(esr);
    if(canFaultState==CAN_ERROR_BUS_OFF){canErrorSource=2;stopBeforeSample(CAN_ERROR,entry);return;}
  }
  if(rxFault!=COMPLETE){stopBeforeSample(rxFault,entry);return;}
  if(runState==START_DELAY){
    if(!NO_MOTOR_TEST&&feedback.sequence&&entry-feedback.rxUs>FEEDBACK_TIMEOUT_US){stopBeforeSample(FEEDBACK_LOST,entry);return;}
    // Standby remains zero gain and zero nominal FF throughout the delay.
    if(!sendTorque(0)){stopBeforeSample(TX_FAILED,entry);return;}
    if(uint32_t(entry-startDelayUs)/1000<startDelayMs)return;
    feedback={};referenceAverage.reset();waitStartedUs=entry;runState=WAIT_FEEDBACK;
  }
  if(NO_MOTOR_TEST)simulateFeedback(entry,controlTick);
  if(runState==WAIT_FEEDBACK){
    if(entry-waitStartedUs>=START_TIMEOUT_US){beginStop(START_TIMEOUT,entry);return;}
    if(!sendTorque(0)){stopBeforeSample(TX_FAILED,entry);return;}
    if(!feedback.sequence||entry-feedback.rxUs>FEEDBACK_TIMEOUT_US)return;
    referenceAverage.reset();averageStartedUs=entry;runState=REFERENCE_AVERAGING;return;
  }
  const Feedback fb=feedback;const uint32_t age=entry-fb.rxUs;
  if(age>diagnostics.rxAgeMax)diagnostics.rxAgeMax=age;
  if(age>FEEDBACK_TIMEOUT_US){stopBeforeSample(FEEDBACK_LOST,entry);return;}
  if(fb.error){stopBeforeSample(MOTOR_ERROR,entry);return;}
  if(previousTickUs){const uint32_t period=entry-previousTickUs;diagnostics.period(period);
    if(period>MAX_CONTROL_GAP_US){++diagnostics.overruns;stopBeforeSample(CONTROL_DEADLINE,entry);return;}}
  previousTickUs=entry;
  if(!isfinite(fb.positionRad)||!isfinite(fb.speedRadS)||!isfinite(fb.torqueEstimateNm)){
    stopBeforeSample(NONFINITE_CONTROL,entry);return;}
  if(runState==REFERENCE_AVERAGING){
    if(entry-averageStartedUs<1000000){if(!sendTorque(0))stopBeforeSample(TX_FAILED,entry);return;}
    if(!referenceAverage.valid()){stopBeforeSample(REFERENCE_INVALID,entry);return;}
    centerRaw=referenceAverage.centerRaw();
    if(!validCenter(centerRaw,config.amplitudeSteps)){stopBeforeSample(REFERENCE_INVALID,entry);return;}
    controlTick=0;phaseTick=0;runState=DITHER_RUNNING;
  }
  if(runState!=DITHER_RUNNING)return;
  MITCommandRaw cmd=preparedCommand;
  const int32_t offset=offsetSteps(config,phaseTick,periodTicks);
  cmd.p=uint16_t(int32_t(centerRaw)+offset);
  const auto estimate=estimateMITCommand(cmd,fb); // Observation only, never FF.
  if(!isfinite(estimate.tauTotal)){stopBeforeSample(NONFINITE_CONTROL,entry);return;}
  const bool txOk=sendMITCommand(cmd);
  DitherSample r{};r.timestampUs=entry;r.ditherTick=controlTick;
  r.feedbackRxTimestampUs=fb.rxUs;r.feedbackSequence=fb.sequence;r.feedbackAgeUs=age;
  r.cycleIndex=controlTick/periodTicks;r.pCenterRaw=centerRaw;r.pCmdRaw=cmd.p;
  r.vCmdRaw=cmd.v;r.kpRaw=cmd.kp;r.kdRaw=cmd.kd;r.tauFFRaw=cmd.t;
  r.pFbRaw=fb.positionRaw;r.vFbRaw=fb.velocityRaw;r.tauFbRaw=fb.torqueRaw;
  r.tauPEstNm=estimate.tauP;r.tauDEstNm=estimate.tauD;r.tauCmdEstNm=estimate.tauTotal;
  r.flags=(phaseTick<periodTicks/2?PHASE_POSITIVE:0)|(txOk?TX_OK:0)|
    (fb.sequence!=lastFeedbackSequence?FEEDBACK_NEW:0)|(config.wave==DitherWave::SINE?WAVE_SINE:0);
  lastFeedbackSequence=fb.sequence;DitherRing::push(r);++controlTick;
  if(++phaseTick>=periodTicks)phaseTick=0;
  if(!txOk)beginStop(TX_FAILED,entry);
}


// Main-loop reporting and command processing are below the preserved CAN adapter.
bool setupCAN() {
  MotorCan.begin();
  MotorCan.setBaudRate(CAN_BITRATE);
  NVIC_SET_PRIORITY(IRQ_CAN2,CAN_IRQ_PRIORITY);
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
  if (NO_MOTOR_TEST || (operationMode==OperationMode::MANUAL&&experimentActive)) return;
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
  if (!sendSpecial(0xfc, true)) {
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

#include "dither_plotter.h"

void printDiagnostics(){
 Serial.print("DIAG");
 #define DIAG_VALUE(name,value) do{Serial.print("," name ",");Serial.print(value);}while(0)
 DIAG_VALUE("CONTROL_COUNT",diagnostics.controlCount);
 DIAG_VALUE("CONTROL_MEAN_US",diagnostics.controlCount?double(diagnostics.controlSum)/diagnostics.controlCount:0);
 DIAG_VALUE("CONTROL_MAX_US",diagnostics.controlMax);
 DIAG_VALUE("CONTROL_PERIOD_MEAN_US",diagnostics.periodCount?double(diagnostics.periodSum)/diagnostics.periodCount:0);
 DIAG_VALUE("CONTROL_PERIOD_MIN_US",diagnostics.periodCount?diagnostics.periodMin:0);
 DIAG_VALUE("CONTROL_PERIOD_MAX_US",diagnostics.periodMax);
 DIAG_VALUE("COMM_ISR_MAX_US",diagnostics.commMax);DIAG_VALUE("RX_POLL_MAX_US",diagnostics.rxMax);
 DIAG_VALUE("PERIOD_OVERRUNS",diagnostics.overruns);DIAG_VALUE("RX_VALID",rxValidCount);
 DIAG_VALUE("RX_REJECTED",rxRejectedCount);DIAG_VALUE("RX_BUDGET_HITS",rxBudgetHits);
 DIAG_VALUE("RX_AGE_MAX_US",diagnostics.rxAgeMax);DIAG_VALUE("TX_FAILURES",diagnostics.txFailures);
 DIAG_VALUE("TX_QUEUE_MAX",diagnostics.txQueueMax);DIAG_VALUE("ACK_ERRORS",canAckErrorEvents);
 DIAG_VALUE("RING_ATTEMPTED",DitherRing::attempted);DIAG_VALUE("RING_HIGH_WATERMARK",DitherRing::highWatermark);
 DIAG_VALUE("RING_DROPPED",DitherRing::dropped);DIAG_VALUE("PLOT_SENT",diagnostics.plotSent);
 DIAG_VALUE("PLOT_DROPPED",diagnostics.plotDropped);DIAG_VALUE("PLOT_WRITE_ERRORS",diagnostics.plotWriteErrors);
 DIAG_VALUE("PLOT_DECIMATED",diagnostics.plotDecimated);DIAG_VALUE("PLOT_BACKLOG_MAX",diagnostics.plotBacklogMax);
 DIAG_VALUE("SD_RECORDED",DitherSDLogger::recorded());DIAG_VALUE("SD_DROPPED",DitherRing::dropped);
 DIAG_VALUE("SD_WRITE_ERRORS",diagnostics.sdWriteErrors);DIAG_VALUE("SD_WRITE_MAX_US",diagnostics.sdWriteMax);
 Serial.println();
 #undef DIAG_VALUE
}
void printStatus(){
 Serial.print("STATUS,FIRMWARE,AK80_Leptrino_Dither_test,SCHEMA,DITHER1,MOTOR,80B,CAN,2,ID,2,ACTIVE,");Serial.print(experimentActive?1:0);
 Serial.print(",RUNNING,");Serial.print(runState!=IDLE?1:0);
 Serial.print(",RUN_STATE,");
 switch(runState){
  case IDLE:Serial.print("IDLE");break;case START_DELAY:Serial.print("START_DELAY");break;
  case WAIT_FEEDBACK:Serial.print("WAIT_FEEDBACK");break;case REFERENCE_AVERAGING:Serial.print("REFERENCE_AVERAGING");break;
  case DITHER_RUNNING:Serial.print("DITHER_RUNNING");break;case STOPPING:Serial.print("STOPPING");break;
  case STOPPED:Serial.print("STOPPED");break;default:Serial.print("UNKNOWN");break;
 }
 Serial.print(",DONE,");Serial.print(completedRuns);
 Serial.print(",COMM,");Serial.print(communicationOnline||NO_MOTOR_TEST?1:0);
 Serial.print(",FAULT,");Serial.print(status);Serial.print(",LOCKED,");Serial.print(restartLocked?1:0);
 Serial.print(",STATE,");Serial.print(uint32_t(runState));
 Serial.print(",MODE,");Serial.print(operationMode==OperationMode::MANUAL?"MANUAL":"ACQUISITION");
 Serial.print(",AMP,");Serial.print(config.amplitudeSteps);Serial.print(",FREQ,");Serial.print(config.frequencyHz,9);
 Serial.print(",ACTUAL_FREQ,");Serial.print(2000.0/calculatePeriodTicks(config.frequencyHz),9);
 Serial.print(",PERIOD_TICKS,");Serial.print(calculatePeriodTicks(config.frequencyHz));
 Serial.print(",FN,");Serial.print(config.naturalFrequencyHz,9);Serial.print(",ZETA,");Serial.print(config.zeta,9);
 Serial.print(",GAIN_MODE,");Serial.print(config.directGains?"DIRECT":"POLE");
 const PDGains effectiveGains=scaledGains(config);
 Serial.print(",KP_SCALE,");Serial.print(config.kp_scale,9);Serial.print(",KD_SCALE,");Serial.print(config.kd_scale,9);
 Serial.print(",KP,");Serial.print(effectiveGains.kp,9);Serial.print(",KD,");Serial.print(effectiveGains.kd,9);
 const MITCommandRaw c=prepareCommand(config);
 Serial.print(",KP_RAW,");Serial.print(c.kp);Serial.print(",KD_RAW,");Serial.print(c.kd);
 Serial.print(",KP_ACTUAL,");Serial.print(decodeMIT(c.kp,0,500,12),9);
 Serial.print(",KD_ACTUAL,");Serial.print(decodeMIT(c.kd,0,5,12),9);
 Serial.print(",WAVE,");Serial.print(config.wave==DitherWave::SQUARE?"SQUARE":"SINE");
 Serial.print(",DELAY,");Serial.print(startDelayMs/1000.0,3);
 Serial.print(",TICK,");Serial.print(controlTick);Serial.print(",CYCLE,");Serial.print(controlTick/periodTicks);
 Serial.print(",SD_DROPPED,");Serial.print(DitherRing::dropped);
 Serial.print(",NO_MOTOR_TEST,");Serial.println(NO_MOTOR_TEST?1:0);
}
bool makeMetadata(char* out,size_t size){
 const auto c=preparedCommand;const double rad=config.amplitudeSteps*DitherParameters::POSITION_LSB_RAD;
 const int n=snprintf(out,size,
 "# firmware=AK80_Leptrino_Dither_test\n# schema=DITHER1\n# format_version=1\n"
 "# motor=AK80-8 KV60\n# motor_id=2\n# can_bus=2\n# control_period_us=500\n# sample_frequency_hz=2000\n"
 "# waveform=%s\n# amplitude_steps=%u\n# amplitude_rad=%.15g\n# amplitude_deg=%.15g\n# nominal_backlash_deg=0.38\n"
 "# requested_dither_frequency_hz=%.15g\n# actual_dither_frequency_hz=%.15g\n# period_ticks=%lu\n"
 "# natural_frequency_hz=%.15g\n# zeta=%.15g\n# gain_setting_mode=%s\n"
 "# kp_base=%.15g\n# kd_base=%.15g\n# kp_scale=%.15g\n# kd_scale=%.15g\n"
 "# kp_requested=%.15g\n# kd_requested=%.15g\n# kp_raw=%u\n# kd_raw=%u\n# kp_actual=%.15g\n# kd_actual=%.15g\n"
 "# velocity_reference_raw=%u\n# velocity_reference_decoded=%.15g\n# tau_ff_raw=%u\n# tau_ff_decoded=%.15g\n"
 "# identified_J=0.0116806\n# identified_B=0.0222278\n# identified_delay_s=0.001477\n"
 "# start_timestamp_definition=header creation micros; synchronize using each record timestampUs\n"
 "# run_token=%s\n# no_motor_test=%u\n# kt_eq=%.15g\n# kt_eq_source=%s\n"
 "# torque_definition=tau_cmd_est is reconstruction from current command and earlier feedback; never measured MIT output\n",
 config.wave==DitherWave::SQUARE?"SQUARE":"SINE",config.amplitudeSteps,rad,rad*57.29577951308232,
 config.frequencyHz,2000.0/periodTicks,(unsigned long)periodTicks,
 config.naturalFrequencyHz,config.zeta,config.directGains?"DIRECT":"POLE",config.gains.kp,config.gains.kd,config.kp_scale,config.kd_scale,
 scaledGains(config).kp,scaledGains(config).kd,c.kp,c.kd,
 decodeMIT(c.kp,0,500,12),decodeMIT(c.kd,0,5,12),c.v,decodeMIT(c.v,-37.5,37.5,12),c.t,decodeMIT(c.t,-32,32,12),
 runToken,unsigned(NO_MOTOR_TEST),double(DITHER_KT_EQ),DITHER_KT_SOURCE);
 return n>0&&size_t(n)<size;
}
void startRun(){
 if(!timerReady||restartLocked||runState!=IDLE||experimentActive||startRequested||(!NO_MOTOR_TEST&&!communicationOnline)){
  Serial.println("ERROR,NOT_READY");return;
 }
 if(!validConfig(config)){Serial.println("ERROR,CONFIG");return;}
 preparedCommand=prepareCommand(config);periodTicks=calculatePeriodTicks(config.frequencyHz);
 // Idle ISR does not produce samples. Only short counter resets need exclusion.
 noInterrupts();DitherRing::reset();diagnostics.reset();
 rxSeenCount=rxValidCount=rxRejectedCount=rxBudgetHits=0;
 canErrorEvents=canAckErrorEvents=canTxErrorCount=canRxErrorCount=0;
 txFailPoint=txFailDetail=0;interrupts();
 if(operationMode==OperationMode::ACQUISITION){
  if(!DitherSDLogger::begin()){Serial.println("ERROR,SD_INIT");return;}
  char metadata[3072];logStartUs=micros();
  if(!makeMetadata(metadata,sizeof(metadata))||!DitherSDLogger::beginLog(logStartUs,DitherSDLogger::getRtcEpoch(),metadata)){
   Serial.println("ERROR,SD_LOG_PREPARE");return;
  }
 }
 sdFinalized=false;completedRuns=0;userStopRequested=false;sdStopRequested=false;
 experimentActive=true;startRequested=true;
 if(operationMode==OperationMode::ACQUISITION){
  Serial.print("EXPERIMENT_ACCEPTED,");Serial.print(DitherSDLogger::filename());Serial.print(',');Serial.print(logStartUs);Serial.print(',');Serial.println(runToken);
 }else Serial.println("MANUAL_ACCEPTED");
}
void reportStoppedRun(){
 if(runState!=STOPPED)return;
 if(operationMode==OperationMode::MANUAL){servicePlotter();if(DitherRing::available())return;}
 bool ok=true;
 if(operationMode==OperationMode::ACQUISITION)ok=DitherSDLogger::stop(status,micros());
 sdFinalized=ok;
 Serial.print("DITHER_RESULT,Status,");Serial.print(status);Serial.print(",StopFlags,");Serial.println(stopFlags);
 printDiagnostics();
 if(operationMode==OperationMode::ACQUISITION){
  Serial.print("ACQUISITION_RESULT,");Serial.print(DitherSDLogger::filename());Serial.print(',');Serial.print(logStartUs);Serial.print(',');Serial.println(runToken);
 }
 const bool expectedStop=status==COMPLETE||status==USER_ABORT;
 completedRuns=(expectedStop&&ok&&!restartLocked&&DitherRing::dropped==0)?1:0;
 experimentActive=false;
 Serial.println(completedRuns?"EXPERIMENT_DONE":"EXPERIMENT_ERROR,STOP_OR_LOG_FAILURE");
 if(restartLocked)Serial.println("STOP_UNCONFIRMED; POWER_OFF_AND_CHECK_BUS");
 if(!NO_MOTOR_TEST){communicationFailure=COMM_FAILURE_RUN_FINISHED;communicationOnline=false;communicationProbing=false;
  communicationRetryRequested=!restartLocked;nextCommunicationAttemptMs=millis()+100;}
 runState=IDLE;
}
bool parseNumber(const char* s,double& value){
 char* end=nullptr;value=strtod(s,&end);return end!=s&&*end==0&&isfinite(value);
}
bool handlePlotCommand(const char* a){
 if(!strcmp(a,"ON"))plotEnabled=true;else if(!strcmp(a,"OFF"))plotEnabled=false;
 else if(!strcmp(a,"ALL"))plotSelection=PLOT_ALL;
 else if(!strcmp(a,"TORQUE"))plotSelection=PLOT_TORQUE;
 else if(!strcmp(a,"POSITION"))plotSelection=PLOT_POSITION;
 else if(!strcmp(a,"RAW"))plotSelection=PLOT_RAW;
 else if(!strcmp(a,"CURRENT")&&DITHER_KT_EQ>0&&strcmp(DITHER_KT_SOURCE,"unverified"))plotSelection=PLOT_CURRENT;
 else if(!strncmp(a,"RATE ",5)){
  double rate;if(!parseNumber(a+5,rate)||!(rate==50||rate==100||rate==200||rate==500||rate==1000||rate==2000)){Serial.println("ERROR,PLOT_RATE");return false;}
  plotHz=uint32_t(rate);
 }else {Serial.println("ERROR,PLOT_OR_UNVERIFIED_KT");return false;}
 return true;
}
void handleCommand(char* command){
 if(!strcmp(command,"X")||!strcmp(command,"ABORT")){
  if(experimentActive)userStopRequested=true;
  if(operationMode==OperationMode::ACQUISITION||!experimentActive)Serial.println("EXPERIMENT_ABORTED");return;
 }
 if(!strcmp(command,"SYNC")){const uint32_t now=micros();Serial.print("SYNC,");Serial.println(now);return;}
 if(!strcmp(command,"STATUS")){printStatus();return;}
 if(!strcmp(command,"HELP")){
  Serial.println("S X ABORT STATUS HELP AMP FREQ FN ZETA KP KD WAVE DELAY MODE INIT SYNC TOKEN; PLOT ON/OFF/ALL/TORQUE/CURRENT/POSITION/RAW/RATE");return;
 }
 if(!strncmp(command,"PLOT ",5)){
  if(operationMode!=OperationMode::MANUAL){Serial.println("ERROR,MODE");return;}
  if(handlePlotCommand(command+5))Serial.println("OK");
  return;
 }
 // Prevent parameter changes during a run; status, plot controls and abort stay available.
 if(operationMode==OperationMode::MANUAL&&experimentActive)return;
 if(!strcmp(command,"S")||!strcmp(command,"INIT")){
  if((!strcmp(command,"S"))!=(operationMode==OperationMode::MANUAL)){Serial.println("ERROR,MODE");return;}
  startRun();return;
 }
 if(experimentActive||runState!=IDLE||startRequested){Serial.println("ERROR,BUSY");return;}
 if(!strncmp(command,"MODE ",5)){
  if(!strcmp(command+5,"MANUAL"))operationMode=OperationMode::MANUAL;
  else if(!strcmp(command+5,"ACQUISITION")){operationMode=OperationMode::ACQUISITION;plotEnabled=false;}
  else {Serial.println("ERROR,MODE");return;}
 }else if(!strncmp(command,"TOKEN ",6)){
  const char* t=command+6;const size_t n=strlen(t);
  if(!n||n>=sizeof(runToken)){Serial.println("ERROR,TOKEN");return;}
  for(size_t i=0;i<n;++i)if(!(isalnum(t[i])||t[i]=='_'||t[i]=='-')){Serial.println("ERROR,TOKEN");return;}
  strcpy(runToken,t);
 }else if(!strncmp(command,"POLE ",5)){
  char* second=strchr(command+5,' ');double fn,zeta;
  if(!second){Serial.println("ERROR,POLE");return;}*second=0;
  if(!parseNumber(command+5,fn)||!parseNumber(second+1,zeta)){Serial.println("ERROR,POLE");return;}
  DitherConfig c=config;c.naturalFrequencyHz=fn;c.zeta=zeta;c.directGains=false;c.gains=calculatePDGains(fn,zeta);
  if(!validConfig(c)){Serial.println("ERROR,CONFIG_RANGE");return;}config=c;
 }else if(!strncmp(command,"WAVE ",5)){
  if(!strcmp(command+5,"SQUARE"))config.wave=DitherWave::SQUARE;
  else if(!strcmp(command+5,"SINE"))config.wave=DitherWave::SINE;
  else{Serial.println("ERROR,WAVE");return;}
 }else{
  char* space=strchr(command,' ');double value;
  if(!space||!parseNumber(space+1,value)){Serial.println("ERROR,COMMAND");return;}
  *space=0;DitherConfig candidate=config;
  if(!strcmp(command,"AMP")){if(value<1||value>32767||value!=floor(value)){Serial.println("ERROR,AMPLITUDE");return;}candidate.amplitudeSteps=uint16_t(value);}
  else if(!strcmp(command,"FREQ"))candidate.frequencyHz=value;
  else if(!strcmp(command,"FN")){candidate.naturalFrequencyHz=value;candidate.directGains=false;candidate.gains=calculatePDGains(value,candidate.zeta);}
  else if(!strcmp(command,"ZETA")){candidate.zeta=value;candidate.directGains=false;candidate.gains=calculatePDGains(candidate.naturalFrequencyHz,value);}
  else if(!strcmp(command,"KP_SCALE"))candidate.kp_scale=value;
  else if(!strcmp(command,"KD_SCALE"))candidate.kd_scale=value;
  else if(!strcmp(command,"KP")){candidate.directGains=true;candidate.gains.kp=value;}
  else if(!strcmp(command,"KD")){candidate.directGains=true;candidate.gains.kd=value;}
  else if(!strcmp(command,"DELAY")){
   if(value<0||value*1000>UINT32_MAX||fabs(value*1000-round(value*1000))>1e-6){Serial.println("ERROR,DELAY");return;}
   startDelayMs=uint32_t(llround(value*1000));Serial.println("OK");return;
  }else {Serial.println("ERROR,COMMAND");return;}
  if(!validConfig(candidate)){Serial.println("ERROR,CONFIG_RANGE");return;}config=candidate;
 }
 Serial.println("OK");
}
void normalizeCommand(char* command){
 bool preserveToken=false;
 const char* tokenPrefix="TOKEN ";
 for(size_t i=0;tokenPrefix[i];++i){
  char c=command[i];if(c>='a'&&c<='z')c-=('a'-'A');
  if(c!=tokenPrefix[i])break;
  if(!tokenPrefix[i+1])preserveToken=true;
 }
 for(size_t i=0;command[i];++i){
  if(preserveToken&&i>=6)break;
  if(command[i]>='a'&&command[i]<='z')command[i]-=('a'-'A');
 }
}
void setup(){
 Serial.begin(115200); // USB presence never gates control or initialization.
 if(!NO_MOTOR_TEST)canReady=setupCAN();
 controlTimer.priority(ISR_PRIORITY);timerReady=controlTimer.begin(communicationISR,RX_POLL_PERIOD_US);
 Serial.println("DITHER_TEST,MANUAL,ID2,CAN2");
}
void loop(){
 servicePlotTransport();
 static char command[96];static size_t used=0;static bool overflow=false;
 for(uint32_t n=0;n<64&&Serial.available();++n){
  const char c=Serial.read();
  if(c=='\n'||c=='\r'){
   if(used&&!overflow){command[used]=0;normalizeCommand(command);
    if(operationMode==OperationMode::ACQUISITION&&!experimentActive&&!strncmp(command,"LOG,1,",6)){
     for(size_t i=0;i<used;++i)SDlog::consumeCommandByte(command[i],DitherSDLogger::FIRMWARE_ID,DitherSDLogger::SCHEMA_ID,DitherSDLogger::fetch);
     SDlog::consumeCommandByte('\n',DitherSDLogger::FIRMWARE_ID,DitherSDLogger::SCHEMA_ID,DitherSDLogger::fetch);
    }else handleCommand(command);
   }used=0;overflow=false;
  }else if(!overflow){if(used+1<sizeof(command))command[used++]=c;else overflow=true;}
 }
 if(operationMode==OperationMode::MANUAL)servicePlotter();
 else {DitherSDLogger::service();if(DitherSDLogger::failed()&&experimentActive)sdStopRequested=true;}
 if(!NO_MOTOR_TEST&&canReady)serviceCanErrors();
 reportStoppedRun();reportCommunicationState();serviceIdleCommunication();
}
