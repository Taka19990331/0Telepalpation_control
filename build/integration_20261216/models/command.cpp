// Offline host stubs. Production functions are inserted verbatim by verify_rfob_models.py.
#include <assert.h>
#include <ctype.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "C:/0Telepalpation_control/AK80-Leptrino_exp_sync/firmware/AK80_Leptrino_RFOB_control_v2/rfob_models.h"
#include "C:/0Telepalpation_control/AK80-Leptrino_exp_sync/firmware/AK80_Leptrino_RFOB_control_v2/trans_controller.h"
struct String {
 char text[256]={}; String(const char* s="") { snprintf(text,sizeof(text),"%s",s); }
 size_t length() const { return strlen(text); } const char* c_str() const { return text; }
 char operator[](size_t i) const { return text[i]; }
 bool operator==(const char* s) const { return !strcmp(text,s); }
 bool startsWith(const char* s) const { return !strncmp(text,s,strlen(s)); }
 bool endsWith(const char* s) const { size_t n=strlen(text),m=strlen(s); return n>=m&&!strcmp(text+n-m,s); }
 void trim() { size_t n=strlen(text); while(n&&isspace(text[n-1])) text[--n]=0; size_t a=0;while(isspace(text[a]))++a; memmove(text,text+a,n-a+1); }
 void operator+=(char c) { size_t n=strlen(text);text[n]=c;text[n+1]=0; }
 void toUpperCase() { for(char* p=text;*p;++p)*p=toupper(*p); }
};
struct SerialMock {
 void print(char* s) { print(static_cast<const char*>(s)); }
 char input[256]={};size_t inputAt=0;
 void feed(const char* s){snprintf(input,sizeof(input),"%s",s);inputAt=0;}
 int available(){return input[inputAt]!=0;} char read(){return input[inputAt++];}
 char output[32768]={}; void print(const char* s) { strncat(output,s,sizeof(output)-strlen(output)-1); }
 template<class T> void print(T v,int=0) { char b[100];snprintf(b,sizeof(b),"%.9g",double(v)); print(b); }
 template<class T> void println(T v) { print(v);print("\n"); } void println() { print("\n"); }
 void clear() { output[0]=0; }
} Serial;
uint32_t clockUs=123456; uint32_t micros() {return clockUs;}
void noInterrupts() {} void interrupts() {}
enum class OperationMode:uint8_t { NONE,ACQUISITION,MANUAL };
OperationMode operationMode=OperationMode::NONE;
bool controlSessionActive(){return operationMode!=OperationMode::NONE;}
enum RunState:uint32_t { IDLE,WAIT_FEEDBACK,AVERAGING,RUNNING,STOPPING,STOPPED };
RunState runState=IDLE;
constexpr uint32_t COMPLETE=0,NONFINITE_CONTROL=1,USER_ABORT=2;
constexpr bool NO_MOTOR_TEST=false,IS_60=false;
constexpr int HEX=16;
constexpr float INITIAL_KR=.5f,TORQUE_LIMIT_NM=7.5f;
constexpr uint32_t STOP_TIMEOUT_US=100000,COMMAND_IDLE_TIMEOUT_US=150000,STOP_FAILED=3;
uint32_t stopStartedUs=0,txFailPoint=0,txFailDetail=0,canErrorSource=0,canErrorSnapshot=0,canFaultState=0;
uint32_t canErrorEvents=0,canAckErrorEvents=0,canTxErrorCount=0,canRxErrorCount=0,rxSeenCount=0,rxValidCount=0,rxRejectedCount=0,rxBudgetHits=0;
uint32_t communicationFailure=0,nextCommunicationAttemptMs=0;
constexpr uint32_t COMM_FAILURE_RUN_FINISHED=7;
bool communicationProbing=false,communicationRetryRequested=false,chirpStartReport=false;
uint32_t millis(){return clockUs/1000;}
bool transmitOK=true;struct CanMock{int getTXQueueCount(){return 0;}}MotorCan;
bool sendTorque(float,float,bool){return transmitOK;}bool sendSpecial(int,bool){return transmitOK;}
void serviceCanErrors(){}void reportCommunicationState(){}void serviceIdleCommunication(){}
namespace SDlog { template<class T> bool consumeCommandByte(char,const char*,const char*,T){return false;} }

bool timerReady=true,restartLocked=false,communicationOnline=true,canReady=true,backdriveAcquisition=false;
bool manualFeedback=false,acqFeedback=false,startRequested=false,userStopRequested=false,endRequested=false;
bool krConfigured=false,feedbackConfigured=false;
float manualKr=.5f,acqKr=.5f,previousControlTorque=0;

float sessionStartPositionRad=0,lastTauExtHatNm=0,lastVelocityHatRadS=0,lastFrictionHatNm=0,lastUnlimitedTorqueNm=0,lastRequestedTorqueNm=0,lastMitTorqueNm=0;
bool lastTorqueSaturated=false,lastTorqueSlewLimited=false,haveBackdriveSample=false;
uint32_t lastKeepaliveUs=0,status=0,stopFlags=0,stopStage=0,rxFault=0,completedChirps=0;
uint32_t estimatorCalls=0,estimatorMaxUs=0,estimatorFaults=0,controlCalls=0,controlMaxUs=0,controlOverruns=0,backdriveControlCycles=0,firstSampleTimestampUs=0,lastSampleTimestampUs=0;
uint64_t estimatorTotalUs=0,controlTotalUs=0;
struct Feedback { float positionRad=0,speedRadS=0,torqueEstimateNm=0;uint32_t rxUs=0,sequence=1; } feedback;
struct Estimator { int resets=0,calls=0;void reset(){++resets;calls=0;} EstimatorOutput update(float,float,float){++calls;return {1,2,3,false};} } estimator,legacyEstimator;
TransController transController;
constexpr float CONTROL_TORQUE_LIMIT_NM=7.5f,CONTROL_SLEW_NM_S=0,CONTROL_VELOCITY_LIMIT=0,CONTROL_POSITION_LIMIT=0;
constexpr uint32_t GAIN_RAMP_MS=1000,KEEPALIVE_TIMEOUT_MS=2000,MANUAL_LIMIT_MS=0,MANUAL_FEEDBACK_LIMIT_MS=0,FEEDBACK_TIMEOUT_US=20000,MAX_CONTROL_GAP_US=2000;
const char* MOTOR_SELECT="80B";const int CAN_PORT_NUMBER=2,MOTOR_ID=2;
bool controlling(){return runState==RUNNING||runState==AVERAGING;}
namespace BackdriveSDLogger {
 constexpr const char* FIRMWARE_ID="AK80_Leptrino_RFOB_control_v2";constexpr const char* SCHEMA_ID="RFOB002";
 void fetch(){}void service(){}
 uint32_t attempted(){return 100;}uint32_t recorded(){return 100;}const char* finalFilenameSaved(){return "TEST.bin";}
 bool recording=false,ready=true,save=true;int stops=0;
 bool isRecording(){return recording;} bool begin(){return ready;}
 bool beginLog(uint32_t,uint32_t){recording=save;return save;}
 uint32_t getRtcEpoch(){return 0;} uint32_t dropped(){return 0;}
 bool stop(uint32_t,uint32_t){++stops;recording=false;return true;}
}
constexpr float POSITION_WRAP_RANGE_RAD=25.0f;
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

void requestControlStop(bool fault) {
  noInterrupts();
  manualFeedback=false; acqFeedback=false;
  if(fault) transController.faultStop(); else transController.setFeedback(false);
  previousControlTorque=0; endRequested=false;
  if(controlSessionActive() && runState!=STOPPED) {
    if(runState==IDLE) { startRequested=false; status=USER_ABORT; stopFlags=15; runState=STOPPED; }
    else { startRequested=false; userStopRequested=true; }
  }
  interrupts();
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
    if(command=="MANUAL_START" && krConfigured && operationMode==OperationMode::NONE) manualKr=acqKr;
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
    if(command=="X" && operationMode!=OperationMode::MANUAL) { Serial.println("ERROR,NO_MANUAL_SESSION"); return; }
    if(!controlSessionActive()) { Serial.println("ERROR,NO_CONTROL_SESSION"); return; }
    requestControlStop(false);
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
    requestControlStop(true);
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

EstimatorOutput runSelected(const Feedback& fb) { const EstimatorOutput estimate=selectedRFOBModel==RFOBModel::LEGACY_STRIBECK
        ? adaptEstimate(legacyEstimator.update(fb.positionRad,fb.speedRadS,fb.torqueEstimateNm))
        : adaptEstimate(estimator.update(fb.positionRad,fb.speedRadS,fb.torqueEstimateNm)); return estimate; }
static void command(const char* text,const char* expected) {
 Serial.clear();handleCommand(String(text));assert(strstr(Serial.output,expected));
}
static void idle() {
 operationMode=OperationMode::NONE;runState=IDLE;startRequested=false;BackdriveSDLogger::recording=false;
 manualFeedback=acqFeedback=false;transController.reset();rxFault=COMPLETE;timerReady=canReady=communicationOnline=true;restartLocked=false;
}
int main(){
 assert(unwrapPosition(12.4)>12.39); assert(fabs(unwrapPosition(-12.4)-12.6)<1e-5); assert(fabs(unwrapPosition(12.4)-12.4)<1e-5);
 assert(selectedRFOBModel==RFOBModel::LUGRE_V2_Q2);
 const char* models[]={"LEGACY","LUGRE"}; for(const char* model: models) {
  idle();char text[80];snprintf(text,sizeof(text),"aCq_MoDeL %s",model);command(text,"ACK,ACQ_MODEL");
  int resets=legacyEstimator.resets;
  assert(resets==estimator.resets && !manualFeedback && !acqFeedback);
  for(int i=0;i<100;i++) runSelected(feedback);
  assert((model[0]=='L'&&model[1]=='E') ? legacyEstimator.calls==100&&estimator.calls==0 : estimator.calls==100&&legacyEstimator.calls==0);
  command("ACQ_CONFIG",rfobModelId());assert(strstr(Serial.output,rfobParameterHash()));assert(strstr(Serial.output,rfobEstimatorImplementationId()));
  command("s","MANUAL_ACCEPTED");assert(operationMode==OperationMode::MANUAL && startRequested && !manualFeedback);
  assert(legacyEstimator.resets==resets+1 && estimator.resets==resets+1);
  command("ACQ_MODEL LEGACY","ERROR,NOT_IDLE");assert(legacyEstimator.resets==resets+1);
  runState=RUNNING;command("oN","ACK,ON");assert(manualFeedback&&transController.feedbackEnabled());
  command("kR -2.5","ACK,KR");assert(manualKr==-2.5f&&transController.configuredKr()==-2.5f);
  command("KR NAN","ERROR,INVALID_KR");command("KR INF","ERROR,INVALID_KR");
  command("oFf","ACK,OFF");assert(!manualFeedback&&!transController.feedbackEnabled());
  command("On","ACK,ON");command("x","STOP_REQUEST_ACCEPTED");assert(userStopRequested&&!transController.feedbackEnabled());
  idle();command("manual_START","MANUAL_ACCEPTED");command("stop","STOP_REQUEST_ACCEPTED");assert(runState==STOPPED&&!startRequested);
  idle();command("ACQ_KR -3","ACK,ACQ_KR");command("ACQ_RFOB 1","ACK,ACQ_RFOB");command("INIT_ACQUISITION","ACQUISITION_ACCEPTED");
  assert(operationMode==OperationMode::ACQUISITION&&acqFeedback&&transController.feedbackEnabled());
  runState=RUNNING;command("ACQ_KR 2","ACK,ACQ_KR");assert(acqKr==2);command("ACQ_RFOB 0","ACK,ACQ_RFOB");assert(!acqFeedback);
  command("ACQ_MODEL LUGRE","ERROR,NOT_IDLE");command("ACQ_RFOB 1","ACK,ACQ_RFOB");command("END_ACQUISITION","STOP_REQUEST_ACCEPTED");assert(endRequested&&userStopRequested&&!acqFeedback);
  command("ABORT","ABORT_ACCEPTED");assert(transController.faulted()&&!acqFeedback&&!manualFeedback);
 }
 idle();command("ACQ_MODEL BAD","ERROR,INVALID_MODEL");
 for(int i=1;i<=8;i++) {
  idle();if(i<=5)runState=RunState(i);if(i==6)operationMode=OperationMode::MANUAL;if(i==7)startRequested=true;if(i==8)BackdriveSDLogger::recording=true;
  command("ACQ_MODEL LEGACY","ERROR,NOT_IDLE");
 }
 idle();timerReady=false;command("S","ERROR,NOT_READY");assert(operationMode==OperationMode::NONE);
 idle();krConfigured=feedbackConfigured=true;timerReady=false;int n=BackdriveSDLogger::stops;command("INIT_ACQUISITION","ERROR,NOT_READY");assert(BackdriveSDLogger::stops==n+1&&!BackdriveSDLogger::recording);
 idle();krConfigured=feedbackConfigured=true;BackdriveSDLogger::save=false;command("INIT_ACQUISITION","ERROR,SD_LOG_PREPARE");assert(!controlSessionActive());BackdriveSDLogger::save=true;
 idle();command("S","MANUAL_ACCEPTED");runState=RUNNING;rxFault=1;command("ON","ERROR,NOT_READY");assert(!transController.feedbackEnabled());command("ABORT","ABORT_ACCEPTED");
 idle();command("HELP","ACQ_MODEL");
 idle();Serial.clear();Serial.feed("hElP");loop();assert(!Serial.output[0]);clockUs+=COMMAND_IDLE_TIMEOUT_US;loop();assert(strstr(Serial.output,"ACQ_MODEL"));
 Serial.clear();Serial.feed("aCq_MoDeL LeGaCy\n");loop();assert(strstr(Serial.output,"ACK,ACQ_MODEL"));
 idle();command("ACQ_KR -1.25","ACK,ACQ_KR");command("ACQ_RFOB 1","ACK,ACQ_RFOB");command("INIT_ACQUISITION","ACQUISITION_ACCEPTED");
 runState=RUNNING;command("END_ACQUISITION","STOP_REQUEST_ACCEPTED");beginStop(USER_ABORT,micros());
 serviceStop(micros());serviceStop(micros());serviceStop(micros());assert(runState==STOPPED&&stopFlags==15);
 Serial.clear();reportStoppedRun();assert(strstr(Serial.output,"ACQUISITION_RESULT,NORMAL"));assert(strstr(Serial.output,"FINAL_KR,-1.25"));assert(operationMode==OperationMode::NONE&&runState==IDLE&&!transController.feedbackEnabled());
 idle();command("S","MANUAL_ACCEPTED");runState=RUNNING;command("X","STOP_REQUEST_ACCEPTED");beginStop(USER_ABORT,micros());serviceStop(micros());serviceStop(micros());serviceStop(micros());
 Serial.clear();reportStoppedRun();assert(strstr(Serial.output,"MANUAL_STOPPED"));assert(!controlSessionActive());
 idle();command("S","MANUAL_ACCEPTED");runState=RUNNING;transmitOK=false;beginStop(NONFINITE_CONTROL,micros());clockUs+=STOP_TIMEOUT_US;serviceStop(micros());assert(runState==STOPPED&&restartLocked&&status==NONFINITE_CONTROL);
 Serial.clear();reportStoppedRun();assert(strstr(Serial.output,"STOP_UNCONFIRMED"));assert(!controlSessionActive());command("S","ERROR,NOT_READY");
 puts("PASS: actual firmware command/session functions, both models, reset, aliases/case, busy guards, live settings, start failures, full stop/finalization, stop timeout lock, fault rejection, unwrap, selected-only execution, no-newline serial");
}
