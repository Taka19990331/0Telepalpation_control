#line 1 "C:\\0Telepalpation_control\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync.ino"
/*
 * Dual AK80 RFOB transparency + gravity compensation + tanh friction FF.
 * Teensy 4.1, Jia Mode1 MIT, CAN1/ID1 + CAN2/ID2.
 * 100 us receive polling and 500 us (2 kHz) control/transmit.
 */
#include <Arduino.h>
#include <FlexCAN_T4.h>
#include <IntervalTimer.h>
#include <math.h>
#include <ctype.h>
#include <errno.h>
#include <stdlib.h>
#include <string.h>
#include "controller.h"
#include "sd_logger.h"

#if !defined(ARDUINO_TEENSY41)
#error "Select Teensy 4.1"
#endif

static bool gravityModelValid=false;

constexpr uint8_t MOTOR_ID[2]={1,2};
using Can1Type=FlexCAN_T4<CAN1,RX_SIZE_256,TX_SIZE_16>;
using Can2Type=FlexCAN_T4<CAN2,RX_SIZE_256,TX_SIZE_16>;
static Can1Type can1;
static Can2Type can2;
static IntervalTimer canTimer;

enum RunState : uint8_t { IDLE, RUNNING, FAULT_STATE };
enum FaultReason : uint8_t {
  NO_FAULT=0, TX_FAILED=2, TX_BACKLOG=3, RX_TIMEOUT=6,
  MOTOR_ERROR=7, NUMERIC_FAULT=8, RX_OVERRUN=9,
  CAN_BUS_OFF=10, ISR_OVERRUN=11, TORQUE_LIMIT=12, TIMER_START_FAILED=13
};

struct MotorFeedback {
  uint32_t rxValid=0;
  uint32_t lastRxUs=0;
  uint32_t sequence=0;
  float position=0.0f, velocity=0.0f, torque=0.0f;
  uint8_t motorError=0;
  bool haveRx=false;
};
struct RuntimeSettings {
  bool enabled=ControlConfig::INITIAL_ENABLED;
  float Kr1=ControlConfig::INITIAL_K_R1;
  float Kr2=ControlConfig::INITIAL_K_R2;
  float Kf1=ControlConfig::INITIAL_K_F1;
  float Kf2=ControlConfig::INITIAL_K_F2;
};

static MotorFeedback motor[2];
static ControlAlgorithm::Controller controller[2];
static RuntimeSettings runtime;
static CAN_message_t zeroFrame[2];
static volatile RunState state=IDLE;
static volatile FaultReason faultReason=NO_FAULT;
static volatile int8_t faultMotor=-1;
static bool timerActive=false, timerReady=false;
static uint32_t sessionStartUs=0, gravityStartUs=0;
static volatile uint8_t modeId=0;
static uint8_t expMode[3]={1,2,3};
static uint32_t expCycles[3]={30000,30000,30000};
static volatile uint32_t expCycle=0;
static volatile bool expConfigured=true, expStartRequested=false, expRunning=false, expDone=false;
static volatile bool expLogClosed=true, finalizePending=false;
static volatile bool metadataPending=false;
static uint32_t expEpoch=0;
static uint8_t txDivider=0;
static uint32_t processedSequence[2]={0,0};
static volatile float tauR[2]={0.0f,0.0f};
static volatile float tauG[2]={0.0f,0.0f};
static volatile float tauFriction[2]={0.0f,0.0f};
static volatile float tauCommand[2]={0.0f,0.0f};

// Low-cost counters are updated in the ISR and printed only in loop().
static volatile uint32_t rxSeen[2]={0,0}, rxRejected[2]={0};
static volatile uint32_t txFailures[2]={0}, txBacklogs[2]={0};
static volatile uint32_t rxBudgetHits[2]={0};
static volatile uint32_t isrOverruns=0, isrMaxUs=0;

#line 83 "C:\\0Telepalpation_control\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync.ino"
static uint32_t encodeFloat(float x,float lo,float hi,uint8_t bits);
#line 87 "C:\\0Telepalpation_control\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync.ino"
static float decodeFloat(uint32_t raw,float lo,float hi,uint8_t bits);
#line 90 "C:\\0Telepalpation_control\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync.ino"
static CAN_message_t makeZeroFrame(uint8_t i);
#line 103 "C:\\0Telepalpation_control\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync.ino"
static CAN_message_t makeTorqueFrame(uint8_t i,float torqueNm);
#line 109 "C:\\0Telepalpation_control\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync.ino"
static int writeFrame(uint8_t i,const CAN_message_t &m);
#line 112 "C:\\0Telepalpation_control\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync.ino"
static bool writeChecked(uint8_t i,const CAN_message_t &m);
#line 117 "C:\\0Telepalpation_control\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync.ino"
static uint32_t txQueue(uint8_t i);
#line 120 "C:\\0Telepalpation_control\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync.ino"
static uint32_t esr1(uint8_t i);
#line 121 "C:\\0Telepalpation_control\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync.ino"
static int readFrame(uint8_t i,CAN_message_t &m);
#line 122 "C:\\0Telepalpation_control\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync.ino"
static bool sendSpecial(uint8_t i,uint8_t code);
#line 128 "C:\\0Telepalpation_control\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync.ino"
static bool sendPeriodFrame(uint8_t i,const CAN_message_t &m);
#line 134 "C:\\0Telepalpation_control\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync.ino"
static void setFault(uint8_t i,FaultReason reason);
#line 139 "C:\\0Telepalpation_control\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync.ino"
static void drainIdleMotor(uint8_t i);
#line 144 "C:\\0Telepalpation_control\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync.ino"
static void flushStaleFrames(uint8_t i);
#line 149 "C:\\0Telepalpation_control\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync.ino"
static void parseFeedback(uint8_t i,const CAN_message_t &m,uint32_t now);
#line 164 "C:\\0Telepalpation_control\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync.ino"
static void pollMotor(uint8_t i);
#line 173 "C:\\0Telepalpation_control\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync.ino"
static void checkControlSafety(uint32_t now);
#line 184 "C:\\0Telepalpation_control\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync.ino"
static void timerISR();
#line 295 "C:\\0Telepalpation_control\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync.ino"
static void stopTimer();
#line 298 "C:\\0Telepalpation_control\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync.ino"
static bool startTimer();
#line 305 "C:\\0Telepalpation_control\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync.ino"
static void issueStopFrames();
#line 310 "C:\\0Telepalpation_control\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync.ino"
static const char * faultName(FaultReason reason);
#line 325 "C:\\0Telepalpation_control\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync.ino"
static void finishSession(bool faulted);
#line 340 "C:\\0Telepalpation_control\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync.ino"
static void resetSessionDiagnostics();
#line 349 "C:\\0Telepalpation_control\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync.ino"
static void startZeroMode();
#line 376 "C:\\0Telepalpation_control\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync.ino"
static bool bothFeedbackFresh(uint32_t now);
#line 381 "C:\\0Telepalpation_control\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync.ino"
static void printStatus();
#line 414 "C:\\0Telepalpation_control\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync.ino"
static void processCommand(char *line);
#line 486 "C:\\0Telepalpation_control\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync.ino"
static void writeExperimentMetadata();
#line 502 "C:\\0Telepalpation_control\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync.ino"
static void serviceCanErrors();
#line 510 "C:\\0Telepalpation_control\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync.ino"
void setup();
#line 533 "C:\\0Telepalpation_control\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync.ino"
void loop();
#line 83 "C:\\0Telepalpation_control\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync.ino"
static uint32_t encodeFloat(float x,float lo,float hi,uint8_t bits) {
  x=constrain(x,lo,hi);
  return uint32_t((x-lo)*float((1UL<<bits)-1)/(hi-lo));
}
static float decodeFloat(uint32_t raw,float lo,float hi,uint8_t bits) {
  return float(raw)*(hi-lo)/float((1UL<<bits)-1)+lo;
}
static CAN_message_t makeZeroFrame(uint8_t i) {
  CAN_message_t m{};
  m.id=MOTOR_ID[i]; m.len=8; m.flags.extended=0; m.flags.remote=0;
  const uint16_t p=encodeFloat(0,ControlConfig::POSITION_MIN,ControlConfig::POSITION_MAX,16);
  const uint16_t v=encodeFloat(0,ControlConfig::VELOCITY_MIN,ControlConfig::VELOCITY_MAX,12);
  const uint16_t kp=encodeFloat(0,0,ControlConfig::MIT_KP_MAX,12);
  const uint16_t kd=encodeFloat(0,0,ControlConfig::MIT_KD_MAX,12);
  const uint16_t t=encodeFloat(0,ControlConfig::TORQUE_MIN,ControlConfig::TORQUE_MAX,12);
  m.buf[0]=p>>8; m.buf[1]=p;
  m.buf[2]=v>>4; m.buf[3]=((v&0x0f)<<4)|(kp>>8); m.buf[4]=kp;
  m.buf[5]=kd>>4; m.buf[6]=((kd&0x0f)<<4)|(t>>8); m.buf[7]=t;
  return m;
}
static CAN_message_t makeTorqueFrame(uint8_t i,float torqueNm) {
  CAN_message_t m=zeroFrame[i];
  const uint16_t t=uint16_t(encodeFloat(torqueNm,ControlConfig::TORQUE_MIN,ControlConfig::TORQUE_MAX,12));
  m.buf[6]=(m.buf[6]&0xf0)|(t>>8); m.buf[7]=t&0xff;
  return m;
}
static int writeFrame(uint8_t i,const CAN_message_t &m) {
  return i==0?can1.write(m):can2.write(m);
}
static bool writeChecked(uint8_t i,const CAN_message_t &m) {
  const int result=writeFrame(i,m);
  if(result==1||result==-1) return true;
  ++txFailures[i]; return false;
}
static uint32_t txQueue(uint8_t i) {
  return i==0?can1.getTXQueueCount():can2.getTXQueueCount();
}
static uint32_t esr1(uint8_t i) { return FLEXCANb_ESR1(i==0?CAN1:CAN2); }
static int readFrame(uint8_t i,CAN_message_t &m) { return i==0?can1.read(m):can2.read(m); }
static bool sendSpecial(uint8_t i,uint8_t code) {
  CAN_message_t m{}; m.id=MOTOR_ID[i]; m.len=8;
  for(uint8_t j=0;j<7;++j) m.buf[j]=0xff;
  m.buf[7]=code; // Jia MIT ENTER=0xFC, EXIT=0xFD
  return writeChecked(i,m);
}
static bool sendPeriodFrame(uint8_t i,const CAN_message_t &m) {
  const int result=writeFrame(i,m);
  if(result!=1&&result!=-1) { ++txFailures[i]; return false; }
  if(txQueue(i)>=ControlConfig::TX_QUEUE_FAULT_COUNT) { ++txBacklogs[i]; return false; }
  return true;
}
static void setFault(uint8_t i,FaultReason reason) {
  if(state==IDLE||state==FAULT_STATE) return;
  faultMotor=int8_t(i); faultReason=reason;
  state=FAULT_STATE; // Suppress all further nonzero TX immediately.
}
static void drainIdleMotor(uint8_t i) {
  for(uint8_t n=0;n<ControlConfig::RX_BUDGET_PER_POLL;++n) {
    CAN_message_t m{}; if(!readFrame(i,m)) break;
  }
}
static void flushStaleFrames(uint8_t i) {
  // Timer is stopped while starting. Drain the hardware FIFO so no prior
  // session feedback is mistaken for the first sample in this session.
  for(uint16_t n=0;n<256;++n) { CAN_message_t m{}; if(!readFrame(i,m)) break; }
}
static void parseFeedback(uint8_t i,const CAN_message_t &m,uint32_t now) {
  ++rxSeen[i];
  if(m.flags.overrun) { setFault(i,RX_OVERRUN); return; }
  if(m.flags.extended||m.flags.remote||m.len<6||m.len>8) { ++rxRejected[i]; return; }
  // Jia firmware may return its node ID in the CAN ID or in payload byte 0.
  if(m.id!=MOTOR_ID[i]&&m.buf[0]!=MOTOR_ID[i]) { ++rxRejected[i]; return; }
  MotorFeedback &d=motor[i];
  d.position=decodeFloat((uint32_t(m.buf[1])<<8)|m.buf[2],ControlConfig::POSITION_MIN,ControlConfig::POSITION_MAX,16);
  d.velocity=decodeFloat((uint32_t(m.buf[3])<<4)|(m.buf[4]>>4),ControlConfig::VELOCITY_MIN,ControlConfig::VELOCITY_MAX,12);
  d.torque=decodeFloat(((uint32_t(m.buf[4])&0x0f)<<8)|m.buf[5],ControlConfig::TORQUE_MIN,ControlConfig::TORQUE_MAX,12);
  d.motorError=m.len>=8?m.buf[7]:0;
  d.lastRxUs=now; d.haveRx=true; ++d.rxValid; ++d.sequence;
  if(d.motorError) setFault(i,MOTOR_ERROR);
  else if(!isfinite(d.position)||!isfinite(d.velocity)||!isfinite(d.torque)) setFault(i,NUMERIC_FAULT);
}
static void pollMotor(uint8_t i) {
  uint8_t count=0;
  for(;count<ControlConfig::RX_BUDGET_PER_POLL;++count) {
    CAN_message_t m{}; if(!readFrame(i,m)) break;
    parseFeedback(i,m,micros());
    if(state==FAULT_STATE) break;
  }
  if(count==ControlConfig::RX_BUDGET_PER_POLL) ++rxBudgetHits[i];
}
static void checkControlSafety(uint32_t now) {
  for(uint8_t i=0;i<2&&state==RUNNING;++i) {
    if(FLEXCAN_ESR_get_fault_code(esr1(i))==CAN_ERROR_BUS_OFF) { setFault(i,CAN_BUS_OFF); return; }
    const MotorFeedback &d=motor[i];
    if(!d.haveRx) {
      if(uint32_t(now-sessionStartUs)>ControlConfig::INITIAL_RX_TIMEOUT_US) setFault(i,RX_TIMEOUT);
    } else if(uint32_t(now-d.lastRxUs)>ControlConfig::RX_MAX_AGE_US) {
      setFault(i,RX_TIMEOUT);
    }
  }
}
static void timerISR() {
  const uint32_t tStart=micros();
  if(state==IDLE||state==FAULT_STATE) {
    drainIdleMotor(0); drainIdleMotor(1); return;
  }
  pollMotor(0);
  if(state==RUNNING) pollMotor(1);
  if(state==RUNNING&&++txDivider>=ControlConfig::CONTROL_PERIOD_US/ControlConfig::RX_POLL_PERIOD_US) {
    txDivider=0;
    const uint32_t now=micros();
    checkControlSafety(now);
    if(state==RUNNING) {
      if(expStartRequested) {
        expStartRequested=false; expRunning=true; expDone=false; expLogClosed=false; expCycle=0;
        modeId=expMode[0];
        const ControlConfig::ModeGains gains=modeId==1?ControlConfig::GRAVITY_ONLY:(modeId==2?ControlConfig::GRAVITY_FF:ControlConfig::FULL_CONTROL);
        runtime.Kr1=gains.kr1; runtime.Kr2=gains.kr2; runtime.Kf1=gains.kf1; runtime.Kf2=gains.kf2;
        if(!SDLogger::arm(now,expEpoch)) { expRunning=false; expDone=true; expLogClosed=true; setFault(0,TX_FAILED); }
        else metadataPending=true;
      }
      if(expRunning) {
        uint32_t offset=0; uint8_t index=0;
        while(index<3 && expCycle>=offset+expCycles[index]) { offset+=expCycles[index]; ++index; }
        if(index>=3) {
          expRunning=false; expDone=true; finalizePending=true; modeId=expMode[2];
          const ControlConfig::ModeGains gains=modeId==1?ControlConfig::GRAVITY_ONLY:(modeId==2?ControlConfig::GRAVITY_FF:ControlConfig::FULL_CONTROL);
          runtime.Kr1=gains.kr1; runtime.Kr2=gains.kr2; runtime.Kf1=gains.kf1; runtime.Kf2=gains.kf2;
          SDLogger::requestStop();
        } else {
          const uint8_t nextMode=expMode[index];
          if(nextMode!=modeId) {
            modeId=nextMode;
            const ControlConfig::ModeGains gains=modeId==1?ControlConfig::GRAVITY_ONLY:(modeId==2?ControlConfig::GRAVITY_FF:ControlConfig::FULL_CONTROL);
            runtime.Kr1=gains.kr1; runtime.Kr2=gains.kr2; runtime.Kf1=gains.kf1; runtime.Kf2=gains.kf2;
          }
        }
      }
      // Startup remains zero-torque until both axes have fresh feedback.
      if(!motor[0].haveRx||!motor[1].haveRx) {
        const bool ok1=sendPeriodFrame(0,zeroFrame[0]);
        const bool ok2=sendPeriodFrame(1,zeroFrame[1]);
        if(!ok1) setFault(0,txBacklogs[0]?TX_BACKLOG:TX_FAILED);
        if(!ok2&&state==RUNNING) setFault(1,txBacklogs[1]?TX_BACKLOG:TX_FAILED);
      } else {
        float gravity[2]={0.0f,0.0f};
        if(!ControlAlgorithm::gravityModel(motor[0].position,motor[1].position,gravity[0],gravity[1]))
          setFault(0,NUMERIC_FAULT);
        for(uint8_t i=0;i<2&&state==RUNNING;++i) {
          if(motor[i].sequence!=processedSequence[i]) {
            controller[i].update(i,motor[i].velocity,motor[i].torque,gravity[i]);
            processedSequence[i]=motor[i].sequence;
            if(controller[i].faulted()) setFault(i,NUMERIC_FAULT);
          }
        }
        if(state==RUNNING) {
          const float ramp=runtime.enabled
            ? ControlAlgorithm::gravityRamp(uint32_t(now-gravityStartUs)) : 0.0f;
          for(uint8_t i=0;i<2;++i) {
            const float kr=i==0?runtime.Kr1:runtime.Kr2;
            const float rbTorque=controller[i].command(runtime.enabled,kr);
            const float kf= i==0 ? runtime.Kf1 : runtime.Kf2;
            const ControlAlgorithm::TorqueComponents components=ControlAlgorithm::calculateCommand(
              runtime.enabled,rbTorque,kf,gravity[i],ramp,
              ControlAlgorithm::tanhFriction(i,motor[i].velocity));
            tauR[i]=components.tauR;
            tauG[i]=components.tauG;
            tauFriction[i]=components.tauFriction;
            tauCommand[i]=components.tauCommand;
            if(controller[i].faulted()) { setFault(i,NUMERIC_FAULT); break; }
            if(!isfinite(tauCommand[i])||fabsf(tauCommand[i])>ControlConfig::MAX_ABS_COMMAND_TORQUE_NM) {
              setFault(i,TORQUE_LIMIT); break;
            }
          }
        }
        if(state==RUNNING) {
          const bool ok1=sendPeriodFrame(0,makeTorqueFrame(0,tauCommand[0]));
          const bool ok2=sendPeriodFrame(1,makeTorqueFrame(1,tauCommand[1]));
          if(!ok1) setFault(0,txBacklogs[0]?TX_BACKLOG:TX_FAILED);
          if(!ok2&&state==RUNNING) setFault(1,txBacklogs[1]?TX_BACKLOG:TX_FAILED);
          if(SDLogger::isRecording()) {
            SDLogger::LogSample sample{};
            sample.timestampUs=now;
            for(uint8_t i=0;i<2;++i) {
              auto& dst=sample.motor[i];
              dst.position=motor[i].position; dst.velocity=motor[i].velocity; dst.torqueFeedback=motor[i].torque;
              dst.rfobExternal=controller[i].signals.external; dst.rfobFriction=controller[i].signals.friction; dst.rfobGravity=controller[i].signals.gravity;
              dst.tauR=tauR[i]; dst.tauG=tauG[i]; dst.tauFriction=tauFriction[i]; dst.tauCommand=tauCommand[i]; dst.torqueBias=controller[i].torqueBias;
              dst.rxSequence=motor[i].sequence; dst.rxAgeUs=motor[i].haveRx?uint32_t(now-motor[i].lastRxUs):UINT32_MAX;
            }
            sample.kr1=runtime.Kr1; sample.kr2=runtime.Kr2; sample.kf1=runtime.Kf1; sample.kf2=runtime.Kf2;
            sample.enabled=runtime.enabled?1:0; sample.runState=uint8_t(state); sample.faultReason=uint8_t(faultReason); sample.flags=0;
            sample.modeId=modeId;
            if(motor[0].haveRx) sample.flags|=1u<<0;
            if(motor[1].haveRx) sample.flags|=1u<<1;
            if(controller[0].signals.saturated) sample.flags|=1u<<2;
            if(controller[1].signals.saturated) sample.flags|=1u<<3;
            if(ok1) sample.flags|=1u<<4;
            if(ok2) sample.flags|=1u<<5;
            SDLogger::push(sample);
          }
          if(expRunning) { ++expCycle; if(expCycle>=expCycles[0]+expCycles[1]+expCycles[2]) { expRunning=false; expDone=true; finalizePending=true; SDLogger::requestStop(); } }
        }
      }
    }
  }
  const uint32_t duration=micros()-tStart;
  if(duration>isrMaxUs) isrMaxUs=duration;
  if(state==RUNNING&&duration>ControlConfig::RX_POLL_PERIOD_US) {
    ++isrOverruns; setFault(0,ISR_OVERRUN);
  }
}
static void stopTimer() {
  if(timerActive) { canTimer.end(); timerActive=false; }
}
static bool startTimer() {
  if(timerActive) return true;
  canTimer.priority(ControlConfig::ISR_PRIORITY);
  timerActive=canTimer.begin(timerISR,ControlConfig::RX_POLL_PERIOD_US);
  timerReady=timerActive;
  return timerActive;
}
static void issueStopFrames() {
  // Same best-effort sequence as the working Jia dither program: zero, then EXIT.
  for(uint8_t i=0;i<2;++i) (void)writeChecked(i,zeroFrame[i]);
  for(uint8_t i=0;i<2;++i) (void)sendSpecial(i,0xfd);
}
static const char *faultName(FaultReason reason) {
  switch(reason) {
    case TX_FAILED: return "TX_FAILED";
    case TX_BACKLOG: return "TX_BACKLOG";
    case RX_TIMEOUT: return "RX_TIMEOUT";
    case MOTOR_ERROR: return "MOTOR_ERROR";
    case NUMERIC_FAULT: return "NUMERIC_FAULT";
    case RX_OVERRUN: return "RX_OVERRUN";
    case CAN_BUS_OFF: return "BUS_OFF";
    case ISR_OVERRUN: return "ISR_OVERRUN";
    case TORQUE_LIMIT: return "TORQUE_LIMIT";
    case TIMER_START_FAILED: return "TIMER_START_FAILED";
    default: return "NONE";
  }
}
static void finishSession(bool faulted) {
  const RunState oldState=state;
  if(oldState==IDLE) { SDLogger::stop(uint32_t(faultReason),micros()); return; }
  const FaultReason reason=faultReason;
  const int8_t failedMotor=faultMotor;
  const uint32_t stopTimestampUs=micros();
  state=IDLE; runtime.enabled=false;
  stopTimer(); issueStopFrames();
  SDLogger::stop(uint32_t(reason),stopTimestampUs);
  for(uint8_t i=0;i<2;++i) { controller[i].zeroOutput(); tauR[i]=tauG[i]=tauFriction[i]=tauCommand[i]=0.0f; }
  if(faulted) {
    Serial.print("FAULT,M"); Serial.print(failedMotor+1); Serial.print(','); Serial.println(faultName(reason));
  } else Serial.println("STOPPED,MANUAL");
  if(!startTimer()) { faultReason=TIMER_START_FAILED; Serial.println("FAULT,TIMER_START_FAILED"); }
}
static void resetSessionDiagnostics() {
  for(uint8_t i=0;i<2;++i) {
    motor[i]=MotorFeedback{}; processedSequence[i]=0;
    rxSeen[i]=rxRejected[i]=txFailures[i]=txBacklogs[i]=rxBudgetHits[i]=0;
    controller[i].resetObserver(); tauR[i]=tauG[i]=tauFriction[i]=tauCommand[i]=0.0f;
  }
  isrOverruns=0; isrMaxUs=0; txDivider=0;
  faultReason=NO_FAULT; faultMotor=-1;
}
static void startZeroMode() {
  if(state!=IDLE) { Serial.println("REJECT,ALREADY_ACTIVE"); return; }
  if(!timerReady) { Serial.println("ERROR,TIMER_NOT_READY"); return; }
  (void)SDLogger::prepare();
  stopTimer();
  resetSessionDiagnostics(); runtime.enabled=ControlConfig::INITIAL_ENABLED;
  runtime.Kr1=ControlConfig::INITIAL_K_R1;
  runtime.Kr2=ControlConfig::INITIAL_K_R2;
  runtime.Kf1=ControlConfig::INITIAL_K_F1; runtime.Kf2=ControlConfig::INITIAL_K_F2;
  flushStaleFrames(0); flushStaleFrames(1);
  sessionStartUs=micros();
  // Always attempt ENTER on both buses, as in the working dither sketch.
  const bool enable1=sendSpecial(0,0xfc);
  const bool enable2=sendSpecial(1,0xfc);
  if(!enable1||!enable2) {
    issueStopFrames();
    faultReason=TX_FAILED; faultMotor=enable1?1:0;
    Serial.println("FAULT,MIT_ENABLE_TX_FAILED");
    if(!startTimer()) { faultReason=TIMER_START_FAILED; Serial.println("FAULT,TIMER_START_FAILED"); }
    return;
  }
  state=RUNNING;
  if(!startTimer()) {
    state=IDLE; faultReason=TIMER_START_FAILED; issueStopFrames(); Serial.println("FAULT,TIMER_START_FAILED"); return;
  }
  Serial.println("ZERO_STARTED,USE_ON_TO_ENABLE_TRANS_CONTROL");
}
static bool bothFeedbackFresh(uint32_t now) {
  for(uint8_t i=0;i<2;++i)
    if(!motor[i].haveRx||uint32_t(now-motor[i].lastRxUs)>ControlConfig::RX_MAX_AGE_US) return false;
  return true;
}
static void printStatus() {
  noInterrupts();
  const RunState current=state; const FaultReason reason=faultReason; const int8_t failedMotor=faultMotor;
  const uint32_t now=micros();
  const uint32_t rx0=motor[0].rxValid,rx1=motor[1].rxValid;
  const uint32_t age0=motor[0].haveRx?uint32_t(now-motor[0].lastRxUs):UINT32_MAX;
  const uint32_t age1=motor[1].haveRx?uint32_t(now-motor[1].lastRxUs):UINT32_MAX;
  const uint32_t seen0=rxSeen[0],seen1=rxSeen[1],rej0=rxRejected[0],rej1=rxRejected[1];
  const uint32_t txf0=txFailures[0],txf1=txFailures[1],txb0=txBacklogs[0],txb1=txBacklogs[1];
  const uint32_t budget0=rxBudgetHits[0],budget1=rxBudgetHits[1],overruns=isrOverruns,maxUs=isrMaxUs;
  const float r0=tauR[0],r1=tauR[1],g0=tauG[0],g1=tauG[1];
  const float f0=tauFriction[0],f1=tauFriction[1],c0=tauCommand[0],c1=tauCommand[1];
  const float kr1=runtime.Kr1,kr2=runtime.Kr2,kf1=runtime.Kf1,kf2=runtime.Kf2;
  const bool enabled=runtime.enabled;
  interrupts();
  Serial.print("STATUS,ON,");Serial.print(enabled?1:0);
  Serial.print(",RUNNING,");Serial.print(current==RUNNING?1:0);
  Serial.print(",FAULT,");Serial.print(unsigned(reason));Serial.print(',');Serial.print(faultName(reason));
  Serial.print(",FAULT_MOTOR,");if(failedMotor<0)Serial.print("NONE");else Serial.print(unsigned(failedMotor)+1);
  Serial.print(",M1_RX_OK,");Serial.print(rx0);Serial.print(",M1_RX_SEEN,");Serial.print(seen0);
  Serial.print(",M1_RX_REJECT,");Serial.print(rej0);Serial.print(",M1_AGE_US,");if(age0==UINT32_MAX)Serial.print("NEVER");else Serial.print(age0);
  Serial.print(",M2_RX_OK,");Serial.print(rx1);Serial.print(",M2_RX_SEEN,");Serial.print(seen1);
  Serial.print(",M2_RX_REJECT,");Serial.print(rej1);Serial.print(",M2_AGE_US,");if(age1==UINT32_MAX)Serial.print("NEVER");else Serial.print(age1);
  Serial.print(",M1_TX_FAIL,");Serial.print(txf0);Serial.print(",M2_TX_FAIL,");Serial.print(txf1);
  Serial.print(",M1_TX_BACKLOG,");Serial.print(txb0);Serial.print(",M2_TX_BACKLOG,");Serial.print(txb1);
  Serial.print(",M1_RX_BUDGET_HIT,");Serial.print(budget0);Serial.print(",M2_RX_BUDGET_HIT,");Serial.print(budget1);
  Serial.print(",ISR_MAX_US,");Serial.print(maxUs);Serial.print(",ISR_OVERRUNS,");Serial.print(overruns);
  Serial.print(",M1_RFOB,");Serial.print(r0,6);Serial.print(",M1_GRAVITY,");Serial.print(g0,6);Serial.print(",M1_CMD,");Serial.print(c0,6);
  Serial.print(",M1_KR,");Serial.print(kr1,4);Serial.print(",M1_TANH_FF,");Serial.print(f0,6);Serial.print(",KF1,");Serial.print(kf1,4);
  Serial.print(",M2_RFOB,");Serial.print(r1,6);Serial.print(",M2_GRAVITY,");Serial.print(g1,6);
  Serial.print(",M2_KR,");Serial.print(kr2,4);Serial.print(",M2_TANH_FF,");Serial.print(f1,6);Serial.print(",KF2,");Serial.print(kf2,4);Serial.print(",M2_CMD,");Serial.println(c1,6);
  Serial.print("EXP,CONFIGURED,");Serial.print(expConfigured?1:0);Serial.print(",RUNNING,");Serial.print(expRunning?1:0);Serial.print(",DONE,");Serial.print(expDone&&expLogClosed?1:0);Serial.print(",CYCLE,");Serial.print(expCycle);Serial.print(",MODE,");Serial.println(modeId);
}
static void processCommand(char *line) {
  while(isspace((unsigned char)*line)) ++line;
  char *endLine=line+strlen(line); while(endLine>line&&isspace((unsigned char)endLine[-1])) *--endLine=0;
  for(char *p=line;*p;++p) *p=char(toupper((unsigned char)*p));
  if(!strcmp(line,"S")) startZeroMode();
  else if(!strcmp(line,"STATUS")) printStatus();
  else if(!strncmp(line,"EXP_CONFIG,",11)) {
    if(expRunning||expStartRequested||runtime.Kr1!=0.0f||runtime.Kr2!=0.0f||runtime.Kf1!=0.0f||runtime.Kf2!=0.0f) { Serial.println("EXP,ERROR,STATE"); return; }
    uint8_t modes[3]; uint32_t cycles[3]; char *p=line+11;
    for(uint8_t i=0;i<3;++i) {
      char *colon=strchr(p,':'); if(!colon) { Serial.println("EXP,ERROR,FORMAT"); return; }
      *colon=0; char *end=nullptr; long id=strtol(p,&end,10); if(!end||*end||id<1||id>3) { Serial.println("EXP,ERROR,MODE"); return; }
      p=colon+1; char *comma=i<2?strchr(p,','):nullptr; if(i<2&&!comma) { Serial.println("EXP,ERROR,FORMAT"); return; } if(comma)*comma=0;
      unsigned long count=strtoul(p,&end,10); if(!end||*end||count==0||count>3600000UL) { Serial.println("EXP,ERROR,CYCLES"); return; }
      modes[i]=uint8_t(id); cycles[i]=uint32_t(count); if(comma)p=comma+1; else p=end;
    }
    if(*p) { Serial.println("EXP,ERROR,FORMAT"); return; }
    for(uint8_t i=0;i<3;++i) { expMode[i]=modes[i]; expCycles[i]=cycles[i]; }
    expConfigured=true; expDone=false; expLogClosed=true; Serial.print("EXP,CONFIGURED,1,TOTAL,");Serial.println(expCycles[0]+expCycles[1]+expCycles[2]);
  }
  else if(!strcmp(line,"EXP_START")) {
    const uint32_t now=micros();
    if(!expConfigured||state!=RUNNING||!runtime.enabled||expRunning||expStartRequested||expDone||!bothFeedbackFresh(now)) Serial.println("EXP,ERROR,STATE");
    else { expEpoch=SDLogger::getRtcEpoch(); expStartRequested=true; Serial.println("EXP,START_ACCEPTED"); }
  }
  else if(!strcmp(line,"EXP_STATUS")) { Serial.print("EXP,CONFIGURED,");Serial.print(expConfigured?1:0);Serial.print(",RUNNING,");Serial.print(expRunning?1:0);Serial.print(",DONE,");Serial.print(expDone&&expLogClosed?1:0);Serial.print(",CYCLE,");Serial.print(expCycle);Serial.print(",MODE,");Serial.println(modeId); }
  else if(!strcmp(line,"ON")) {
    noInterrupts();
    const bool allowed=state==RUNNING&&faultReason==NO_FAULT&&gravityModelValid&&controller[0].ready()&&controller[1].ready()&&bothFeedbackFresh(micros());
    if(allowed) {
      runtime.enabled=true; gravityStartUs=micros(); modeId=0;
    }
    interrupts();
    if(!allowed) Serial.println("ERROR,ON requires fresh feedback from both motors; send S and wait");
    else Serial.println("CONTROL,ON");
  } else if(!strcmp(line,"OFF")) {
    if(expRunning||expStartRequested) { Serial.println("ERROR,experiment active"); return; }
    bool zeroOk1=true,zeroOk2=true;
    noInterrupts(); runtime.enabled=false;
    for(uint8_t i=0;i<2;++i) { controller[i].zeroOutput(); tauR[i]=tauG[i]=tauFriction[i]=tauCommand[i]=0.0f; }
    if(state==RUNNING) { zeroOk1=writeChecked(0,zeroFrame[0]); zeroOk2=writeChecked(1,zeroFrame[1]); }
    interrupts();
    if(!zeroOk1||!zeroOk2) { noInterrupts(); setFault(!zeroOk1?0:1,TX_FAILED); interrupts(); }
  } else if(!strcmp(line,"X")) {
    const bool wasFault=state==FAULT_STATE; finishSession(wasFault);
  } else if(!strcmp(line,"BIAS")) {
    noInterrupts();
    const uint32_t now=micros();
    const bool allowed=state==RUNNING&&!runtime.enabled&&faultReason==NO_FAULT&&bothFeedbackFresh(now)&&
      fabsf(motor[0].velocity)<ControlConfig::BIAS_STATIONARY_SPEED&&fabsf(motor[1].velocity)<ControlConfig::BIAS_STATIONARY_SPEED;
    if(allowed) for(uint8_t i=0;i<2;++i) { controller[i].torqueBias=motor[i].torque; controller[i].resetObserver(); processedSequence[i]=motor[i].sequence; }
    interrupts();
    if(!allowed) Serial.println("ERROR,BIAS requires healthy OFF stationary feedback on both motors");
  } else if((!strncmp(line,"KF1",3)||!strncmp(line,"KF2",3))&&isspace((unsigned char)line[3])) {
    char *end=nullptr; errno=0; const float value=strtof(line+4,&end);
    while(end&&isspace((unsigned char)*end)) ++end;
    if(end==line+4||!end||*end||errno==ERANGE||!isfinite(value)) { Serial.println("ERROR,finite gain required"); return; }
    noInterrupts(); if(line[2]=='1') runtime.Kf1=value; else runtime.Kf2=value; interrupts();
  } else if(((!strncmp(line,"KR1",3)||!strncmp(line,"KR2",3))&&isspace((unsigned char)line[3]))||
            (!strncmp(line,"KR",2)&&isspace((unsigned char)line[2]))) {
    const bool perMotor=line[2]=='1'||line[2]=='2';
    const uint8_t motorIndex=perMotor?uint8_t(line[2]-'1'):0;
    char *end=nullptr; errno=0; const float value=strtof(line+(perMotor?4:3),&end);
    while(end&&isspace((unsigned char)*end)) ++end;
    if(end==line+(perMotor?4:3)||!end||*end||errno==ERANGE||!isfinite(value)) { Serial.println("ERROR,finite gain required"); return; }
    noInterrupts();
    if(!perMotor||motorIndex==0) runtime.Kr1=value;
    if(!perMotor||motorIndex==1) runtime.Kr2=value;
    interrupts();
  } else Serial.println("COMMANDS,S,ON,OFF,KR,KR1,KR2,KF1,KF2,BIAS,STATUS,X,EXP_CONFIG,EXP_START,EXP_STATUS");
}
/* metadata is emitted by loop after the ISR arms the log */
static void writeExperimentMetadata() {
  SDLogger::LogMetadata metadata{};
  noInterrupts();
  metadata.kr1=runtime.Kr1; metadata.kr2=runtime.Kr2; metadata.kf1=runtime.Kf1; metadata.kf2=runtime.Kf2;
  metadata.torqueBias[0]=controller[0].torqueBias; metadata.torqueBias[1]=controller[1].torqueBias;
  metadata.startTimestampUs=SDLogger::startTimestampUs; metadata.startEpoch=expEpoch;
  interrupts();
      metadata.kg1=ControlConfig::KG1; metadata.kg2=ControlConfig::KG2; metadata.qHz=ControlConfig::Q_HZ; metadata.inertia=ControlConfig::J; metadata.observerG=ControlConfig::G;
      metadata.gravity1=ControlConfig::G1; metadata.gravity2=ControlConfig::G2; metadata.m1e=ControlConfig::M1E; metadata.m2e=ControlConfig::M2E;
      metadata.q1e=ControlConfig::q1E; metadata.q2e=ControlConfig::q2E; metadata.thetaOff=ControlConfig::theta_off; metadata.omega0=ControlConfig::OMEGA_0;
      metadata.torqueLimit=ControlConfig::TORQUE_LIMIT; metadata.maxCommandTorque=ControlConfig::MAX_ABS_COMMAND_TORQUE_NM;
      metadata.controlPeriodUs=ControlConfig::CONTROL_PERIOD_US; metadata.rxPollPeriodUs=ControlConfig::RX_POLL_PERIOD_US; metadata.canBaud=ControlConfig::CAN_BAUD; metadata.gravityRampMs=ControlConfig::GRAVITY_RAMP_MS;
      metadata.motorId[0]=MOTOR_ID[0]; metadata.motorId[1]=MOTOR_ID[1]; metadata.canBus[0]=1; metadata.canBus[1]=2;
      for(uint8_t i=0;i<2;++i) { const auto& f=ControlConfig::MOTOR_FRICTION[i]; metadata.friction[i][0]={f.positive.tc,f.positive.ts,f.positive.vs,f.positive.b}; metadata.friction[i][1]={f.negative.tc,f.negative.ts,f.negative.vs,f.negative.b}; }
      SDLogger::writeMetadata(metadata);
}
static void serviceCanErrors() {
  for(uint8_t i=0;i<2;++i) for(uint8_t n=0;n<4;++n) {
    CAN_error_t snapshot{};
    const bool got=i==0?can1.error(snapshot,false):can2.error(snapshot,false);
    if(!got) break;
  }
}

void setup() {
  Serial.begin(ControlConfig::SERIAL_BAUD);
  SDLogger::begin();
  gravityModelValid=isfinite(ControlConfig::G1)&&isfinite(ControlConfig::G2)&&
    isfinite(ControlConfig::KG1)&&isfinite(ControlConfig::KG2)&&
    fabsf(ControlConfig::G2*ControlConfig::KG1)<=ControlConfig::MAX_ABS_COMMAND_TORQUE_NM&&
    fabsf(ControlConfig::G1*ControlConfig::KG2)<=ControlConfig::MAX_ABS_COMMAND_TORQUE_NM;
  for(uint8_t i=0;i<2;++i) zeroFrame[i]=makeZeroFrame(i);
  can1.begin(); can1.setBaudRate(ControlConfig::CAN_BAUD); NVIC_SET_PRIORITY(IRQ_CAN1,ControlConfig::CAN_IRQ_PRIORITY);
  can2.begin(); can2.setBaudRate(ControlConfig::CAN_BAUD); NVIC_SET_PRIORITY(IRQ_CAN2,ControlConfig::CAN_IRQ_PRIORITY);
  canTimer.priority(ControlConfig::ISR_PRIORITY);
  timerReady=canTimer.begin(timerISR,ControlConfig::RX_POLL_PERIOD_US); timerActive=timerReady;
  Serial.print("READY,TRANS_CTRL_RFOB_GRAVITY_FRIC2,TIMER,");Serial.println(timerReady?"OK":"ERROR");
  Serial.print("G1_NM,");Serial.print(ControlConfig::G1,6);Serial.print(",G2_NM,");Serial.print(ControlConfig::G2,6);
  Serial.print(",KG1,");Serial.print(ControlConfig::KG1,3);Serial.print(",KG2,");Serial.print(ControlConfig::KG2,3);
  Serial.print(",RAMP_MS,");Serial.println(ControlConfig::GRAVITY_RAMP_MS);
  if(!gravityModelValid) Serial.println("FAULT,INVALID_GRAVITY_MODEL");
  Serial.print("INITIAL_KR1,");Serial.print(ControlConfig::INITIAL_K_R1,3);
  Serial.print(",INITIAL_KR2,");Serial.print(ControlConfig::INITIAL_K_R2,3);
  Serial.print(",INITIAL_KF1,");Serial.print(ControlConfig::INITIAL_K_F1,3);
  Serial.print(",INITIAL_KF2,");Serial.println(ControlConfig::INITIAL_K_F2,3);
  Serial.println("M1=CAN1/ID1,M2=CAN2/ID2; commands:S,ON,OFF,KR,KR1,KR2,KF1,KF2,BIAS,STATUS,X");
}
void loop() {
  static char line[ControlConfig::COMMAND_BUFFER_BYTES]; static size_t used=0; static bool overflow=false;
  while(Serial.available()) {
    const char c=char(Serial.read());
    if(used==0&&!overflow&&SDlog::consumeCommandByte(c,SDLogger::FIRMWARE_ID,SDLogger::SCHEMA_ID,[](bool previous){
      if(state!=IDLE) { Serial.println("LOG,1,ERROR,SESSION_ACTIVE"); return; }
      SDLogger::fetch(previous);
    })) continue;
    if((c=='x'||c=='X')&&used==0&&!overflow) { char stopCommand[]="X"; processCommand(stopCommand); }
    else if(c=='\r'||c=='\n') {
      if(overflow) Serial.println("ERROR,command too long");
      else if(used) { line[used]=0; processCommand(line); }
      used=0; overflow=false;
    } else if(used<sizeof(line)-1&&!overflow) line[used++]=c;
    else overflow=true;
  }
  serviceCanErrors();
  if(state==FAULT_STATE) finishSession(true);
  if(metadataPending) { noInterrupts(); metadataPending=false; interrupts(); writeExperimentMetadata(); Serial.println("EXP,LOGGING"); }
  if(finalizePending) { noInterrupts(); finalizePending=false; interrupts(); SDLogger::stop(0,micros()); noInterrupts(); expLogClosed=true; interrupts(); Serial.println("EXP,LOG_CLOSED"); }
  SDLogger::service();
}

