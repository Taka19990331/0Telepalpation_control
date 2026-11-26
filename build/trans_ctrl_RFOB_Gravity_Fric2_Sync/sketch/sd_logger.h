#line 1 "C:\\0Telepalpation_control\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\trans_ctrl_RFOB_Gravity_Fric2_Sync\\sd_logger.h"
#pragma once

#include <Arduino.h>
#include <SdFat.h>
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include <time.h>
#include "C:/0Telepalpation_control/SDlog/LogProtocol.h"

namespace SDLogger {
inline void memoryBarrier(){ asm volatile("dmb" ::: "memory"); }
constexpr char FIRMWARE_ID[] = "trans_ctrl_RFOB_Gravity_Fric2_Sync";
constexpr char SCHEMA_ID[] = "RFOBFR3";
constexpr uint32_t BUFFER_COUNT = 2048, BUFFER_MASK = BUFFER_COUNT - 1;
constexpr uint32_t WRITE_BATCH = 64, CONTROL_PERIOD_US = 500;
static_assert((BUFFER_COUNT & BUFFER_MASK) == 0, "BUFFER_COUNT must be a power of two");

struct MotorSample { float position, velocity, torqueFeedback, rfobExternal, rfobFriction, rfobGravity, tauR, tauG, tauFriction, tauCommand, torqueBias; uint32_t rxSequence, rxAgeUs; };
struct LogSample { uint32_t timestampUs, sampleIndex; MotorSample motor[2]; float kr1, kr2, kf1, kf2; uint8_t enabled, runState, faultReason, flags, modeId; };
static_assert(sizeof(float)==4 && sizeof(MotorSample)==52 && sizeof(LogSample)==136, "RFOBFR3 record ABI");
struct LogHeader { char magic[8]; uint32_t version, headerBytes, recordBytes, metadataBytes, controlPeriodUs, startTimestampUs, startEpoch; };
struct LogFooter { char magic[8]; uint32_t recordedSamples, droppedSamples, attemptedSamples, endTimestampUs, stopReason; };
static_assert(sizeof(LogHeader)==36 && sizeof(LogFooter)==28, "RFOBFR2 file ABI");
constexpr char HEADER_MAGIC[8]={'R','F','O','B','F','R','3','\0'}, FOOTER_MAGIC[8]={'E','N','D','R','F','R','3','\0'};
struct FrictionMetadata { float tc, ts, vs, b; };
struct LogMetadata {
  uint32_t startTimestampUs, startEpoch, controlPeriodUs, rxPollPeriodUs, canBaud, gravityRampMs;
  float kr1,kr2,kf1,kf2,kg1,kg2,qHz,inertia,observerG,gravity1,gravity2,m1e,m2e,q1e,q2e,thetaOff,omega0,torqueLimit,maxCommandTorque,torqueBias[2];
  uint8_t motorId[2], canBus[2];
  FrictionMetadata friction[2][2];
};

DMAMEM static LogSample ringBuffer[BUFFER_COUNT];
static LogSample writeBuffer[WRITE_BATCH];
static volatile uint32_t head=0, tail=0, attemptedSamples=0, droppedSamples=0;
static uint32_t recordedSamples=0, startEpoch=0, startTimestampUs=0;
static volatile bool recording=false;
static bool sdReady=false, fileActive=false, writeFailed=false, headerReady=false, everArmed=false;
static SdFs sd;
static FsFile logFile;
static char activeFilename[64]={}, finalFilename[64]={};

inline bool isRecording(){ return recording; }
inline uint32_t getRtcEpoch(){ const uint32_t now=uint32_t(Teensy3Clock.get()); return now>=315532800UL ? now : 0; }
inline bool begin(){ sdReady=sd.begin(SdioConfig(FIFO_SDIO)); Serial.println(sdReady?"SD,READY":"SD,INIT_ERROR"); return sdReady; }

inline bool prepare(){
  if(!sdReady || fileActive || recording) return false;
  for(uint32_t n=1;n<1000000UL;++n){
    snprintf(activeFilename,sizeof(activeFilename),"RFOBFR3_%06lu.tmp",(unsigned long)n);
    snprintf(finalFilename,sizeof(finalFilename),"RFOBFR3_%06lu.bin",(unsigned long)n);
    if(!sd.exists(activeFilename) && !sd.exists(finalFilename) && logFile.open(activeFilename,O_WRONLY|O_CREAT|O_EXCL)){
      fileActive=true; writeFailed=false; headerReady=false; everArmed=false; return true;
    }
  }
  Serial.println("SD,PREPARE_ERROR"); return false;
}
inline bool arm(uint32_t timestampUs,uint32_t epoch){
  if(recording || !sdReady || !fileActive || writeFailed || everArmed) return false;
  head=0; tail=0; attemptedSamples=0; droppedSamples=0; recordedSamples=0;
  startTimestampUs=timestampUs; startEpoch=epoch; memoryBarrier(); recording=true; everArmed=true; return true;
}
inline void requestStop(){ recording=false; }
inline void push(LogSample sample){
  if(!recording) return;
  sample.sampleIndex=attemptedSamples++;
  const uint32_t h=head,t=tail;
  if(uint32_t(h-t)>=BUFFER_COUNT){ ++droppedSamples; return; }
  ringBuffer[h&BUFFER_MASK]=sample; memoryBarrier(); head=h+1;
}
inline bool writeMetadata(const LogMetadata& m){
  if(!fileActive || !recording || writeFailed) return false;
  char text[4096]; size_t used=0;
  struct tm tmv{}; char date[32]="unknown";
  if(m.startEpoch){ time_t epoch=time_t(m.startEpoch); if(gmtime_r(&epoch,&tmv)) strftime(date,sizeof(date),"%Y-%m-%dT%H:%M:%S+00:00",&tmv); }
#define META_U(k,v) do { int n=snprintf(text+used,sizeof(text)-used,"# %s=%lu\n",k,(unsigned long)(v)); if(n<0 || size_t(n)>=sizeof(text)-used) goto metadata_error; used+=size_t(n); } while(0)
#define META_F(k,v) do { int n=snprintf(text+used,sizeof(text)-used,"# %s=%.9g\n",k,double(v)); if(n<0 || size_t(n)>=sizeof(text)-used) goto metadata_error; used+=size_t(n); } while(0)
  { int n=snprintf(text+used,sizeof(text)-used,"# firmware=%s\n# schema=%s\n# format_version=1\n# start_datetime=%s\n",FIRMWARE_ID,SCHEMA_ID,date); if(n<0||size_t(n)>=sizeof(text)-used) goto metadata_error; used+=size_t(n); }
  META_U("start_timestamp_us",m.startTimestampUs); META_U("control_period_us",m.controlPeriodUs); META_U("rx_poll_period_us",m.rxPollPeriodUs); META_U("sample_frequency_hz",1000000UL/m.controlPeriodUs);
  META_F("KR1",m.kr1); META_F("KR2",m.kr2); META_F("KF1",m.kf1); META_F("KF2",m.kf2); META_F("KG1",m.kg1); META_F("KG2",m.kg2);
  { int n=snprintf(text+used,sizeof(text)-used,"# mode_1=GRAVITY_ONLY,KR1=0,KR2=0,KF1=0,KF2=0\n# mode_2=GRAVITY_FF,KR1=0,KR2=0,KF1=1,KF2=1\n# mode_3=FULL_CONTROL,KR1=0.7,KR2=1,KF1=0.1,KF2=1\n"); if(n<0||size_t(n)>=sizeof(text)-used) goto metadata_error; used+=size_t(n); }
  META_F("Q_HZ",m.qHz); META_F("J",m.inertia); META_F("G",m.observerG); META_F("G1",m.gravity1); META_F("G2",m.gravity2);
  META_F("M1E",m.m1e); META_F("M2E",m.m2e); META_F("q1E",m.q1e); META_F("q2E",m.q2e); META_F("theta_off",m.thetaOff); META_U("gravity_ramp_ms",m.gravityRampMs);
  for(uint8_t i=0;i<2;++i) for(uint8_t d=0;d<2;++d){ char key[40]; const char *motor=i?"M2":"M1", *dir=d?"negative":"positive"; const FrictionMetadata& f=m.friction[i][d];
    snprintf(key,sizeof(key),"%s_%s_tc",motor,dir); META_F(key,f.tc); snprintf(key,sizeof(key),"%s_%s_ts",motor,dir); META_F(key,f.ts); snprintf(key,sizeof(key),"%s_%s_vs",motor,dir); META_F(key,f.vs); snprintf(key,sizeof(key),"%s_%s_b",motor,dir); META_F(key,f.b); }
  META_F("OMEGA_0",m.omega0); META_F("TORQUE_LIMIT",m.torqueLimit); META_F("MAX_ABS_COMMAND_TORQUE_NM",m.maxCommandTorque); META_F("M1_torqueBias",m.torqueBias[0]); META_F("M2_torqueBias",m.torqueBias[1]);
  META_U("CAN_BAUD",m.canBaud); META_U("M1_motor_id",m.motorId[0]); META_U("M1_can_bus",m.canBus[0]); META_U("M2_motor_id",m.motorId[1]); META_U("M2_can_bus",m.canBus[1]); META_U("buffer_count",BUFFER_COUNT); META_U("record_bytes",sizeof(LogSample));
#undef META_U
#undef META_F
  { LogHeader h{}; memcpy(h.magic,HEADER_MAGIC,8); h.version=1; h.headerBytes=sizeof(h)+used; h.recordBytes=sizeof(LogSample); h.metadataBytes=used; h.controlPeriodUs=m.controlPeriodUs; h.startTimestampUs=m.startTimestampUs; h.startEpoch=m.startEpoch;
    if(logFile.write(&h,sizeof(h))!=sizeof(h)||logFile.write(text,used)!=used){ writeFailed=true; recording=false; Serial.println("SD,HEADER_ERROR"); return false; } }
  headerReady=true; return true;
metadata_error:
  writeFailed=true; recording=false; Serial.println("SD,METADATA_ERROR"); return false;
}
inline void service(bool flushAll=false){
  if(!fileActive || writeFailed || !headerReady) return;
  do { const uint32_t t=tail,h=head,available=h-t; if(!available)return; if(!flushAll&&available<WRITE_BATCH)return;
    const uint32_t count=available<WRITE_BATCH?available:WRITE_BATCH; memoryBarrier();
    for(uint32_t i=0;i<count;++i) writeBuffer[i]=ringBuffer[(t+i)&BUFFER_MASK];
    memoryBarrier(); tail=t+count;
    const size_t bytes=count*sizeof(LogSample); if(logFile.write(writeBuffer,bytes)!=bytes){writeFailed=true;recording=false;Serial.println("SD,WRITE_ERROR");return;} recordedSamples+=count;
  }while(flushAll);
}
inline void stop(uint32_t reason,uint32_t endTimestampUs){
  recording=false; if(!fileActive)return;
  if(!everArmed){ logFile.close(); fileActive=false; sd.remove(activeFilename); return; }
  service(true);
  if(!writeFailed){ LogFooter f{}; memcpy(f.magic,FOOTER_MAGIC,8); f.recordedSamples=recordedSamples; f.droppedSamples=droppedSamples; f.attemptedSamples=attemptedSamples; f.endTimestampUs=endTimestampUs; f.stopReason=reason; if(logFile.write(&f,sizeof(f))!=sizeof(f)) writeFailed=true; }
  if(!logFile.sync()) writeFailed=true;
  logFile.close(); fileActive=false;
  if(!writeFailed && !sd.rename(activeFilename,finalFilename)){ writeFailed=true; Serial.println("SD,RENAME_ERROR"); }
  Serial.print("SD,RECORDED,"); Serial.print(recordedSamples); Serial.print(",DROPPED,"); Serial.println(droppedSamples);
}
inline bool validFile(const char* name, LogHeader& header){
  FsFile f; if(!f.open(name,O_RDONLY))return false; LogFooter foot{}; const uint64_t size=f.fileSize();
  bool ok=f.read(&header,sizeof(header))==sizeof(header)&&!memcmp(header.magic,HEADER_MAGIC,8)&&header.version==1&&header.recordBytes==sizeof(LogSample)&&header.headerBytes==sizeof(header)+header.metadataBytes&&size>=uint64_t(header.headerBytes)+sizeof(foot);
  if(ok){ f.seekSet(size-sizeof(foot)); ok=f.read(&foot,sizeof(foot))==sizeof(foot)&&!memcmp(foot.magic,FOOTER_MAGIC,8)&&size==uint64_t(header.headerBytes)+uint64_t(foot.recordedSamples)*sizeof(LogSample)+sizeof(foot); }
  f.close(); return ok;
}
inline void fetch(bool previous){
  if(fileActive||recording){Serial.println("LOG,1,ERROR,LOG_ACTIVE");return;}
  FsFile root;
  FsFile entry;
  if(!root.open("/",O_RDONLY)){Serial.println("LOG,1,ERROR,OPEN_ROOT");return;}
  char latest[64]={}, prior[64]={};
  uint32_t latestNumber=0, priorNumber=0;
  while(entry.openNext(&root,O_RDONLY)){
    char name[64]={};
    const bool isFile=!entry.isDir();
    entry.getName(name,sizeof(name));
    entry.close();
    if(!isFile) continue;
    if(strlen(name)!=18) continue;
    if(strncmp(name,"RFOBFR3_",8)!=0) continue;
    if(strcmp(name+14,".bin")!=0) continue;
    uint32_t number=0;
    bool validNumber=true;
    for(int i=8;i<14;++i){
      if(name[i]<'0'||name[i]>'9'){validNumber=false;break;}
      number=number*10+uint32_t(name[i]-'0');
    }
    if(!validNumber||number==0) continue;
    LogHeader h{};
    if(!validFile(name,h)) continue;
    if(number>latestNumber){
      priorNumber=latestNumber;
      strcpy(prior,latest);
      latestNumber=number;
      strcpy(latest,name);
    }else if(number>priorNumber){
      priorNumber=number;
      strcpy(prior,name);
    }
  }
  root.close();
  const char* chosen=previous?prior:latest;
  if(!chosen[0]){Serial.println(previous?"LOG,1,ERROR,NO_PREVIOUS_FILE":"LOG,1,ERROR,NO_FILE");return;}
  LogHeader selectedHeader{};
  if(!validFile(chosen,selectedHeader)){Serial.println("LOG,1,ERROR,INVALID_FILE");return;}
  FsFile f; if(!f.open(chosen,O_RDONLY)){Serial.println("LOG,1,ERROR,OPEN");return;} SDlog::sendFile(f,FIRMWARE_ID,SCHEMA_ID,chosen,selectedHeader.startEpoch); f.close();
}
}
