#pragma once

// MIT_test SD logging, adapted from controller_implementation/.../sd_logger.h.
// ISR callers only enqueue fixed-size records; loop() performs all SD I/O.
#include <Arduino.h>
#include <SdFat.h>
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include <time.h>
#include "C:/0Telepalpation_control/SDlog/LogProtocol.h"

namespace MITSDLogger {
inline void memoryBarrier(){ asm volatile("dmb" ::: "memory"); }

constexpr char FIRMWARE_ID[] = "AK80_Leptrino_MIT_test";
constexpr char SCHEMA_ID[] = "MITTEST1";
constexpr uint32_t BUFFER_COUNT = 4096, BUFFER_MASK = BUFFER_COUNT - 1;
constexpr uint32_t WRITE_BATCH = 128;
static_assert((BUFFER_COUNT & BUFFER_MASK) == 0, "BUFFER_COUNT must be a power of two");

struct LogSample {
  uint32_t timestampUs, sampleIndex, chirpIndex;
  uint32_t feedbackRxTimestampUs, feedbackSequence, feedbackAgeUs;
  float positionRad, speedRadS, commandNm, akTorqueNm;
  uint8_t phase, reserved[3];
};
static_assert(sizeof(float)==4 && sizeof(LogSample)==44, "MITTEST1 record ABI");

struct LogHeader {
  char magic[8]; uint32_t version, headerBytes, recordBytes, metadataBytes;
  uint32_t controlPeriodUs, startTimestampUs, startEpoch;
};
struct LogFooter {
  char magic[8]; uint32_t recordedSamples, droppedSamples, attemptedSamples;
  uint32_t endTimestampUs, stopReason;
};
static_assert(sizeof(LogHeader)==36 && sizeof(LogFooter)==28, "MITTEST1 file ABI");
constexpr char HEADER_MAGIC[8]={'M','I','T','S','D','0','0','1'};
constexpr char FOOTER_MAGIC[8]={'E','N','D','M','I','T','0','1'};

constexpr uint32_t CONTROL_PERIOD_US=500;
DMAMEM static LogSample ringBuffer[BUFFER_COUNT];
static LogSample writeBuffer[WRITE_BATCH];
static volatile uint32_t head=0, tail=0, attemptedSamples=0, droppedSamples=0;
static uint32_t recordedSamples=0, startTimestampUs=0, startEpoch=0;
static volatile bool recording=false;
static bool sdReady=false, fileActive=false, writeFailed=false;
static SdFs sd;
static FsFile logFile;
static char activeFilename[40]={}, finalFilename[40]={};

inline bool isRecording(){ return recording; }
inline uint32_t dropped(){ return droppedSamples; }
inline uint32_t recorded(){ return recordedSamples; }
inline uint32_t getRtcEpoch(){
  const uint32_t now=uint32_t(Teensy3Clock.get());
  return now>=315532800UL?now:0;
}
inline bool begin(){
  sdReady=sd.begin(SdioConfig(FIFO_SDIO));
  Serial.println(sdReady?"SD,READY":"SD,INIT_ERROR");
  return sdReady;
}

inline bool beginLog(uint32_t timestampUs, uint32_t epoch){
  if(!sdReady || fileActive || recording) return false;
  bool opened=false;
  for(uint32_t n=1;n<1000000UL;++n){
    snprintf(activeFilename,sizeof(activeFilename),"MITTEST_%06lu.tmp",(unsigned long)n);
    snprintf(finalFilename,sizeof(finalFilename),"MITTEST_%06lu.bin",(unsigned long)n);
    if(!sd.exists(activeFilename) && !sd.exists(finalFilename) &&
       logFile.open(activeFilename,O_WRONLY|O_CREAT|O_EXCL)) { opened=true; break; }
  }
  if(!opened) return false;
  fileActive=true; writeFailed=false; head=tail=attemptedSamples=droppedSamples=recordedSamples=0;
  startTimestampUs=timestampUs; startEpoch=epoch;
  char metadata[512];
  const int metadataBytes=snprintf(metadata,sizeof(metadata),
    "# firmware=%s\n# schema=%s\n# format_version=1\n# start_timestamp_us=%lu\n"
    "# start_epoch=%lu\n# control_period_us=%lu\n# sample_frequency_hz=2000\n"
    "# chirp_count=18\n# sweep_duration_s=20\n# start_frequency_hz=0.5\n"
    "# end_frequency_hz=100\n# pre_hold_s=1\n# post_hold_s=1\n"
    "# kp=0\n# kd=0\n# motor=%s\n# can_bus=%lu\n# motor_id=%lu\n",
    FIRMWARE_ID,SCHEMA_ID,(unsigned long)timestampUs,(unsigned long)epoch,
    (unsigned long)CONTROL_PERIOD_US,MOTOR_SELECT,(unsigned long)CAN_PORT_NUMBER,
    (unsigned long)MOTOR_ID);
  if(metadataBytes<0 || size_t(metadataBytes)>=sizeof(metadata)) goto fail;
  {
    LogHeader h{}; memcpy(h.magic,HEADER_MAGIC,8); h.version=1;
    h.headerBytes=sizeof(h)+uint32_t(metadataBytes); h.recordBytes=sizeof(LogSample);
    h.metadataBytes=uint32_t(metadataBytes); h.controlPeriodUs=CONTROL_PERIOD_US;
    h.startTimestampUs=timestampUs; h.startEpoch=epoch;
    if(logFile.write(&h,sizeof(h))!=sizeof(h) ||
       logFile.write(metadata,size_t(metadataBytes))!=size_t(metadataBytes)) goto fail;
  }
  memoryBarrier(); recording=true;
  return true;
fail:
  writeFailed=true; logFile.close(); fileActive=false; sd.remove(activeFilename); return false;
}

inline void push(LogSample sample){
  if(!recording) return;
  sample.sampleIndex=attemptedSamples++;
  const uint32_t h=head,t=tail;
  if(uint32_t(h-t)>=BUFFER_COUNT){ ++droppedSamples; return; }
  ringBuffer[h&BUFFER_MASK]=sample; memoryBarrier(); head=h+1;
}

inline void service(bool flushAll=false){
  if(!fileActive || writeFailed) return;
  do {
    const uint32_t t=tail,h=head,available=h-t;
    if(!available || (!flushAll && available<WRITE_BATCH)) return;
    const uint32_t count=available<WRITE_BATCH?available:WRITE_BATCH;
    memoryBarrier();
    for(uint32_t i=0;i<count;++i) writeBuffer[i]=ringBuffer[(t+i)&BUFFER_MASK];
    memoryBarrier(); tail=t+count;
    const size_t bytes=size_t(count)*sizeof(LogSample);
    if(logFile.write(writeBuffer,bytes)!=bytes){ writeFailed=true; recording=false; Serial.println("SD,WRITE_ERROR"); return; }
    recordedSamples+=count;
  } while(flushAll);
}

inline void stop(uint32_t reason,uint32_t endTimestampUs){
  recording=false;
  if(!fileActive) return;
  service(true);
  if(!writeFailed){
    LogFooter f{}; memcpy(f.magic,FOOTER_MAGIC,8); f.recordedSamples=recordedSamples;
    f.droppedSamples=droppedSamples; f.attemptedSamples=attemptedSamples;
    f.endTimestampUs=endTimestampUs; f.stopReason=reason;
    if(logFile.write(&f,sizeof(f))!=sizeof(f)) writeFailed=true;
  }
  if(!logFile.sync()) writeFailed=true;
  logFile.close(); fileActive=false;
  if(!writeFailed && !sd.rename(activeFilename,finalFilename)){
    writeFailed=true; Serial.println("SD,RENAME_ERROR");
  }
  Serial.print("SD,RECORDED,"); Serial.print(recordedSamples);
  Serial.print(",DROPPED,"); Serial.println(droppedSamples);
  if(writeFailed) Serial.println("SD,FINALIZE_ERROR");
}

inline bool validFile(const char* name, LogHeader& header){
  FsFile f; if(!f.open(name,O_RDONLY)) return false;
  LogFooter foot{}; const uint64_t size=uint64_t(f.fileSize());
  bool ok=f.read(&header,sizeof(header))==sizeof(header) &&
    !memcmp(header.magic,HEADER_MAGIC,8) && header.version==1 &&
    header.recordBytes==sizeof(LogSample) && header.headerBytes==sizeof(header)+header.metadataBytes &&
    size>=uint64_t(header.headerBytes)+sizeof(foot);
  if(ok){
    f.seekSet(size-sizeof(foot));
    ok=f.read(&foot,sizeof(foot))==sizeof(foot) && !memcmp(foot.magic,FOOTER_MAGIC,8) &&
      foot.attemptedSamples==foot.recordedSamples+foot.droppedSamples &&
      size==uint64_t(header.headerBytes)+uint64_t(foot.recordedSamples)*sizeof(LogSample)+sizeof(foot);
  }
  f.close(); return ok;
}

inline void fetch(bool previous){
  if(fileActive || recording){ Serial.println("LOG,1,ERROR,LOG_ACTIVE"); return; }
  FsFile root,entry;
  if(!root.open("/",O_RDONLY)){ Serial.println("LOG,1,ERROR,OPEN_ROOT"); return; }
  char latest[40]={},prior[40]={}; uint32_t latestNumber=0,priorNumber=0;
  while(entry.openNext(&root,O_RDONLY)){
    char name[40]={}; const bool isFile=!entry.isDir(); entry.getName(name,sizeof(name)); entry.close();
    if(!isFile || strlen(name)!=18 || strncmp(name,"MITTEST_",8) || strcmp(name+14,".bin")) continue;
    uint32_t number=0; bool validNumber=true;
    for(int i=8;i<14;++i){ if(name[i]<'0'||name[i]>'9'){validNumber=false;break;} number=number*10+uint32_t(name[i]-'0'); }
    if(!validNumber || !number) continue;
    LogHeader h{}; if(!validFile(name,h)) continue;
    if(number>latestNumber){ priorNumber=latestNumber; strcpy(prior,latest); latestNumber=number; strcpy(latest,name); }
    else if(number>priorNumber){ priorNumber=number; strcpy(prior,name); }
  }
  root.close(); const char* chosen=previous?prior:latest;
  if(!chosen[0]){ Serial.println(previous?"LOG,1,ERROR,NO_PREVIOUS_FILE":"LOG,1,ERROR,NO_FILE"); return; }
  LogHeader h{}; if(!validFile(chosen,h)){ Serial.println("LOG,1,ERROR,INVALID_FILE"); return; }
  FsFile f; if(!f.open(chosen,O_RDONLY)){ Serial.println("LOG,1,ERROR,OPEN"); return; }
  SDlog::sendFile(f,FIRMWARE_ID,SCHEMA_ID,chosen,h.startEpoch); f.close();
}
}
