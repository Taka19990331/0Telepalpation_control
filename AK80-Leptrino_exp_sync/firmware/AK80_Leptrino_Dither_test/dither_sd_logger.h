#pragma once

// MIT_test SD logging, adapted from controller_implementation/.../sd_logger.h.
// ISR callers only enqueue fixed-size records; loop() performs all SD I/O.
#include <Arduino.h>
#include <SdFat.h>
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include <time.h>
#include "dither_ring_buffer.h"
#include "dither_diagnostics.h"
#include "C:/0Telepalpation_control/SDlog/LogProtocol.h"

namespace DitherSDLogger {
constexpr char FIRMWARE_ID[]="AK80_Leptrino_Dither_test";
constexpr char SCHEMA_ID[]="DITHER1";
using LogSample=DitherSample;
constexpr uint32_t WRITE_BATCH=128;
struct LogHeader {
  char magic[8]; uint32_t version, headerBytes, recordBytes, metadataBytes;
  uint32_t controlPeriodUs, startTimestampUs, startEpoch;
};
struct LogFooter {
  char magic[8]; uint32_t recordedSamples, droppedSamples, attemptedSamples;
  uint32_t endTimestampUs, stopReason;
};
static_assert(sizeof(LogHeader)==36 && sizeof(LogFooter)==28, "DITHER1 file ABI");
constexpr char HEADER_MAGIC[8]={'D','I','T','H','S','D','0','1'};
constexpr char FOOTER_MAGIC[8]={'E','N','D','D','I','T','H','1'};

constexpr uint32_t CONTROL_PERIOD_US=500;
static LogSample writeBuffer[WRITE_BATCH];
static uint32_t recordedSamples=0, startTimestampUs=0, startEpoch=0;
static volatile bool recording=false;
static bool sdReady=false, fileActive=false, writeFailed=false;
static SdFs sd;
static FsFile logFile;
static char activeFilename[40]={}, finalFilename[40]={};

inline bool isRecording(){ return recording; }
inline uint32_t dropped(){ return DitherRing::dropped; }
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

inline bool beginLog(uint32_t timestampUs, uint32_t epoch,const char* metadata){
  if(!sdReady || fileActive || recording) return false;
  bool opened=false;
  for(uint32_t n=1;n<1000000UL;++n){
    snprintf(activeFilename,sizeof(activeFilename),"DITHER_%06lu.tmp",(unsigned long)n);
    snprintf(finalFilename,sizeof(finalFilename),"DITHER_%06lu.bin",(unsigned long)n);
    if(!sd.exists(activeFilename) && !sd.exists(finalFilename) &&
       logFile.open(activeFilename,O_WRONLY|O_CREAT|O_EXCL)) { opened=true; break; }
  }
  if(!opened) return false;
  fileActive=true; writeFailed=false; recordedSamples=0;
  startTimestampUs=timestampUs; startEpoch=epoch;
  const int metadataBytes=strlen(metadata);
  if(metadataBytes<0 || metadataBytes>4096) goto fail;
  {
    LogHeader h{}; memcpy(h.magic,HEADER_MAGIC,8); h.version=1;
    h.headerBytes=sizeof(h)+uint32_t(metadataBytes); h.recordBytes=sizeof(LogSample);
    h.metadataBytes=uint32_t(metadataBytes); h.controlPeriodUs=CONTROL_PERIOD_US;
    h.startTimestampUs=timestampUs; h.startEpoch=epoch;
    if(logFile.write(&h,sizeof(h))!=sizeof(h) ||
       logFile.write(metadata,size_t(metadataBytes))!=size_t(metadataBytes)) goto fail;
  }
  DitherRing::memoryBarrier(); recording=true;
  return true;
fail:
  writeFailed=true; logFile.close(); fileActive=false; /* Preserve failed temporary log for recovery. */ return false;
}

inline bool failed(){return writeFailed;}
inline const char* filename(){return writeFailed?activeFilename:finalFilename;}
inline void service(bool flushAll=false){
 if(!fileActive||writeFailed)return;
 do {
  const uint32_t available=DitherRing::available();
  if(!available||(!flushAll&&available<WRITE_BATCH))return;
  const uint32_t count=available<WRITE_BATCH?available:WRITE_BATCH;
  for(uint32_t i=0;i<count;++i)if(!DitherRing::pop(writeBuffer[i])){writeFailed=true;++diagnostics.sdWriteErrors;return;}
  const size_t bytes=count*sizeof(LogSample);const uint32_t start=micros();
  if(logFile.write(writeBuffer,bytes)!=bytes){writeFailed=true;++diagnostics.sdWriteErrors;}
  const uint32_t elapsed=micros()-start;if(elapsed>diagnostics.sdWriteMax)diagnostics.sdWriteMax=elapsed;
  if(writeFailed)return;
  recordedSamples+=count;
 }while(flushAll);
}
inline bool stop(uint32_t reason,uint32_t endTimestampUs){
 recording=false;if(!fileActive)return false;service(true);
 if(!writeFailed){LogFooter f{};memcpy(f.magic,FOOTER_MAGIC,8);
  f.recordedSamples=recordedSamples;f.droppedSamples=DitherRing::dropped;f.attemptedSamples=DitherRing::attempted;
  f.endTimestampUs=endTimestampUs;f.stopReason=reason;
  if(logFile.write(&f,sizeof(f))!=sizeof(f)){writeFailed=true;++diagnostics.sdWriteErrors;}
 }
 if(!logFile.sync()){writeFailed=true;++diagnostics.sdWriteErrors;}
 if(!logFile.close()){writeFailed=true;++diagnostics.sdWriteErrors;}
 fileActive=false;
 if(!writeFailed&&!sd.rename(activeFilename,finalFilename)){writeFailed=true;++diagnostics.sdWriteErrors;}
 return !writeFailed;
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
    if(!isFile || strlen(name)!=17 || strncmp(name,"DITHER_",7) || strcmp(name+13,".bin")) continue;
    uint32_t number=0; bool validNumber=true;
    for(int i=7;i<13;++i){ if(name[i]<'0'||name[i]>'9'){validNumber=false;break;} number=number*10+uint32_t(name[i]-'0'); }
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
