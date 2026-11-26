#include <Arduino.h>
#include <IntervalTimer.h>
#include <SdFat.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "C:/0Telepalpation_control/SDlog/LogProtocol.h"

#if !defined(ARDUINO_TEENSY41)
#error "Select Teensy 4.1"
#endif

namespace {
constexpr char FIRMWARE[] = "Teensy_sync_test";
constexpr char SCHEMA[] = "SYNC0001";
constexpr uint32_t PERIOD_US = 500;
constexpr uint32_t RING_ROWS = 8192;
constexpr uint16_t BATCH_ROWS = 64;
constexpr uint32_t END_MARKER = 0xFFFFFFFFu;

struct Header {
  char magic[8];
  uint32_t version, recordBytes, sampleRateHz, startUs, reserved[10];
};
struct Record {
  uint32_t sampleIndex, timestampUs;
  float sine1, sine10, sine50, square1;
  uint32_t crc;
};
struct Footer { char magic[8]; uint32_t rows, status; };
static_assert(sizeof(Header) == 64, "SYNC header ABI");
static_assert(sizeof(Record) == 28, "SYNC record ABI");
static_assert(sizeof(Footer) == 16, "SYNC footer ABI");

SdFs sd;
FsFile logFile;
IntervalTimer timer;
Record ring[RING_ROWS];
Record batch[BATCH_ROWS];
volatile uint32_t head = 0, tail = 0, nextSampleIndex = 0;
volatile bool recording = false;
volatile uint32_t overflowRows = 0;
uint32_t startUs = 0, savedRows = 0;
char latestName[16] = {};
bool cardReady = false, stopPending = false;
char commandLine[80];
size_t commandLength = 0;
bool commandOverflow = false;

uint32_t crc32(const void *data, size_t size) {
  uint32_t crc = 0xFFFFFFFFu;
  const uint8_t *p = static_cast<const uint8_t *>(data);
  while (size--) { crc ^= *p++; for (uint8_t i=0;i<8;i++) crc=(crc>>1)^(0xEDB88320u & (0u-(crc&1u))); }
  return ~crc;
}
void sampleISR() {
  if (!recording) return;
  const uint32_t h = head;
  const uint32_t index = nextSampleIndex++;
  if (h - tail >= RING_ROWS) { ++overflowRows; return; }
  Record r = {};
  r.sampleIndex = index;
  r.timestampUs = micros();
  const float t = float(uint32_t(r.timestampUs - startUs)) * 1.0e-6f;
  r.sine1 = sinf(6.28318530718f * t);
  r.sine10 = sinf(62.8318530718f * t);
  r.sine50 = sinf(314.159265359f * t);
  r.square1 = fmodf(t, 1.0f) < 0.5f ? 1.0f : 0.0f;
  ring[h % RING_ROWS] = r;
  asm volatile("" ::: "memory");
  head = h + 1;
}
bool writeHeader(uint32_t t0) {
  Header h = {};
  memcpy(h.magic, "SYNC0001", 8); h.version=1; h.recordBytes=sizeof(Record);
  h.sampleRateHz=2000; h.startUs=t0;
  return logFile.write(&h, sizeof(h)) == sizeof(h) && logFile.sync();
}
bool beginLog() {
  if (!cardReady || recording || stopPending) return false;
  char name[16];
  int32_t next=latestName[0]?atoi(latestName+2)+1:0;
  while(next<10000) {
    snprintf(name,sizeof(name),"SY%04u.BIN",unsigned(uint16_t(next)));
    if(!sd.exists(name)) break;
    ++next;
  }
  if(next>=10000) return false;
  if (!logFile.open(name,O_WRONLY|O_CREAT|O_EXCL)) return false;
  strcpy(latestName,name); head=tail=nextSampleIndex=savedRows=overflowRows=0;
  startUs=micros();
  if (!writeHeader(startUs)) { logFile.close(); sd.remove(name); latestName[0]=0; return false; }
  noInterrupts(); recording=true; interrupts();
  if(!timer.begin(sampleISR, PERIOD_US)) {
    noInterrupts(); recording=false; interrupts();
    logFile.close(); sd.remove(name); latestName[0]=0; return false;
  }
  Serial.print("LOG,1,STARTED,"); Serial.print(latestName); Serial.print(','); Serial.println(startUs);
  return true;
}
bool validLog(const char *name) {
    FsFile f; if(!f.open(name,O_RDONLY)) return false;
    Header h={}; Footer end={};
    bool ok=f.read(&h,sizeof(h))==sizeof(h) && !memcmp(h.magic,"SYNC0001",8) &&
      h.version==1 && h.recordBytes==sizeof(Record) && h.sampleRateHz==2000 &&
      f.fileSize()>=sizeof(Header)+sizeof(Footer);
    if(ok) {
      f.seekSet(f.fileSize()-sizeof(Footer));
      ok=f.read(&end,sizeof(end))==sizeof(end) && !memcmp(end.magic,"ENDSYNC1",8) &&
         f.fileSize()==sizeof(Header)+uint64_t(end.rows)*sizeof(Record)+sizeof(Footer);
    }
    f.close();
    return ok;
}
void discoverLatest() {
  for(int32_t i=9999;i>=0;i--) {
    char name[16]; snprintf(name,sizeof(name),"SY%04ld.BIN",(long)i);
    if(sd.exists(name) && validLog(name)) { strcpy(latestName,name); return; }
  }
}
void requestStop() {
  if (!recording) { Serial.println("LOG,1,ERROR,NOT_RECORDING"); return; }
  timer.end(); noInterrupts(); recording=false; interrupts(); stopPending=true;
}
void serviceLog() {
  if (!stopPending && head-tail < BATCH_ROWS) return;
  uint32_t count=head-tail;
  if(count>BATCH_ROWS) count=BATCH_ROWS;
  const uint32_t first=tail;
  for(uint32_t i=0;i<count;i++) {
    batch[i]=ring[(first+i)%RING_ROWS];
    batch[i].crc=crc32(&batch[i],offsetof(Record,crc));
  }
  if(count && logFile.write(batch,count*sizeof(Record)) != count*sizeof(Record)) {
    timer.end(); noInterrupts(); recording=false; tail=head; ++overflowRows; interrupts(); stopPending=true;
  } else { tail=first+count; savedRows+=count; }
  if(stopPending && tail==head) {
    Footer f={}; memcpy(f.magic,"ENDSYNC1",8); f.rows=savedRows; f.status=overflowRows;
    const bool ok=logFile.write(&f,sizeof(f))==sizeof(f) && logFile.sync() && !logFile.getWriteError();
    logFile.close(); stopPending=false;
    Serial.print("LOG,1,STOPPED,"); Serial.print(savedRows); Serial.print(','); Serial.println(ok?overflowRows:0xFFFFFFFEu);
  }
}
void fetch(bool previous) {
  if(recording||stopPending||!latestName[0]) { Serial.println("LOG,1,ERROR,NO_FILE_OR_BUSY"); return; }
  char selectedName[16]; strcpy(selectedName,latestName);
  if(previous) {
    const uint16_t current=uint16_t(atoi(latestName+2)); bool found=false;
    for(uint16_t i=current;i>0;) {
      --i;
      snprintf(selectedName,sizeof(selectedName),"SY%04u.BIN",unsigned(i));
      if(sd.exists(selectedName) && validLog(selectedName)) { found=true; break; }
    }
    if(!found) { Serial.println("LOG,1,ERROR,NO_PREVIOUS_FILE"); return; }
  }
  FsFile f;
  if(!f.open(selectedName,O_RDONLY)) { Serial.println("LOG,1,ERROR,OPEN"); return; }
  SDlog::sendFile(f,FIRMWARE,SCHEMA,selectedName);
  f.close();
}
void processCommand(char *line) {
  if(!strcmp(line,"LOG,1,IDENTIFY")) {
    Serial.print("LOG,1,IDENTIFY,"); Serial.print(FIRMWARE); Serial.print(','); Serial.println(SCHEMA);
  } else if(!strcmp(line,"LOG,1,SYNC")) {
    const uint32_t captured=micros(); Serial.print("LOG,1,SYNC,"); Serial.println(captured);
  } else if(!strcmp(line,"LOG,1,START")) {
    if(!beginLog()) Serial.println("LOG,1,ERROR,START_FAILED");
  } else if(!strcmp(line,"LOG,1,STOP")) requestStop();
  else if(!strcmp(line,"LOG,1,STATUS")) {
    Serial.print("LOG,1,STATUS,"); Serial.print(recording?"RECORDING":"IDLE");
    Serial.print(','); Serial.print(head-tail); Serial.print(','); Serial.println(overflowRows);
  } else if(!strcmp(line,"LOG,1,FETCH,LATEST")) fetch(false);
  else if(!strcmp(line,"LOG,1,FETCH,PREVIOUS")) fetch(true);
}
}

void setup() {
  Serial.begin(115200);
  cardReady=sd.begin(SdioConfig(FIFO_SDIO));
  if(cardReady) discoverLatest();
  Serial.print("LOG,1,READY,"); Serial.println(cardReady?"SD_OK":"SD_ERROR");
}
void loop() {
  while(Serial.available()) {
    char c=char(Serial.read());
    if(c=='\r'||c=='\n') {
      if(commandOverflow) Serial.println("LOG,1,ERROR,COMMAND_TOO_LONG");
      else if(commandLength) { commandLine[commandLength]=0; processCommand(commandLine); }
      commandLength=0; commandOverflow=false;
    } else if(!commandOverflow && commandLength<sizeof(commandLine)-1) commandLine[commandLength++]=c;
    else commandOverflow=true;
  }
  serviceLog();
}
