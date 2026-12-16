"""Generate host-only SDK doubles and run production firmware state/consumer tests.
The doubles never open serial/CAN devices. Requires the repository's Zig compiler.
"""
from pathlib import Path
import os
import subprocess
ROOT=Path(__file__).resolve().parents[1]
WORK=ROOT.parent
OUT=WORK/'build/dither_host'
OUT.mkdir(parents=True,exist_ok=True)
headers={
'Arduino.h':r'''#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#define ARDUINO_TEENSY41 1
#define DMAMEM
#define HEX 16
static uint32_t hostUs=0;
inline uint32_t micros(){return hostUs;}inline uint32_t millis(){return hostUs/1000;}
inline void noInterrupts(){}inline void interrupts(){}inline void yield(){++hostUs;}
struct Clock {uint32_t get(){return 0;}};static Clock Teensy3Clock;
struct SerialDouble {
 const char* input="";int position=0;bool online=true;int writes=0;
 void begin(int){}operator bool(){return online;}int available(){return input[position]!=0;}
 int read(){return input[position++];}int availableForWrite(){return 6144;}
 template<class T>void print(T,int=0){}template<class T>void println(T,int=0){}void println(){}void flush(){}
 size_t write(const uint8_t*,size_t n){++writes;return n;}
 void inject(const char* line){input=line;position=0;}
};static SerialDouble Serial;
''',
'IntervalTimer.h':r'''#pragma once
struct IntervalTimer {void priority(int){}template<class F>bool begin(F,unsigned){return true;}void end(){}};
''',
'FlexCAN_T4.h':r'''#pragma once
#include <stdint.h>
#define CAN_ERROR_BUS_OFF 2
#define CAN_ERROR_ACTIVE 0
#define FLEXCANb_ESR1(x) 0u
#define FLEXCANb_ECR(x) 0u
#define FLEXCAN_ESR_get_fault_code(x) 0u
#define NVIC_SET_PRIORITY(a,b) ((void)0)
#define IRQ_CAN2 0
static unsigned hostCanWrites=0;static int hostCanResult=1;
enum CAN_DEV_TABLE{CAN2};enum{RX_SIZE_256,TX_SIZE_16};
struct CAN_message_t{uint32_t id=0;struct {bool extended=false,remote=false,overrun=false;}flags;uint8_t len=0,buf[8]={};};
struct CAN_error_t{bool ACK_ERR=false;uint32_t TX_ERR_COUNTER=0,RX_ERR_COUNTER=0;};
template<CAN_DEV_TABLE,int,int>struct FlexCAN_T4 {
 void begin(){}void setBaudRate(uint32_t){}int write(const CAN_message_t&){++hostCanWrites;return hostCanResult;}
 unsigned getTXQueueCount(){return 0;}bool read(CAN_message_t&){return false;}bool error(CAN_error_t&,bool){return false;}
};
''',
'SdFat.h':r'''#pragma once
#include <stdio.h>
#include <stdint.h>
#include <string.h>
static unsigned hostSdBegins=0;static bool hostSdWriteFail=false;
enum {FIFO_SDIO,O_RDONLY=1,O_WRONLY=2,O_CREAT=4,O_EXCL=8};
struct SdioConfig{explicit SdioConfig(int){}};
struct FsFile {
 FILE* file=nullptr;
 bool open(const char* name,int flags){file=fopen(name,flags&O_WRONLY?"wb":"rb");return file!=nullptr;}
 bool close(){if(!file)return true;const int result=fclose(file);file=nullptr;return !result;}
 bool sync(){return file&&fflush(file)==0;}
 size_t write(const void* b,size_t n){return hostSdWriteFail?0:fwrite(b,1,n,file);}
 int read(void* b,size_t n){return int(fread(b,1,n,file));}
 uint64_t fileSize(){long pos=ftell(file);fseek(file,0,SEEK_END);long n=ftell(file);fseek(file,pos,SEEK_SET);return n;}
 bool seekSet(uint64_t n){return fseek(file,long(n),SEEK_SET)==0;}
 bool openNext(FsFile*,int){return false;}bool isDir(){return false;}void getName(char* b,size_t n){if(n)b[0]=0;}
};
struct SdFs {
 bool begin(SdioConfig){++hostSdBegins;return true;}
 bool exists(const char* name){FILE* f=fopen(name,"rb");if(!f)return false;fclose(f);return true;}
 bool rename(const char* a,const char* b){return ::rename(a,b)==0;}
};
''',
'usb_dev.h':r'''#pragma once
#include <stdint.h>
#include <stddef.h>
struct transfer_t{uint32_t status=0;};
inline uint32_t usb_transfer_status(const transfer_t* t){return t->status;}
inline void usb_prepare_transfer(transfer_t* t,const void*,size_t,uint32_t){t->status=0x80;}
inline void usb_transmit(int,transfer_t*){}
inline void arm_dcache_flush_delete(void*,size_t){}
#define CDC_TX_ENDPOINT 3
''',
'usb_serial.h':r'''#pragma once
static volatile uint8_t usb_configuration=1;
'''}
for name,text in headers.items():(OUT/name).write_text(text)
zig=WORK/'controller_implementation/trans_ctrl_notch1/.tools/ziglang/zig.exe'
env=dict(os.environ,ZIG_GLOBAL_CACHE_DIR=str(WORK/'build/dither_zig_cache'),ZIG_LOCAL_CACHE_DIR=str(WORK/'build/dither_zig_local'),TEMP=str(OUT),TMP=str(OUT))
exe=OUT/'test_dither_firmware.exe'
subprocess.run([str(zig),'c++','-nostdlib++','-UNDEBUG','-fno-exceptions','-std=c++17','-O2','-DDITHER_NO_MOTOR=1','-I'+str(OUT),str(ROOT/'tests/test_dither_firmware.cpp'),'-o',str(exe)],check=True,env=env)
subprocess.run([str(exe)],cwd=OUT,check=True)
print('PASS production firmware host state/consumer simulation (no devices)')


import sys
sys.path.insert(0,str(ROOT))
import convert_Dither_test_sd as converter
binary=max((p for p in OUT.glob('DITHER_*.bin') if converter.FOOTER.unpack(p.read_bytes()[-28:])[1:4]==(200,0,200)),key=lambda p:p.stat().st_mtime_ns)
result=converter.convert(binary,OUT/'firmware_raw.csv')
assert result['complete'] and result['recorded_samples']==200
print('PASS production firmware SD binary -> Python converter: 200 complete samples')

stop_exe=OUT/'test_dither_stop.exe'
subprocess.run([str(zig),'c++','-nostdlib++','-UNDEBUG','-fno-exceptions','-std=c++17','-O2','-DDITHER_NO_MOTOR=0','-I'+str(OUT),str(ROOT/'tests/test_dither_firmware.cpp'),'-o',str(stop_exe)],check=True,env=env)
subprocess.run([str(stop_exe)],cwd=OUT,check=True)
print('PASS production motor stop path with fake CAN: failure retains cause and locks restart')

for name in ('controller','mit_protocol','ring_buffer'):
    unit=OUT/f'test_dither_{name}.exe'
    subprocess.run([str(zig),'c++','-nostdlib++','-UNDEBUG','-fno-exceptions','-std=c++17','-O2',str(ROOT/f'tests/test_dither_{name}.cpp'),'-o',str(unit)],check=True,env=env)
    subprocess.run([str(unit)],check=True)
    print(f'PASS C++ unit: {name}')
