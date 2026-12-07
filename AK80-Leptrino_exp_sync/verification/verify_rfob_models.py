"""Offline verification only. Never opens serial or uploads firmware."""
from pathlib import Path
import os
import subprocess
import sys
ROOT=Path(__file__).resolve().parents[1]
WORK=ROOT.parent
OUT=WORK/'build/rfob_models_verification'
OUT.mkdir(parents=True,exist_ok=True)
ZIG=WORK/'controller_implementation/trans_ctrl_notch1/.tools/ziglang/zig.exe'
env=dict(os.environ,ZIG_GLOBAL_CACHE_DIR=str(OUT/'zig_cache'),TEMP=str(OUT),TMP=str(OUT))
def compile_run(source,name):
    exe=OUT/(name+'.exe')
    subprocess.run([str(ZIG),'c++','-nostdlib++','-std=c++17','-O2','-ffp-contract=off',str(source),'-o',str(exe)],check=True,env=env)
    subprocess.run([str(exe)],check=True)
compile_run(ROOT/'verification/rfob_legacy_compare.cpp','replay')
firmware=ROOT/'firmware/AK80_Leptrino_RFOB_control_v2'
ino=(firmware/'AK80_Leptrino_RFOB_control_v2.ino').read_text()
branch=ino.split('} else if (command=="ACQ_MODEL" || command.startsWith("ACQ_MODEL ")) {',1)[1].split('} else if (command == "KEEPALIVE")',1)[0]
source=r'''
#include <stdio.h>
#include <string.h>
#include "MODEL_HEADER"
struct Command { const char* text; bool operator==(const char* other) const { return strcmp(text,other)==0; } };
struct SerialMock { const char* reply=""; void println(const char* line) { reply=line; } } Serial;
struct Estimator { int resets=0; void reset() { ++resets; } } estimator,legacyEstimator;
enum RunState { IDLE, WAIT_FEEDBACK, AVERAGING, RUNNING, STOPPING, STOPPED };
RunState runState=IDLE;
bool experimentActive=false,startRequested=false,recording=false,acqFeedback=false;
namespace BackdriveSDLogger { bool isRecording() { return recording; } }
void noInterrupts() {} void interrupts() {}
void selectModel(Command command) { BRANCH }
int main() {
  selectModel({"ACQ_MODEL LEGACY"});
  if (strcmp(Serial.reply,"ACK,ACQ_MODEL") || strcmp(rfobModelId(),"legacy_Stribeck_Q1") || acqFeedback || estimator.resets!=1 || legacyEstimator.resets!=1) return 1;
  if (!strstr(rfobModelMetadata(),rfobParameterHash())) return 2;
  selectModel({"ACQ_MODEL BAD"}); if (strcmp(Serial.reply,"ERROR,INVALID_MODEL")) return 3;
  for (unsigned i=1;i<=8;++i) {
    runState=i<=5 ? RunState(i) : IDLE;
    experimentActive=i==6; startRequested=i==7; recording=i==8;
    selectModel({"ACQ_MODEL LUGRE"});
    if (strcmp(Serial.reply,"ERROR,NOT_IDLE") || strcmp(rfobModelId(),"legacy_Stribeck_Q1") || legacyEstimator.resets!=1) return 4;
  }
  runState=IDLE; experimentActive=startRequested=recording=false;
  selectModel({"ACQ_MODEL LUGRE"});
  if (strcmp(Serial.reply,"ACK,ACQ_MODEL") || strcmp(rfobModelId(),"v2_Q2") || acqFeedback || legacyEstimator.resets!=2) return 5;
  if (!strstr(rfobModelMetadata(),rfobParameterHash())) return 6;
  puts("PASS: firmware ACQ_MODEL branch, eight busy states, invalid model, reset, no feedback activation, metadata identity");
}
'''
source=source.replace('MODEL_HEADER',(firmware/'rfob_models.h').as_posix()).replace('BRANCH',branch)
cpp=OUT/'command.cpp';cpp.write_text(source)
compile_run(cpp,'command')
subprocess.run([sys.executable,'-m','unittest','discover','-s',str(ROOT/'tests')],check=True,cwd=WORK)
