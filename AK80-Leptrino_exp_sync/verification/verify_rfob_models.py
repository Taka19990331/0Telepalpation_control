"""Offline verification only. Never opens serial or uploads firmware."""
from pathlib import Path
import os
import subprocess
import sys
ROOT=Path(__file__).resolve().parents[1]
WORK=ROOT.parent
OUT=Path(os.environ.get('RFOB_VERIFY_OUT', str(WORK/'build/rfob_models_verification/integrated'))).resolve()
OUT.mkdir(parents=True,exist_ok=True)
ZIG=WORK/'controller_implementation/trans_ctrl_notch1/.tools/ziglang/zig.exe'
env=dict(os.environ,PYTHONDONTWRITEBYTECODE='1',ZIG_GLOBAL_CACHE_DIR=str(OUT/'zig_cache'),TEMP=str(OUT),TMP=str(OUT))
def compile_run(source,name):
    exe=OUT/(name+'.exe')
    subprocess.run([str(ZIG),'c++','-nostdlib++','-std=c++17','-fno-threadsafe-statics','-O2','-ffp-contract=off',str(source),'-o',str(exe)],check=True,env=env)
    subprocess.run([str(exe)],check=True)
compile_run(ROOT/'verification/rfob_legacy_compare.cpp','replay')
firmware=ROOT/'firmware/AK80_Leptrino_RFOB_control_v2'
ino=(firmware/'AK80_Leptrino_RFOB_control_v2.ino').read_text()
# Test the production parser/session functions verbatim with host hardware stubs.
functions=ino.split('const char* modeName(OperationMode mode)',1)[1].split('void loop()',1)[0]
functions='const char* modeName(OperationMode mode)'+functions
source=(ROOT/'tests/rfob_firmware_host.cpp.in').read_text()
source=source.replace('MODEL_HEADER',(firmware/'rfob_models.h').as_posix()).replace('CONTROLLER_HEADER',(firmware/'trans_controller.h').as_posix()).replace('/*ACTUAL_FUNCTIONS*/',functions)
# Avoid a C++ runtime dependency in this C stdlib-only host harness.
source=source.replace('for(const char* model: {"LEGACY","LUGRE"}) {','const char* models[]={"LEGACY","LUGRE"}; for(const char* model: models) {')
unwrap=ino.split('double previousWrappedPositionRad =',1)[1].split('inline constexpr MotorFrame packRawCommand',1)[0]
unwrap='constexpr float POSITION_WRAP_RANGE_RAD=25.0f;\ndouble previousWrappedPositionRad ='+unwrap
estimate='const EstimatorOutput estimate='+ino.split('const EstimatorOutput estimate=',1)[1].split(';',1)[0]+';'
source=source.replace('/*ACTUAL_UNWRAP*/',unwrap).replace('/*ACTUAL_ESTIMATE*/',estimate)
stop='void beginStop(uint32_t reason, uint32_t now) {'+ino.split('void beginStop(uint32_t reason, uint32_t now) {',1)[1].split('void simulateFeedback',1)[0]
report='void reportStoppedRun() {'+ino.split('void reportStoppedRun() {',1)[1].split('bool setupCAN()',1)[0]
loop='void loop() {'+ino.split('void loop() {',1)[1]
source=source.replace('/*ACTUAL_STOP*/',stop).replace('/*ACTUAL_REPORT*/',report).replace('/*ACTUAL_LOOP*/',loop)
cpp=OUT/'command.cpp';cpp.write_text(source)
compile_run(cpp,'command')
compile_run(ROOT/'tests/test_trans_controller.cpp','trans_controller')
subprocess.run([sys.executable,'-m','unittest','discover','-s',str(ROOT/'tests')],check=True,cwd=WORK)
