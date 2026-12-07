
#include <stdio.h>
#include <string.h>
#include "C:/0Telepalpation_control/AK80-Leptrino_exp_sync/firmware/AK80_Leptrino_RFOB_control_v2/rfob_models.h"
struct Command { const char* text; bool operator==(const char* other) const { return strcmp(text,other)==0; } };
struct SerialMock { const char* reply=""; void println(const char* line) { reply=line; } } Serial;
struct Estimator { int resets=0; void reset() { ++resets; } } estimator,legacyEstimator;
enum RunState { IDLE, WAIT_FEEDBACK, AVERAGING, RUNNING, STOPPING, STOPPED };
RunState runState=IDLE;
bool experimentActive=false,startRequested=false,recording=false,acqFeedback=false;
namespace BackdriveSDLogger { bool isRecording() { return recording; } }
void noInterrupts() {} void interrupts() {}
void selectModel(Command command) { 
    if (experimentActive || runState!=IDLE || startRequested || BackdriveSDLogger::isRecording()) {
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
   }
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
