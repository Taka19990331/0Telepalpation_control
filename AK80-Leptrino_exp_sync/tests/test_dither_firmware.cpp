#include <assert.h>
#include "../firmware/AK80_Leptrino_Dither_test/AK80_Leptrino_Dither_test.ino"
static void command(const char* text){char buf[96];strcpy(buf,text);handleCommand(buf);}
static void step(){hostUs+=100;communicationISR();loop();}
int main(){
#if DITHER_NO_MOTOR
 setup();assert(operationMode==OperationMode::MANUAL&&hostSdBegins==0&&hostCanWrites==0);
 command("S");assert(startRequested);for(unsigned i=0;i<5;++i)step();assert(runState==START_DELAY);
 command("MODE ACQUISITION");assert(operationMode==OperationMode::MANUAL);
 command("AMP 2");assert(config.amplitudeSteps==8);
 for(unsigned i=0;i<270000&&experimentActive;++i)step();
 assert(!experimentActive&&runState==IDLE&&completedRuns==1&&status==COMPLETE);
 assert(controlTick==40000&&DitherRing::attempted==40000&&DitherRing::dropped==0&&DitherRing::available()==0);
 assert(hostSdBegins==0&&hostCanWrites==0); // MANUAL PLOT OFF still consumes every sample.
 command("KP 20");assert(config.directGains&&config.gains.kp==20);
 command("FN 10");assert(!config.directGains&&fabs(config.gains.kp-46.113160466945736)<1e-10);
 command("FN 100");assert(config.naturalFrequencyHz==10); // reject, don't clip
 // Exercise the actual byte parser: L inside MANUAL/PLOT must not be eaten by LOG parser.
 Serial.inject("MODE ACQUISITION\nMODE MANUAL\nPLOT OFF\n");loop();
 assert(operationMode==OperationMode::MANUAL&&!plotEnabled);
 command("DELAY 0");command("S");for(unsigned i=0;i<5;++i)step();command("X");for(unsigned i=0;i<5;++i)step();
 assert(runState==IDLE&&status==USER_ABORT&&!restartLocked);
 // ACQUISITION consumes the same ring, writes exactly the dither samples, then finalizes.
 command("MODE ACQUISITION");command("DURATION 0.1");command("INIT");
 assert(hostSdBegins==1&&!plotEnabled);
 for(unsigned i=0;i<12000&&experimentActive;++i)step();
 assert(!experimentActive&&completedRuns==1&&DitherRing::attempted==200&&DitherRing::dropped==0);
 assert(DitherSDLogger::recorded()==200&&!DitherRing::available());
 DitherSDLogger::LogHeader header{};assert(DitherSDLogger::validFile(DitherSDLogger::filename(),header));
 assert(header.recordBytes==64&&hostCanWrites==0&&Serial.writes==0);
 // Failed SD writes cannot produce a normal completion event.
 command("INIT");hostSdWriteFail=true;
 for(unsigned i=0;i<12000&&experimentActive;++i)step();
 assert(!experimentActive&&completedRuns==0&&status==SD_FAILED&&DitherSDLogger::failed());
 hostSdWriteFail=false;
 // Plotter backpressure is bounded and leaves the producer running.
 operationMode=OperationMode::MANUAL;DitherRing::reset();plotEnabled=true;
 DitherSample sample{};sample.pCenterRaw=sample.pFbRaw=32768;sample.pCmdRaw=32776;
 DitherRing::push(sample);servicePlotter();assert(plotPending);
 for(unsigned i=0;i<100;++i)DitherRing::push(sample);
 servicePlotter();assert(DitherRing::available()==36);servicePlotter();assert(!DitherRing::available());
 usb_configuration=0;servicePlotTransport();assert(!plotPending);
 restartLocked=true;command("S");assert(!startRequested&&!experimentActive);
 // Ring loss must not be reported as a complete acquisition.
 restartLocked=false;operationMode=OperationMode::ACQUISITION;command("DURATION 3");command("INIT");
 for(unsigned i=0;i<50000&&runState!=STOPPED;++i){hostUs+=100;communicationISR();} // intentionally no consumer
 assert(runState==STOPPED&&DitherRing::dropped>0);loop();
 assert(!experimentActive&&completedRuns==0);
 puts("PASS MANUAL 40000 samples, mode exclusion, PLOT OFF drain, ACQUISITION SD, abort, SD failure, USB backpressure, restart lock");
#else
 setup();hostCanResult=0;runState=DITHER_RUNNING;status=USER_ABORT;
 beginStop(USER_ABORT,hostUs);
 for(unsigned i=0;i<210&&runState!=STOPPED;++i){hostUs+=500;serviceStop(hostUs);}
 assert(runState==STOPPED&&restartLocked&&status==USER_ABORT);
 runState=IDLE;communicationOnline=true;experimentActive=false;startRequested=false;
 command("S");assert(!startRequested&&!experimentActive);
#endif
}
