#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "../firmware/AK80_Leptrino_RFOB_control_v2/trans_controller.h"
static bool near(float a,float b,float tolerance=5e-5f) { return fabsf(a-b)<=tolerance; }
int main() {
 TransController c;
 assert(near(c.configuredKr(),.5f) && !c.feedbackEnabled());
 assert(c.update(100).limitedTorqueNm==0);
 c.setFeedback(true); auto out=c.update(2);
 assert(near(out.effectiveKr,.00025f,1e-7f));
 for(int i=1;i<2001;i++) out=c.update(2);
 assert(near(out.effectiveKr,.5f) && near(out.limitedTorqueNm,1));
 assert(c.setGain(-2)); out=c.update(2); assert(near(out.effectiveKr,.49875f));
 for(int i=1;i<2001;i++) out=c.update(2);
 assert(near(out.effectiveKr,-2) && near(out.limitedTorqueNm,-4));
 c.setFeedback(false); assert(c.update(100).limitedTorqueNm==0);
 assert(c.setGain(100)); c.setFeedback(true);
 for(int i=0;i<2001;i++) out=c.update(100);
 assert(out.saturated && !out.slewLimited && near(out.limitedTorqueNm,7.5f));
 out=c.update(-100); assert(out.saturated && near(out.limitedTorqueNm,-7.5f));
 TransControllerConfig cfg; cfg.slewLimitNmS=2;
 TransController slew(cfg); assert(slew.setGain(100)); slew.setFeedback(true);
 out=slew.update(1000); assert(out.saturated && out.slewLimited && near(out.limitedTorqueNm,.001f));
 slew.setFeedback(false); assert(slew.update(1000).limitedTorqueNm==0);
 assert(!c.setGain(NAN) && !c.setGain(INFINITY) && !c.setGain(-INFINITY));
 const float invalid[]={NAN,INFINITY,-INFINITY};
 for(float bad:invalid) { c.reset(); c.setFeedback(true); out=c.update(bad); assert(out.fault && !c.feedbackEnabled() && c.faulted()); c.setFeedback(true); assert(!c.feedbackEnabled()); }
 c.reset(); assert(near(c.configuredKr(),.5f) && !c.faulted());
 uint16_t previous=0; const float values[]={-100,-7.5f,-.01f,0,.01f,7.5f,100};
 for(unsigned i=0;i<sizeof(values)/sizeof(values[0]);++i) { auto code=transTorqueCode(values[i]); assert(fabsf(transTorqueFromCode(code))<=7.5f); if(i) assert(code>=previous); previous=code; }
 assert(transTorqueCode(0)==2047);
 puts("PASS: KR 0.5, signed finite gains, 1s ramp, +/-7.5 saturation, disabled/enabled slew, fault latch, MIT quantization");
}
