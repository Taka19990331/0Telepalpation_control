#include <assert.h>
#include <math.h>
#include <limits>
#include "../firmware/AK80_Leptrino_RFOB_control_v2/trans_controller.h"

static bool near(float a, float b, float tolerance = 1e-6f) {
  return fabsf(a-b) <= tolerance;
}

int main() {
  TransControllerConfig config;
  config.slewLimitNmS = 10000.0f;
  TransController controller(config);

  assert(!controller.feedbackEnabled());
  TransControllerOutput out = controller.update(2.0f);
  assert(near(out.effectiveKr,0.0f) && near(out.limitedTorqueNm,0.0f));

  assert(controller.setGain(0.1f));
  controller.setFeedback(true);
  out=controller.update(2.0f);
  assert(near(out.effectiveKr,0.0005f));
  for(int i=0;i<199;i++) out=controller.update(2.0f);
  assert(near(out.effectiveKr,0.1f));
  assert(controller.setGain(0.5f));
  out=controller.update(2.0f);
  assert(near(out.effectiveKr,0.1005f));
  assert(controller.setGain(0.0f));
  out=controller.update(2.0f);
  assert(near(out.effectiveKr,0.1f));

  controller.setFeedback(false);
  assert(near(controller.effectiveKr(),0.0f));
  out=controller.update(-100.0f);
  assert(near(out.limitedTorqueNm,0.0f));
  assert(controller.setGain(1.0f));
  controller.setFeedback(true);
  for(int i=0;i<10;i++) out=controller.update(100.0f);
  assert(out.limitedTorqueNm >= 0.0f && out.limitedTorqueNm <= 0.3f);
  assert(out.saturated);
  for(int i=0;i<20;i++) out=controller.update(-100.0f);
  assert(out.saturated && out.limitedTorqueNm >= -0.3f && out.limitedTorqueNm <= 0.3f);

  TransControllerConfig slewConfig;
  TransController slewController(slewConfig);
  assert(slewController.setGain(1.0f));
  slewController.setFeedback(true);
  out=slewController.update(1000.0f);
  assert(out.saturated && out.slewLimited);
  assert(near(out.limitedTorqueNm,0.001f));
  slewController.setFeedback(false);
  assert(near(slewController.effectiveKr(),0.0f));
  out=slewController.update(-1000.0f);
  assert(near(out.limitedTorqueNm,0.0f));

  const float values[] = {-1.0f,-0.3f,-0.01f,0.0f,0.01f,0.3f,1.0f};
  uint16_t previous=0;
  for(unsigned i=0;i<sizeof(values)/sizeof(values[0]);i++) {
    const uint16_t code=transTorqueCode(values[i],0.3f);
    const float decoded=transTorqueFromCode(code);
    assert(isfinite(decoded) && fabsf(decoded)<=0.3f);
    if(i) assert(code>=previous);
    previous=code;
  }
  assert(transTorqueCode(0.0f,0.3f)==2047u); // preserve the legacy zero frame code

  controller.reset();
  assert(!controller.feedbackEnabled() && near(controller.configuredKr(),0.1f));
  assert(!controller.setGain(NAN) && !controller.setGain(INFINITY));
  controller.setFeedback(true);
  out=controller.update(NAN);
  assert(out.fault && !controller.feedbackEnabled());
  controller.reset(); controller.setFeedback(true);
  out=controller.update(INFINITY);
  assert(out.fault && !controller.feedbackEnabled());
  return 0;
}
