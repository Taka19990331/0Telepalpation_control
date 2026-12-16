#pragma once
#include <stdint.h>
// Shared with convert_Dither_test_sd.py: positive half, TX success, fresh feedback, sine.
enum DitherFlags:uint32_t {PHASE_POSITIVE=1,TX_OK=2,FEEDBACK_NEW=4,WAVE_SINE=8};
struct DitherSample {
 uint32_t timestampUs,sampleIndex,ditherTick,feedbackRxTimestampUs,feedbackSequence,feedbackAgeUs,cycleIndex,flags;
 uint16_t pCenterRaw,pCmdRaw,vCmdRaw,kpRaw,kdRaw,tauFFRaw,pFbRaw,vFbRaw,tauFbRaw,reserved;
 float tauPEstNm,tauDEstNm,tauCmdEstNm;
};
static_assert(sizeof(float)==4&&sizeof(DitherSample)==64,"DITHER1 record ABI mismatch");
