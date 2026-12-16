#pragma once
#include <Arduino.h>
#include <stdio.h>
#include "usb_dev.h"
#include "usb_serial.h"
#include "dither_ring_buffer.h"
#include "dither_parameters.h"
#include "dither_diagnostics.h"
// Current conversion is disabled until an output-shaft-equivalent KT is documented.
#ifndef DITHER_KT_EQ
#define DITHER_KT_EQ 0.0
#endif
#ifndef DITHER_KT_SOURCE
#define DITHER_KT_SOURCE "unverified"
#endif
static bool plotEnabled=false;
static uint32_t plotHz=100;
enum PlotSelection {PLOT_ALL,PLOT_TORQUE,PLOT_CURRENT,PLOT_POSITION,PLOT_RAW};
static PlotSelection plotSelection=PLOT_ALL;
inline int formatPlotLine(const DitherSample& s,char* line,size_t size){
 const double scale=DitherParameters::POSITION_LSB_RAD*57.29577951308232;
 const double q=(int32_t(s.pCmdRaw)-s.pCenterRaw)*scale;
 const double f=(int32_t(s.pFbRaw)-s.pCenterRaw)*scale;
 const double torque=decodeMIT(s.tauFbRaw,-32,32,12);
 switch(plotSelection){
 case PLOT_RAW:return snprintf(line,size,"p_ref_raw:%u\tp_fb_raw:%u\tv_fb_raw:%u\ttau_fb_raw:%u\n",s.pCmdRaw,s.pFbRaw,s.vFbRaw,s.tauFbRaw);
 case PLOT_POSITION:return snprintf(line,size,"q_ref_deg:%.4f\tq_fb_deg:%.4f\n",q,f);
 case PLOT_TORQUE:return snprintf(line,size,"tau_cmd_est_Nm:%.5f\ttau_fb_Nm:%.5f\n",s.tauCmdEstNm,torque);
 case PLOT_CURRENT:return snprintf(line,size,"i_cmd_est_A:%.5f\ti_fb_est_A:%.5f\n",s.tauCmdEstNm/DITHER_KT_EQ,torque/DITHER_KT_EQ);
 default:return snprintf(line,size,"q_ref_deg:%.4f\tq_fb_deg:%.4f\ttau_cmd_est_Nm:%.5f\ttau_fb_Nm:%.5f\n",q,f,s.tauCmdEstNm,torque);
 }
}
// A single DMA staging buffer bypasses usb_serial_write's host-wait loop.
// Uses the same Teensy 1.60 CDC endpoint scheduler as the core; no core edits.
// Never reuses a descriptor while the controller owns it.
static transfer_t plotTransfer __attribute__((aligned(32)))={};
DMAMEM static uint8_t plotStage[192] __attribute__((aligned(32)));
static bool plotPending=false;
inline void servicePlotTransport(){
 if(!usb_configuration){plotPending=false;return;} // endpoint queues reset on USB reset
 if(plotPending){const uint32_t state=usb_transfer_status(&plotTransfer);
  if(!(state&0x80)){if(state&0x68)++diagnostics.plotWriteErrors;else ++diagnostics.plotSent;plotPending=false;}}
}
inline bool submitPlotLine(const char* line,size_t length){
 servicePlotTransport();
 if(!usb_configuration||plotPending)return false;
 memcpy(plotStage,line,length);
 usb_prepare_transfer(&plotTransfer,plotStage,length,0);
 arm_dcache_flush_delete(plotStage,sizeof(plotStage));
 usb_transmit(CDC_TX_ENDPOINT,&plotTransfer);plotPending=true;return true;
}
inline void servicePlotter(){
 const uint32_t backlog=DitherRing::available();if(backlog>diagnostics.plotBacklogMax)diagnostics.plotBacklogMax=backlog;
 DitherSample s{};
 for(uint32_t n=0;n<64;++n){
  if(!DitherRing::pop(s))break;
  if(!plotEnabled)continue; // Always drain MANUAL, including PLOT OFF.
  if(s.sampleIndex%(2000/plotHz)){++diagnostics.plotDecimated;continue;}
  // Discard display backlog older than 100 ms, never replay an old waveform.
  if(DitherRing::available()>200){++diagnostics.plotDropped;continue;}
  if(!Serial){++diagnostics.plotDropped;continue;}
  char line[192];const int len=formatPlotLine(s,line,sizeof(line));
  if(len<=0||size_t(len)>=sizeof(line)||Serial.availableForWrite()<len){++diagnostics.plotDropped;continue;}
  if(!submitPlotLine(line,size_t(len)))++diagnostics.plotDropped;
 }
}
