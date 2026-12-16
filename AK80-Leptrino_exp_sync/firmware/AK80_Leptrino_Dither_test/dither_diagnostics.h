#pragma once
#include <stdint.h>
struct DitherDiagnostics {
 uint32_t controlCount=0,controlMax=0,periodCount=0,periodMin=UINT32_MAX,periodMax=0;
 uint64_t controlSum=0,periodSum=0;
 uint32_t commMax=0,rxMax=0,overruns=0,rxAgeMax=0,txFailures=0,txQueueMax=0;
 uint32_t plotSent=0,plotDropped=0,plotWriteErrors=0,plotDecimated=0,plotBacklogMax=0;
 uint32_t sdWriteErrors=0,sdWriteMax=0;
 void reset(){*this=DitherDiagnostics{};}
 void execution(uint32_t us){++controlCount;controlSum+=us;if(us>controlMax)controlMax=us;}
 void period(uint32_t us){++periodCount;periodSum+=us;if(us<periodMin)periodMin=us;if(us>periodMax)periodMax=us;}
};
static DitherDiagnostics diagnostics;
