#include "r_cg_macrodriver.h"
#include "mytypedefine.h"
#include "rs_initial.h"
#include "runstsmk.h"
#include "BITIO.h"

//Ö´ÐÐInitial×´Ì¬ 0
void RS_InitialRun(void)
{
  SetRunSts(RS_ERROROFF);
  RunSts.Step = 1;
  TMR_Stop(RunSts.TMR);
  ///TMR_Start(RunSts.TMR2);
  TMR_Stop(RunSts.TMR2);
  TMR_SetVal(RunSts.TMR, 0);
  TMR_SetVal(RunSts.TMR2,0);
}

