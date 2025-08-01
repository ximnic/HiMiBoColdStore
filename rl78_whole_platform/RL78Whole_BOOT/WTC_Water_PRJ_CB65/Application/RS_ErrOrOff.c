#include "r_cg_macrodriver.h"
#include "mytypedefine.h"
#include "indoorProxy.h"
#include "runstsmk.h"
#include "RS_ErrOrOff.h"
#include "executor.h"
//#include "fandriver.h"
#include "DIO.h"
#include "ChInvCompDriver.h"
#include "errorManager.h"
#include "EEV_Control.h"
#include "Sensors.h"
#include "PmvDriver.h"
#include "OtherLoadControl.h"
#include "IdrFanCtrl.h"

void RS_ErrOrOffRun(void)
{
  if (RunSts.Step == 0)
  {
    XCT_SetAutoVal(&INVComp, 0 rps);
    TMR_Start(RunSts.TMR);
    if (TMR_GetVal(RunSts.TMR) > 60)
    {
      ResetEEVToOffStep();
      RunSts.Step = 1;
      TMR_Stop(RunSts.TMR);
      TMR_Stop(RunSts.TMR2);
      TMR_SetVal(RunSts.TMR, 0);
      TMR_SetVal(RunSts.TMR2, 0);
    }
  }
  else
  {
    TMR_Stop(RunSts.TMR);
    TMR_Stop(RunSts.TMR2);
    TMR_SetVal(RunSts.TMR, 0);
    TMR_SetVal(RunSts.TMR2, 0);
    XCT_SetAutoVal(&INVComp, 0 rps);
    SetAutoVal(&PMV1, 0);
    SetFanCmd(0);
    SetIdrFanCmd(0);
    SetDCFan1Level(0);
    SetDCFan2Level(0);
    //Check Errors
    if (!Errors.Affected.System)
    {
      //如果当前没有故障,则跳转到RS_ThermOFF状态去 0
      SetRunSts(RS_THERMOFF);
      RunSts.Step = 0;
    }
    else
    {
      //如果当前有故障,则判断最严重故障的等级 0
      //故障等级不影响开机,则跳转到RS_ThermOff
      //如果是内机故障,直接进入RS_ThermOff中 
      //SetRunSts(RS_THERMOFF);
    }
  }
}

