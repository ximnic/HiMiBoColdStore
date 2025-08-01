#include "r_cg_macrodriver.h"
#include "mytypedefine.h"
#include "indoorProxy.h"
#include "runstsmk.h"
#include "RS_ThermOff.h"
#include "executor.h"
#include "DIO.h"
#include "ChInvCompDriver.h"
#include "errorManager.h"
#include "mdmake.h"
#include "OutdoorProxy.h"
#include "BitIO.h"
#include "RS_Normal.h"
#include "OtherLoadControl.h"
#include "macrodefine.h"
#include "Sensors.h"
#include "EeValue1.h"
//#include "RS_Defrost.h" 
#include "RS_HeatDefrost.h" 
#include "WaterFlow.h"
#include "PmvDriver.h"
#include "OtherLoadControl.h"

u8 FirstPowerOn = 0;

/*************************************************
*  该主要状态负责掌握压缩机、风机等的开启时机问题 
*  判断条件有：内机Scode/外机工作模式/压缩机、风机是否允许开启/
*              压缩机最小停止时间/有无故障等 
*************************************************/
void RS_ThermOffRun(void)
{
  u8 tmpOnFlg = 0;
  u8 i, heatcnt = 0, coolcnt = 0;
    
  //判断四通阀是否要关闭  0
  XCT_SetAutoVal(&INVComp, 0);
  
  if (XCT_GetCurVal(&WV4) > 0)
  {
    if (IU.IDs[0]._TurnOnCmd && IU.IDs[0]._DVMode == MD_HEAT)
    {
      heatcnt++;
    }
    else if (IU.IDs[0]._TurnOnCmd && IU.IDs[0]._DVMode == MD_COOL)
    {
      coolcnt++;
    }
    
    if (OutdoorAttribute.WV4Type == WV4_ON_HEAT)
    {
      if (heatcnt == 0)
      {
        if (INVOnOffTime > 30*60)  //在制热关机状态下30Min后关闭四通阀 0
          XCT_SetAutoVal(&WV4, 0);
      }
    }
    else
    {
      if (coolcnt == 0)
      {
        if (INVOnOffTime > 30*60)  //在制冷关机状态下30Min后关闭四通阀 0
          XCT_SetAutoVal(&WV4, 0);
      }
    }
  }
  
  //XCT_SetAutoVal(&INVRelay, 0);
  
  if (!Errors.Affected.System)
  {
    if (GetOpMode() == MD_COOL)
    { //制冷时四通阀要关掉  0
      if (     IU.IDs[0]._ThermoOn > 0
            //&& INVOnOffTime >= 120  
            && INVOnOffTime >= 30 
            && (XCT_GetCurVal(&INVComp) == 0 rps) )
      {
        tmpOnFlg = 1;
        
        if (OutdoorAttribute.WV4Type == WV4_ON_HEAT)
        {
          XCT_SetAutoVal(&WV4, 0);
        }
      }
            
      //DefrostErrCnt = 0;      //制冷时,DefrostErrCnt要清零,0
      HeatDefrostErrCnt = 0;    //制冷时,DefrostErrCnt要清零,0
    }
    else if (GetOpMode() == MD_HEAT)
    { //制热时没有这样的条件 0
      if (     IU.IDs[0]._ThermoOn > 0 
            && INVOnOffTime >= 120  
            && (XCT_GetCurVal(&INVComp) == 0 rps))
      {
        if (OutdoorAttribute.WV4Type == WV4_OFF_HEAT)
        {
          //没有除霜故障时,四通阀要切换回制热,有故障时,不切 0
          //if (DefrostErrCnt == 0) 
          if (HeatDefrostErrCnt == 0) 
          {
            XCT_SetAutoVal(&WV4, 0);
          }
        }
        
        tmpOnFlg = 1;
      }
    }
    else
    {
      
    }
    
    if (tmpOnFlg)
    {
      //压缩机停机时间>满足压缩机停机时间 0
#ifdef Macro_SoftTestUsr 
      if (XCT_GetCurVal(&INVComp) == 0 rps)
#else
      if ((XCT_GetCurVal(&INVComp) == 0 rps)
        //&& (  (INVOnOffTime >= (u16)E2Data.Variables.StandbyHour * 60 && DefrostErrCnt == 0) 
        && (  (INVOnOffTime >= (u16)E2Data.Variables.StandbyHour * 60 && HeatDefrostErrCnt == 0) 
           // || (INVOnOffTime > 3 * 60 && DefrostErrCnt > 0 && OpMode == MD_HEAT) 
           || (INVOnOffTime > 3 * 60 && HeatDefrostErrCnt > 0 && OpMode == MD_HEAT) 
           //|| (FirstPowerOn == 0 && INVOnOffTime >= 60)
           || (FirstPowerOn == 0 && INVOnOffTime >= 30)
           || (FirstPowerOn == 1 && INVOnOffTime >= (u16)E2Data.Variables.StandbyHour * 60))
        && IsResetFinish(&PMV1)
        /* && OutdoorAttribute.WaterModulerType != NOTSURE */ 
        /* && WaterFlowState1 == WATERFLOWNORMAL */ 
        /* && E2Param.IndoorParamValue.PumpStopType < 3 */ 
        && SysPreHeat.PreHeatState==0
        && INVOnOffTime >= 60)
#endif
      {
        SetAutoVal(&PMV1, 480);
          
        if (GetCurVal(&PMV1) == 480 )
        {
          //if (DefrostErrCnt == 0 && !DEF_REQ_MS)  //如果没有强制除霜或者除霜过程中压缩机驱动故障,则正常启动0 
          //if (DefrostErrCnt == 0 && !DEF_REQ_MS)  //如果没有强制除霜或者除霜过程中压缩机驱动故障,则正常启动,0,
          if (HeatDefrostErrCnt == 0 && !HEAT_DEF_REQ_MS)  //如果没有强制除霜或者除霜过程中压缩机驱动故障,则正常启动0,
          {
            SetRunSts(RS_STARTUP);
          }
          else
          {
            //DEF_REQ_MS = 0; 
            HEAT_DEF_REQ_MS = 0;
            SetRunSts(RS_HEAT_DEFROST);  //如果遇到除霜过程中压缩机故障停机的,直接进入到除霜运行 0
          }
          
          TMR_Stop(RunSts.TMR);
          TMR_SetVal(RunSts.TMR, 0);
          TMR_Stop(RunSts.TMR2);
          TMR_SetVal(RunSts.TMR2, 0);
          RunSts.Step = 0;
          FirstPowerOn = 1;
        }
      }
    }
    else
    {
      //if (DEF_REQ_MS && IsResetFinish(&PMV1))  
      if (HEAT_DEF_REQ_MS && IsResetFinish(&PMV1))  
      {
        DisableOffForDfrst = 1;       
        if (WaterFlowState == WATERFLOWNORMAL)
        {
          //DEF_REQ_MS = 0; 
          HEAT_DEF_REQ_MS = 0; 
          SetRunSts(RS_HEAT_DEFROST);  //如果遇到除霜过程中压缩机故障停机的,直接进入到除霜运行0   
          TMR_Stop(RunSts.TMR);
          TMR_SetVal(RunSts.TMR, 0);
          TMR_Stop(RunSts.TMR);
          TMR_SetVal(RunSts.TMR, 0);
          RunSts.Step = 0;
          FirstPowerOn = 1;   
        }
      }
    }
  }
  else
  {
    DisableOffForDfrst = 0;
    SetRunSts(RS_ERROROFF);
    RunSts.Step = 1;
  }
}

