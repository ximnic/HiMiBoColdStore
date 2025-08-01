#include "r_cg_macrodriver.h"
#include "mytypedefine.h"
#include "executor.h"
#include "ErrorManager.h"
#include "outdoorProxy.h"
#include "Sensors.h"
#include "RS_OilReturn.h"
#include "ChInvCompDriver.h"
#include "IndoorProxy.h"
#include "MDMake.h"
#include "RunStsMk.h"
#include "PmvDriver.h"
#include "INVCompLmtManager.h"
#include "IndoorProxy.h"
#include "DIO.h"
#include "EEV_Control.h"
#include "QuietRun.h"
#include "EEValue1.h"

void SetOilFrqSpeed(void);
u8 isOilRunCompSatisfy(void);
u16 OilRunSec = 0;

static u16 FormalInvCompRps = 0;
static u16 FormalEEVPls = 0;
static u16 OilQuitCnt = 0;

void RS_OilReturnRun(void)
{
  static u8 LimitFlg = 0;
  s16 s16ToutdefApp = 0;

  if ( SNS_ToutDef.isRev )
    s16ToutdefApp = MyTcm;
  else
    s16ToutdefApp = MyToutDef;
  
  /************************
  *   检查是否有故障保护
  ************************/
  if (   Errors.Affected.System
         || (IsAllIndoorErrorAndOff()))
  {
    LimitFlg = 0;
    OilRunSec = 0;
    if (XCT_GetCurVal(&INVComp) != 0)
    {
      TMR_Stop(RunSts.TMR);
      TMR_SetVal(RunSts.TMR, 0);
      SetCompIncSpeed(INV_HIGH);
      XCT_SetAutoVal(&INVComp, 0);
      DisableIUThermoOff = RESET;
      return;
    }
    else
    {
      XCT_SetAutoVal(&INVComp, 0);
      TMR_Stop(RunSts.TMR);
      TMR_SetVal(RunSts.TMR, 0);
      ResetEEVToOffStep();
      IUctl_OilRetFlg = 0;
      RunSts.Step = 0;
      RunSts.Val = RS_ERROROFF;
      DisableIUThermoOff = RESET;
      return;
    }
  }

  if (RunSts.Step == 0)
  {
    LimitFlg = 0;
    FormalInvCompRps = XCT_GetAutoVal(&INVComp);
    FormalEEVPls = GetCurVal(&PMV1);

    DisableIUThermoOff = SET;
    RunSts.Step = 1;
    IUctl_OilRetFlg = 1;
  }

  /************************
  * 正常运行
  ************************/
  //STEP0:升频至回油频率 0
  else if (RunSts.Step == 1)
  {
    //开电子膨胀阀到指定开度  0
    if (OpModeIs(MD_COOL))
    {
      SetAutoVal(&PMV1, (u16)E2Data.Variables.CoolOilEEVPls * 2);
    }
    else
    {
      SetAutoVal(&PMV1, (u16)E2Data.Variables.HeatOilEEVPls * 2);
    }

    if (OpModeIs(MD_COOL) && GetCurVal(&PMV1) == (u16)E2Data.Variables.CoolOilEEVPls * 2)
    {
      TMR_Start(RunSts.TMR);
    }
    else if (OpModeIs(MD_HEAT) && GetCurVal(&PMV1) == (u16)E2Data.Variables.HeatOilEEVPls * 2)
    {
      TMR_Start(RunSts.TMR);
    }

    if (TMR_GetVal(RunSts.TMR) > 5)
    {
      if (MostSeriousLmt == COMP_RPS_NORMAL)
      {
        if (OpMode == MD_COOL)
        {
          //压缩机开到指定开度------这里要不要先把电子膨胀阀开到位再快速升频？这里应该斟酌下 0
          if (XCT_GetCurVal(&INVComp) != (u16)E2Data.Variables.CoolOilRetRps rps)
          {
            if (   (u16)E2Data.Variables.CoolOilRetRps rps <= (u16)80 rps
                   && (u16)E2Data.Variables.CoolOilRetRps rps >= (u16)45 rps)
            {
              XCT_SetAutoVal(&INVComp, (u16)E2Data.Variables.CoolOilRetRps rps);
            }
            else
            {
              XCT_SetAutoVal(&INVComp, (u16)60 rps);
            }
            SetOilFrqSpeed();
          }
        }
        else if (OpMode == MD_HEAT)
        {
          //压缩机开到指定开度------这里要不要先把电子膨胀阀开到位再快速升频？这里应该斟酌下 0
          if (XCT_GetCurVal(&INVComp) != (u16)E2Data.Variables.HeatOilRetRps rps)
          {
            if (   (u16)E2Data.Variables.HeatOilRetRps rps <= (u16)80 rps
                   && (u16)E2Data.Variables.HeatOilRetRps rps >= (u16)45 rps)
            {
              XCT_SetAutoVal(&INVComp, (u16)E2Data.Variables.HeatOilRetRps rps);
            }
            else
            {
              XCT_SetAutoVal(&INVComp, (u16)60 rps);
            }
            SetOilFrqSpeed();
          }
        }

        //满足条件,进入回油运行 0
        if (isOilRunCompSatisfy()
            || IsInvCompHoldOrFallProtect()
            || TMR_GetVal(RunSts.TMR) > 30)
        {
          RunSts.Step++;
          TMR_SetVal(RunSts.TMR, 0);
          TMR_Start(RunSts.TMR);
          TMR_SetVal(RunSts.TMR2, 0);
          TMR_Start(RunSts.TMR2);
        }
      }
      else
      {
        XCT_SetAutoVal(&INVComp, INVComp.Current);
        RunSts.Step++;
        TMR_SetVal(RunSts.TMR, 0);
        TMR_Start(RunSts.TMR);
        TMR_SetVal(RunSts.TMR2, 0);
        TMR_Start(RunSts.TMR2);
      }
    }
  }
  //STEP2:判断回油频率正常运行以及退出 0
  else if (RunSts.Step == 2)
  {
    //限频判断,如果无频率限制,则升频  0
    if (MostSeriousLmt == COMP_RPS_NORMAL)
    {
      LimitFlg = 0;
      if (!isOilRunCompSatisfy() && TMR_GetVal(RunSts.TMR2) > 30) //遇到限制频率后,稳定30s
      {
        SetOilFrqSpeed();
        if (OpMode == MD_COOL)
        {
          if (   (u16)E2Data.Variables.CoolOilRetRps rps <= (u16)80 rps
                 && (u16)E2Data.Variables.CoolOilRetRps rps >= (u16)45 rps)
          {
            XCT_SetAutoVal(&INVComp, (u16)E2Data.Variables.HeatOilRetRps rps);
          }
          else
          {
            XCT_SetAutoVal(&INVComp, (u16)60 rps);
          }
        }
        else if (OpMode == MD_HEAT)
        {
          if (   (u16)E2Data.Variables.HeatOilRetRps rps <= (u16)80 rps
                 && (u16)E2Data.Variables.HeatOilRetRps rps >= (u16)45 rps)
          {
            XCT_SetAutoVal(&INVComp, (u16)E2Data.Variables.HeatOilRetRps rps);
          }
          else
          {
            XCT_SetAutoVal(&INVComp, (u16)60 rps);
          }
        }
      }
    }
    else
    {
      TMR_SetVal(RunSts.TMR2, 0);
      TMR_Start(RunSts.TMR2);
      if (LimitFlg == 0)
      {
        XCT_SetAutoVal(&INVComp, INVComp.Current);
        LimitFlg = 1;
      }
    }

    //判断退出回油条件 0
    if (OpModeIs(MD_COOL))
    {
      if (TMR_GetVal(RunSts.TMR) >= (u16)E2Data.Variables.CoolOilKeepMinMin * 60)
      {
        if (  MyTd >= (s16)E2Data.Variables.CoolOilQutTd degree
              || (MyTcm >= (s16)E2Data.Variables.CoolOilQutTcm degree)
              || TMR_GetVal(RunSts.TMR) >= (u16)E2Data.Variables.CoolOilKeepMinMax * 60)
        {
          TMR_SetVal(TMR_INVLessThanAHourTmr, 0);
          TMR_SetVal(TMR_INVTotalOn, 0);
          IUctl_OilRetFlg = 0;
          SetAutoVal(&PMV1, FormalEEVPls);
          XCT_SetAutoVal(&INVComp, FormalInvCompRps);
          SetOilFrqSpeed();
          if (OilQuitCnt >= (u16)30 * 40) //30S以后退出 0
          {
            TMR_Stop(RunSts.TMR);
            TMR_SetVal(RunSts.TMR, 0);
            TMR_Stop(RunSts.TMR2);
            TMR_SetVal(RunSts.TMR2, 0);
            OilQuitCnt = 0;
            RunSts.Step = 2;
            RunSts.Val = RS_NORMAL;
            DisableIUThermoOff = RESET;
          }
          else
          {
            OilQuitCnt++;
          }
        }
      }
    }
    else if (OpModeIs(MD_HEAT))
    {
      if (TMR_GetVal(RunSts.TMR) >= (u16)E2Data.Variables.HeatOilKeepMinMin * 60)
      {
        if (  MyTd >= (s16)E2Data.Variables.HeatOilQutTd degree
              //|| MyTdef <= (s16)((s16)E2Data.Variables.HeatOilQutTdef - 50) degree 
              //|| MyToutDef <= (s16)((s16)E2Data.Variables.HeatOilQutTdef - 50) degree 
              || s16ToutdefApp <= (s16)((s16)E2Data.Variables.HeatOilQutTdef - 50) degree 
              || TMR_GetVal(RunSts.TMR) >= (u16)E2Data.Variables.HeatOilKeepMinMax * 60)
        {
          TMR_SetVal(TMR_INVLessThanAHourTmr, 0);
          TMR_SetVal(TMR_INVTotalOn, 0);
          IUctl_OilRetFlg = 0;
          SetAutoVal(&PMV1, FormalEEVPls);
          XCT_SetAutoVal(&INVComp, FormalInvCompRps);
          SetOilFrqSpeed();

          if (OilQuitCnt >= (u16)30 * 40) //30S以后退出 0
          {
            TMR_Stop(RunSts.TMR);
            TMR_SetVal(RunSts.TMR, 0);
            TMR_Stop(RunSts.TMR2);
            TMR_SetVal(RunSts.TMR2, 0);
            OilQuitCnt = 0;
            RunSts.Step = 2;
            RunSts.Val = RS_NORMAL;
            DisableIUThermoOff = RESET;
          }
          else
          {
            OilQuitCnt++;
          }
        }
      }
    }
  }
}

//判断压缩机是否开到回油频率 0
//一定要注意回油频率绝对不能包含在调频点里面！！！   0
static u8 isOilRunCompSatisfy(void)
{
  u8 ret = 1;

  if (OpMode == MD_COOL)
  {
    if (  XCT_GetCurVal(&INVComp) < (u16)E2Data.Variables.CoolOilRetRps rps - 10 rps
          ||  XCT_GetCurVal(&INVComp) > (u16)E2Data.Variables.CoolOilRetRps rps + 10 rps)
    {
      ret = 0;
    }
  }
  else if (OpMode == MD_HEAT)
  {
    if (  XCT_GetCurVal(&INVComp) < (u16)E2Data.Variables.HeatOilRetRps rps - 10 rps
          ||  XCT_GetCurVal(&INVComp) > (u16)E2Data.Variables.CoolOilRetRps rps + 10 rps)
    {
      ret = 0;
    }
  }

  return ret;
}


void SetOilFrqSpeed(void)
{
  SetCompDecSpeed(INV_FAST);

  if (OpMode == MD_COOL)
  {
    if (MyTcm < 55 degree)
    {
      SetCompIncSpeed(INV_FAST);
    }
    else
    {
      SetCompIncSpeed(INV_NORMAL);
    }
  }
  else if (OpMode == MD_HEAT)
  {
    SetCompIncSpeed(INV_FAST);
  }
}


