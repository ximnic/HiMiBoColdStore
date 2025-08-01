#include "r_cg_macrodriver.h"
#include "mytypedefine.h"
#include "RS_Pumpdown.h"
#include "executor.h"
#include "indoorProxy.h"
#include "ErrorManager.h"
#include "outdoorProxy.h"
#include "ChInvCompDriver.h"
#include "Sensor.h"
#include "mdmake.h"
#include "systimer.h"
#include "RunStsMk.h"
#include "invcomplmtmanager.h"
#include "DIO.h"
#include "EEV_Control.h"

#define EEV_HEAT_OFF_PLS 60
#define EEV_COOL_OFF_PLS 5


//static u8 isPumpdownEEVSatisfy(void);
static u8 isPumpdownCompSatisfy(void);
static u8 isPumpdownQuit(void);

//  static u8 onMode = MD_IDLE;
//  static u8 onCmd = 1;
//  static u8 onNum = 0;

void RS_PumpdownRun(void)
{
  /***********************
  * 判断是否有系统故障
  ************************/
  if (Errors.WorstCode > 0 && Errors.WorstSubcode == 0)
  {
    if (XCT_GetCurVal(&INVComp) != 0)
    {
      SetCompIncSpeed(INV_FAST);
      TMR_Stop(RunSts.TMR);
      TMR_SetVal(RunSts.TMR, 0);
      SetCompIncSpeed(INV_HIGH);
      XCT_SetAutoVal(&INVComp, 0);
      return;
    }
    else
    {
      TMR_Stop(RunSts.TMR);
      TMR_SetVal(RunSts.TMR, 0);
      RunSts.Step = 0;
      RunSts.Val = RS_ERROROFF;
      return;
    }
  }
  
  if (!IsIndoorOn() && RunSts.Step >= 1)
  {
    SetRunSts(RS_NORMAL);
    RunSts.Step = 6;
    TMR_Stop(RunSts.TMR);
    TMR_Stop(RunSts.TMR2);
    TMR_SetVal(RunSts.TMR, 0);
    TMR_SetVal(RunSts.TMR2, 0);
    return;
  }
  
  
  //阶段0: 判断是否在回油的时候就关机了0
  if (RunSts.Step == 0)
  {
    DisableIUThermoOff = RESET;
    RunSts.Step++;
  }
  
  //阶段1：准备进入冷媒排除阶段0
  if (RunSts.Step == 1)
  {
    //压缩机这里的做法有待斟酌0
    TMR_Start(RunSts.TMR);
    if (MostSeriousLmt == COMP_RPS_NORMAL && LpLmtStatus == COMP_LP_NORMAL)
    {
      XCT_SetAutoVal(&INVComp, E2Data.Variables.invSoftRps rps);
      SetCompIncSpeed(INV_NORMAL);
    }
    
    SetCompDecSpeed(INV_FAST);

    
    if (   isPumpdownCompSatisfy() 
        || MostSeriousLmt != COMP_RPS_NORMAL 
        || LpLmtStatus != COMP_LP_NORMAL
        || TMR_GetVal(RunSts.TMR) > 30)
    {
      RunSts.Step++;
      TMR_SetVal(RunSts.TMR, 0);
      TMR_Start(RunSts.TMR);
    }
  }
  //阶段2：冷媒排除退出阶段0
  else if (RunSts.Step == 2)
  {
    if (TMR_GetVal(RunSts.TMR) == 80 && OpMode == MD_HEAT)
    {
    }
    
    if (MostSeriousLmt == COMP_RPS_NORMAL && LpLmtStatus == COMP_LP_NORMAL)
    {
      XCT_SetAutoVal(&INVComp, E2Data.Variables.invSoftRps rps);
    }
    else if (XCT_GetCurVal(&INVComp) > E2Data.Variables.invSoftRps rps)
    {
      XCT_SetAutoVal(&INVComp, E2Data.Variables.invSoftRps rps);
    }
    
    if (TMR_GetVal(RunSts.TMR) >= E2Data.Variables.invSoftRpsMinStayMin * 60)
    {
      if (isPumpdownQuit())
      {
        //状态跳转到RS_Normal
        TMR_Stop(RunSts.TMR);
        TMR_SetVal(RunSts.TMR, 0);
        TMR_Stop(RunSts.TMR2);
        TMR_SetVal(RunSts.TMR2, 0);
        RunSts.Val = RS_NORMAL;
        RunSts.Step = 0;
        /*
        if (OpMode == MD_HEAT)
          RS_OffIUCtl_PMVpls(E2Data.Variables.IdrHeatPmvOnStdyPls);
        else if (OpMode == MD_COOL)
          RS_OffIUCtl_PMVpls(E2Data.Variables.IdrCoolPmvOnStbyPls);*/
        DisableIUThermoOff = RESET;
      }
    }
  }
}


static u8 isPumpdownQuit(void)
{
  u8 ret = 0;

  if (OpMode == MD_COOL)
  {
    if (   TMR_GetVal(RunSts.TMR) >= E2Data.Variables.invSoftRpsMaxStayMin * 60
      || (MyTcm >= E2Data.Variables.invSoftCoolQuitTcmOrTdef degree   && OutdoorAttribute.PdType == USE_TCM)
      || (MyPd >= E2Data.Variables.invSoftCoolQuitPd bar              && OutdoorAttribute.PdType == USE_PD)
      || (MyTd - MyTcm  > E2Data.Variables.invSoftCoolQuitTdsh degree && OutdoorAttribute.PdType == USE_TCM)
      || (MyTd - MyPd_t > E2Data.Variables.invSoftCoolQuitTdsh degree && OutdoorAttribute.PdType == USE_PD))
    {
      ret = 1;
    }
  }
  else if (OpMode == MD_HEAT)
  {
    if (   TMR_GetVal(RunSts.TMR) >= E2Data.Variables.invSoftRpsMaxStayMin * 60
      || ((IU.Temave >=  E2Data.Variables.invSoftHeatQuitTemAVE degree)     && OutdoorAttribute.PdType == USE_TCM)
      || ((MyPd > E2Data.Variables.invSoftHeatQuitPd bar )          && OutdoorAttribute.PdType == USE_PD)
      || ((MyTd - MyPd_t)   >   E2Data.Variables.invSoftHeatQuitTdsh degree && OutdoorAttribute.PdType == USE_PD)
      || ((MyTd - IU.Temave)  >   E2Data.Variables.invSoftHeatQuitTdsh degree && OutdoorAttribute.PdType == USE_TCM))
    {
      ret = 1;
    }
  }
  return ret;
}

//判断压缩机是否开到排除冷媒开度0
static u8 isPumpdownCompSatisfy(void)
{
  return (XCT_GetCurVal(&INVComp) == SOFT_STARTUP_RPS);
}

