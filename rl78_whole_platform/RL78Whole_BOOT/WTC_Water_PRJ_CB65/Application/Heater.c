#include "r_cg_macrodriver.h"
#include "Heater.h"
#include "EeValue1.h"
#include "mytypedefine.h"
#include "Dio.h"
#include "WinterDefrostCheck.h"
#include "WaterFlow.h"
#include "indoorProxy.h"
#include "OutdoorProxy.h"
#include "Sensors.h"
#include "SV_Control.h"
#include "RunStsMk.h"
#include "WaterSterilized.h"
#include "ErrorManager.h"

enum
{
  HEATER_OFF,
  HEATER_ON,
};

static void SetHeater(u8 state);
static void SetWaterHeater(u8 state);

void HeaterRun(void)
{
  static u16 heaterKeepSec = 5 * 60 * 40;
  static u16 heaterStatus = HEATER_OFF;
  static u16 compKeepSec = 0;
  
  if (XCT_GetCurVal(&INVComp))
  {
    compKeepSec++;
    if (compKeepSec >= 10 * 60 * 40)
      compKeepSec = 10 * 60 * 40;
  }
  else
  {
    compKeepSec = 0;
  }
  
  if (!E2Param.IndoorParamValue.HeaterEnable)
  {
    SetHeater(0);
    heaterStatus = HEATER_OFF;
    return;
  }
  
  if (heaterStatus == HEATER_OFF)
  {
    SetHeater(0);
    heaterKeepSec++;
    if (heaterKeepSec >= 5 * 60 * 40)
      heaterKeepSec = 5 * 60 * 40;
      
    if (   WinterDefrostStatus == WIN_DERST_HEATER_RUN
        || WinterDefrostStatus == WIN_DERST_OUT_RUN)
    {
      if (WaterFlowState == WATERFLOWNORMAL && heaterKeepSec >= 5*60*40 && SV_Status == SV_FOR_AIR)
        heaterStatus = HEATER_ON;
    }
    else
    {
      if (  IU.IDs[0]._TurnOnCmd  
        &&  IU.IDs[0]._ThermoOn 
        &&  IU.IDs[0]._DVMode == MD_HEAT
        &&  MyTao <= ((s16)E2Param.IndoorParamValue.HeatStartTempr degree - (s16)50 degree)
        &&  heaterKeepSec >= (u16)5 * 60 * 40
        &&  compKeepSec >= (u16)10 * 60 * 40 
        &&  WaterFlowState == WATERFLOWNORMAL
        /* &&  IU.IDs[0]._Tei <= (IU.IDs[0]._TaiCmd - 5 degree) */ 
        &&  IU.IDs[0]._Tindoor <= (IU.IDs[0]._TaiCmd - 5 degree)
        &&  SV_Status == SV_FOR_AIR)
      {
        heaterKeepSec = 0;
        heaterStatus = HEATER_ON;
      }
    }
  }
  else if (heaterStatus == HEATER_ON)
  {
    SetHeater(1);
    if (WinterDefrostStatus == WIN_DFRST_NONE)
    {
      if (  !IU.IDs[0]._TurnOnCmd
        ||  IU.IDs[0]._DVMode != MD_HEAT
        ||  MyTao >  (s16)((s16)E2Param.IndoorParamValue.HeatStartTempr - 45) degree
        ||  WaterFlowState != WATERFLOWNORMAL
        ||  IU.IDs[0]._ErrCode != 0
        ||  XCT_GetCurVal(&INVComp) == 0
        /* ||  IU.IDs[0]._Tei >= (IU.IDs[0]._TaiCmd - 2 degree) */ 
        ||  IU.IDs[0]._Tindoor >= (IU.IDs[0]._TaiCmd - 2 degree) 
        ||  SV_Status != SV_FOR_AIR)
      {
        heaterStatus = HEATER_OFF;
      }
    }
    else if ( WinterDefrostStatus == WIN_DERST_HEATER_RUN 
        ||  WinterDefrostStatus == WIN_DERST_OUT_RUN)
    {
      if (WaterFlowState != WATERFLOWNORMAL || SV_Status != SV_FOR_AIR)
        heaterStatus = HEATER_OFF;
    }
    else if ( WinterDefrostStatus != WIN_DERST_HEATER_RUN 
        &&  WinterDefrostStatus != WIN_DERST_OUT_RUN)
    {
      
      heaterStatus = HEATER_OFF;
    }
    else
    {
      heaterStatus = HEATER_OFF;
    }
  }
}

void WaterHeaterRun(void)
{
  static u16 heaterKeepSec = (u16)5 * 60 * 40;
  static u16 heaterStatus = HEATER_OFF;
  static u16 compKeepSec = 0;
  
  if (XCT_GetCurVal(&INVComp) && WaterSterilized == 0)
  {
    compKeepSec++;
    if (compKeepSec >= (u16)5 * 60 * 40)
      compKeepSec = (u16)5 * 60 * 40;
  }
  else
  {
    compKeepSec = 0;
  }
  
  if (!E2Param.IndoorParamValue.WaterHeaterEnable)
  {
    SetWaterHeater(0);
    heaterStatus = HEATER_OFF;
    return;
  }
  
  if (heaterStatus == HEATER_OFF)
  {
    SetWaterHeater(0);
    heaterKeepSec++;
    if (heaterKeepSec >= (u16)5 * 60 * 40)
      heaterKeepSec = (u16)5 * 60 * 40;
    
    if ( WaterSterilized 
      && heaterKeepSec >= (u16)5*60*40
      && SV_Status == SV_FOR_WATER
      && RunSts.Val != RS_HEAT_DEFROST
      && WaterFlowState == WATERFLOWNORMAL)
    {
      heaterStatus = HEATER_ON;
    }
    else
    {
      if (   WinterDefrostStatus == WIN_DERST_HEATER_RUN
          || WinterDefrostStatus == WIN_DERST_OUT_RUN)
      {
        if (   WaterFlowState == WATERFLOWNORMAL 
          && heaterKeepSec >= (u16)5*60*40 
          && SV_Status == SV_FOR_WATER)
          heaterStatus = HEATER_ON;
      }
      else
      {
        if (  IU.IDs[0]._TurnOnCmd  
          &&  IU.IDs[0]._DVMode == MD_HEAT
          &&  heaterKeepSec >= (u16)5 * 60 * 40
          &&  ((compKeepSec >=  (u16)5 * 60 * 40) || Errors.Affected.System || IU.IDs[0]._ErrCode)
          &&  WaterFlowState == WATERFLOWNORMAL
          &&  IU.IDs[0]._Ttank <= (IU.IDs[0]._TtankCmd - 5 degree)
          &&  SV_Status == SV_FOR_WATER)
        {
          heaterKeepSec = 0;
          heaterStatus = HEATER_ON;
        }
      }
    }
  }
  else if (heaterStatus == HEATER_ON)
  {
    SetWaterHeater(1);
    if (WinterDefrostStatus == WIN_DFRST_NONE)
    {
      if (WaterSterilized == 0)
      {
        if (  !IU.IDs[0]._TurnOnCmd
          ||  IU.IDs[0]._DVMode != MD_HEAT
          ||  WaterFlowState != WATERFLOWNORMAL
          ||  IU.IDs[0]._Ttank >= (IU.IDs[0]._TtankCmd - 2 degree)
          ||  SV_Status != SV_FOR_WATER)
        {
          heaterStatus = HEATER_OFF;
        }
      }
    }
    else if ( WinterDefrostStatus == WIN_DERST_HEATER_RUN 
        ||  WinterDefrostStatus == WIN_DERST_OUT_RUN)
    {
      if (WaterFlowState != WATERFLOWNORMAL || SV_Status != SV_FOR_WATER)
        heaterStatus = HEATER_OFF;
    }
    else if ( WinterDefrostStatus != WIN_DERST_HEATER_RUN 
        &&  WinterDefrostStatus != WIN_DERST_OUT_RUN)
    {
      
      heaterStatus = HEATER_OFF;
    }
    else
    {
      heaterStatus = HEATER_OFF;
    }
  }
}

void SetHeater(u8 state)
{
  //OutHeater = state;
  //XCT_SetAutoVal(&Heater, state); 
}

void SetWaterHeater(u8 state)
{
  //XCT_SetAutoVal(&WaterHeater, state); 
}

