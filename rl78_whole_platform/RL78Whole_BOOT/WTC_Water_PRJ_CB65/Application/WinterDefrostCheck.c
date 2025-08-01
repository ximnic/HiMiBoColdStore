#include "r_cg_macrodriver.h"
#include "WinterDefrostCheck.h"
#include "mytypedefine.h"
#include "indoorProxy.h"
#include "OutdoorProxy.h"
#include "indoorErrorManager.h"
#include "Sensors.h"
#include "myEnumTypesDefine.h"
#include "WaterSterilized.h"
#include "ErrorManager.h"
#include "OtherLoadControl.h"

u8 WinterDefrostStatus = WIN_DFRST_NONE;
static u8 PumpNContinuaRunCond;
static u8 PumpContinuaRunCond;
static u8 OutdoorRunCond;
static u8 SensorErrCond;
static u8 QuietDefrostCond;

static void JudgePumpNContinuaRunCond(void)
{
  static u16 PumpNContinuaRunCondCnt = 0;
  s16 myTei;
  if (IU.IDs[0]._TurnOnCmd)
  {
    PumpNContinuaRunCondCnt = 0;
    PumpNContinuaRunCond = 0;
    return;
  }
  
  //if (!IdrFault.fault_Two) 
  if (1)  
  {
    //if (IU.IDs[0]._Teo < IU.IDs[0]._Tei)
    if (IU.IDs[0]._Teo < IU.IDs[0]._Tindoor) 
      myTei = IU.IDs[0]._Teo;
    else
      //myTei = IU.IDs[0]._Tei;
      myTei = IU.IDs[0]._Tindoor; 
  }
  else
    //myTei = IU.IDs[0]._Tei;
    myTei = IU.IDs[0]._Tindoor; 
  
  if (  TaoSSError.pRunTime->Activated == 0
    &&  !IdrFault.fault_ComErr
    /* &&  !IdrFault.fault_Twi */ ) 
  {
    if (MyTao < 0 degree 
    && (myTei >= 5 degree && myTei <= 8 degree))
    {
      PumpNContinuaRunCondCnt++;
      if (PumpNContinuaRunCondCnt >= 10 * 40)
      {
        PumpNContinuaRunCondCnt = 10 * 40;
        PumpNContinuaRunCond = 1;
      }
    }
    else
    {
      PumpNContinuaRunCondCnt = 0;
      PumpNContinuaRunCond = 0;
    }
  }
  else
  {
    PumpNContinuaRunCondCnt = 0;
    PumpNContinuaRunCond = 0;
  }
}

static void JudgePumpContinuaRunCond(void)
{
  static u16 PumpContinuaRunCondCnt = 0;
  s16 myTei;
  //if (!IdrFault.fault_Two) 
  if (1)
  {
    //if (IU.IDs[0]._Teo < IU.IDs[0]._Tei) 
    if (IU.IDs[0]._Teo < IU.IDs[0]._Tindoor) 
      myTei = IU.IDs[0]._Teo;
    else
      //myTei = IU.IDs[0]._Tei; 
      myTei = IU.IDs[0]._Tindoor; 
  }
  else
    //myTei = IU.IDs[0]._Tei; 
    myTei = IU.IDs[0]._Tindoor; 
  
  if (IU.IDs[0]._TurnOnCmd)
  {
    PumpContinuaRunCondCnt = 0;
    PumpContinuaRunCond = 0;
    return;
  }
  
  if (  TaoSSError.pRunTime->Activated == 0
    &&  !IdrFault.fault_ComErr
    /* &&  !IdrFault.fault_Twi */ ) 
  {
    if (MyTao < 2 degree 
    && (myTei >= 3 degree && myTei < 5 degree))
    {
      PumpContinuaRunCondCnt++;
      if (PumpContinuaRunCondCnt >= 10 * 40)
      {
        PumpContinuaRunCondCnt = 10 * 40;
        PumpContinuaRunCond = 1;
      }
    }
    else
    {
      PumpContinuaRunCondCnt = 0;
      PumpContinuaRunCond = 0;
    }
  }
  else
  {
    PumpContinuaRunCondCnt = 0;
    PumpContinuaRunCond = 0;
  }
}

static void JudgeOutdoorRunCond(void)
{
  static u16 OutdoorRunCondCnt = 0;
    static u16 firstPower = 0;
  s16 myTei;
    
  if(firstPower<=30*40)
    {
        firstPower++;
        return ;
    }
    
  //if (!IdrFault.fault_Two) 
  if (1)
  {
    //if (IU.IDs[0]._Teo < IU.IDs[0]._Tei) 
    if (IU.IDs[0]._Teo < IU.IDs[0]._Tindoor)
      myTei = IU.IDs[0]._Teo;
    else
      //myTei = IU.IDs[0]._Tei; 
      myTei = IU.IDs[0]._Tindoor;
  }
  else
    //myTei = IU.IDs[0]._Tei; 
    myTei = IU.IDs[0]._Tindoor;
  
  if (IU.IDs[0]._TurnOnCmd)
  {
    OutdoorRunCondCnt = 0;
    OutdoorRunCond = 0;
    return;
  }
  
  if (  TaoSSError.pRunTime->Activated == 0
    &&  !IdrFault.fault_ComErr
    /* && !IdrFault.fault_Twi */ ) 
  {
    if (MyTao < 2 degree 
    && myTei < 3 degree)
    {
      OutdoorRunCondCnt++;
      if (OutdoorRunCondCnt >= 10 * 40)
      {
        OutdoorRunCondCnt = 10 * 40;
        OutdoorRunCond = 1;
      }
    }
    else
    {
      OutdoorRunCondCnt = 0;
      OutdoorRunCond = 0;
    }
  }
  else
  {
    OutdoorRunCondCnt = 0;
    OutdoorRunCond = 0;
  }
}


static void JudgeSensorErrCond(void)
{
  static u16 TaoErrCnt = 0;
  static u16 TwiErrCnt = 0;
  static u16 BothErrCnt = 0;
  
  if (TaoSSError.pRunTime->Activated
     || IdrFault.fault_ComErr)
  {
    //if (!IdrFault.fault_Twi) 
    if (1) 
    {
      TaoErrCnt++;
      if (TaoErrCnt >= 20*40)
        TaoErrCnt = 20*40;
    }
    else
    {
      TaoErrCnt = 0;
    }
  }
  else
  {
    TaoErrCnt = 0;
  }
  
  //if (IdrFault.fault_Twi) 
  if (0) 
  {
    if (  TaoSSError.pRunTime->Activated == 0 
      &&  !IdrFault.fault_ComErr)
    {
      if (MyTao < 2 degree)
      {
        TwiErrCnt++;
        if (TwiErrCnt >= 5*40)
          TwiErrCnt = 5*40;
      }
      else
      {
        TwiErrCnt = 0;
      }
    }
    else
    {
      TwiErrCnt = 0;
    }
  }
  else
  {
    TwiErrCnt = 0;
  }
  
  if ( 0  /* IdrFault.fault_Twi */ 
      && (   TaoSSError.pRunTime->Activated
      || IdrFault.fault_ComErr))
  {
    BothErrCnt++;
    if (BothErrCnt >= 20*40)
    {
      BothErrCnt = 20*40;
    }
  }
  else
  {
    BothErrCnt = 0;
  }
  
  
  if (TaoErrCnt >= 20*40 
  || TwiErrCnt >= 5*40 
  || BothErrCnt >= 20*40)
  {
    SensorErrCond = 1;
  }
  else
  {
    SensorErrCond = 0;
  }
}


static u8 IsQuietDefrost(void)
{
  u8 ret = 0;
  s16 myTei;
  
  //if (!IdrFault.fault_Two) 
  if (1) 
  {
#if 0 
    //if (IU.IDs[0]._Teo < IU.IDs[0]._Tei) 
    if (IU.IDs[0]._Teo < IU.IDs[0]._Tindoor)
      myTei = IU.IDs[0]._Teo;
#endif
    if (0) 
      {}
    else
      //myTei = IU.IDs[0]._Tei; 
      myTei = IU.IDs[0]._Tindoor; 
  }
  else
    //myTei = IU.IDs[0]._Tei; 
    myTei = IU.IDs[0]._Tindoor; 
  
  if (WinterDefrostStatus != WIN_DFRST_NONE)
  {
    if (  WinterDefrostStatus == WIN_DERST_PUMP_RUN
      ||  WinterDefrostStatus == WIN_DERST_HEATER_RUN
      ||  WinterDefrostStatus == WIN_DERST_OUT_RUN)
    {
      if (IU.IDs[0]._TurnOnCmd || myTei >= 18 degree)
        ret = 1;
      else
        ret = 0;
    }
    else if ( WinterDefrostStatus == WIN_DERST_BOTH_ERR)
    {
      if (IU.IDs[0]._TurnOnCmd)
        ret = 1;
      else
        ret = 0;
    }
  }
  else
  {
    ret = 1;
  }
  
  return ret;
}



void CheckWinterDefrost(void)
{
  JudgePumpNContinuaRunCond();
  JudgePumpContinuaRunCond();
  JudgeOutdoorRunCond();
  JudgeSensorErrCond();
  
  if (WaterSterilized)
  {
    WinterDefrostStatus = WIN_DFRST_NONE;
  }
  
  if (WinterDefrostStatus == WIN_DFRST_NONE)
  {
    if (!WaterSterilized)
    {
      if (( !IU.IDs[0]._ThermoOn
        &&  !IU.IDs[0]._TurnOnCmd)||(SysPreHeat.PreHeatState))
      {
        if (PumpNContinuaRunCond)
        {
          WinterDefrostStatus = WIN_DERST_PUMP_RUN;
        }
        else if (PumpContinuaRunCond)
        {
          WinterDefrostStatus = WIN_DERST_HEATER_RUN;
        }
        else if (OutdoorRunCond)
        {
          WinterDefrostStatus = WIN_DERST_OUT_RUN;
        }
        else if (SensorErrCond)
        {
          WinterDefrostStatus = WIN_DERST_BOTH_ERR;
        }
      }
    }
  }
  else if (WinterDefrostStatus == WIN_DERST_PUMP_RUN)
  {
    if (PumpContinuaRunCond)
    {
      WinterDefrostStatus = WIN_DERST_HEATER_RUN;
    }
    else if (OutdoorRunCond)
    {
      WinterDefrostStatus = WIN_DERST_OUT_RUN;
    }
    else if (SensorErrCond)
    {
      WinterDefrostStatus = WIN_DERST_BOTH_ERR;
    }
    else if (IsQuietDefrost())
    {
      WinterDefrostStatus = WIN_DFRST_NONE;
    }
  }
  else if (WinterDefrostStatus == WIN_DERST_HEATER_RUN)
  {
    if (OutdoorRunCond)
    {
      WinterDefrostStatus = WIN_DERST_OUT_RUN;
    }
    
    if (SensorErrCond)
    {
      WinterDefrostStatus = WIN_DERST_BOTH_ERR;
    }
    
    if (IsQuietDefrost())
    {
      WinterDefrostStatus = WIN_DFRST_NONE;
    }
  }
  else if (WinterDefrostStatus == WIN_DERST_OUT_RUN)
  {
    if (SensorErrCond)
    {
      WinterDefrostStatus = WIN_DERST_BOTH_ERR;
    }
    else if (TaoSSError.pRunTime->Activated || IdrFault.fault_ComErr)
    {
      WinterDefrostStatus = WIN_DERST_HEATER_RUN;
    }
    
    if (IsQuietDefrost())
    {
      WinterDefrostStatus = WIN_DFRST_NONE;
    }
  }
  else if (WinterDefrostStatus == WIN_DERST_BOTH_ERR)
  {
    if (IsQuietDefrost() || !SensorErrCond)
    {
      WinterDefrostStatus = WIN_DFRST_NONE;
    }
  }
}

