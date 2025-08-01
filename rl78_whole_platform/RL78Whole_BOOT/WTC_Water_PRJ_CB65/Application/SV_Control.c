#include "r_cg_macrodriver.h"
#include "SV_Control.h"
#include "indoorproxy.h"
#include "Dio.h"
#include "mytypedefine.h"
#include "Pump.h"
#include "WinterDefrostCheck.h"
#include "EeValue1.h"
#include "RunStsMK.H"
#include "OutdoorProxy.h"
#include "WaterSterilized.h"
#include "WaterFlow.h"

u8 SV_Status = SV_OFF;
static u32 SV_KeepSec = 0;

static void SetSVA(u8 state);
static void SetSVB(u8 state);

void SV_Control(void)
{
  static u16 firstPower = 0;

  if(firstPower <= 30 * 40)
  {
    firstPower++;
    return ;
  }

  if (SV_Status == SV_OFF)
  {
    SetSVA(0);
    SetSVB(1);

    if (IU.IDs[0]._TurnOnCmd && WaterFlowState != WATERFLOWLOCK)
    {
      if (SV_KeepSec > 3 * 40)
      {
        SV_KeepSec = 0;
        if (IU.IDs[0]._ModeCmd == MDCMD_COOL
            || IU.IDs[0]._ModeCmd == MDCMD_HEAT)
        {
          SV_Status = SV_FOR_AIR;
          SetSVA(0);
          SetSVB(1);
        }
        else if (IU.IDs[0]._ModeCmd == MDCMD_HEAT2)
        {
          SV_Status = SV_FOR_WATER;
          SetSVA(1);
          SetSVB(0);
        }
        else
        {
          SV_Status = SV_FOR_AIR;
          SetSVA(0);
          SetSVB(1);
        }
      }
      else
        SV_KeepSec++;
    }
    else if (!IU.IDs[0]._TurnOnCmd && IU.IDs[0]._ModeCmd == MDCMD_HEAT2)
    {
      SV_Status = SV_FOR_WATER;
      SetSVA(1);
      SetSVB(0);
    }
    else if (!IU.IDs[0]._TurnOnCmd && WaterSterilized)
    {
      if (SV_KeepSec > 3 * 40)
      {
        SV_Status = SV_FOR_WATER;
        SetSVA(1);
        SetSVB(0);
      }
      else
      {
        SV_KeepSec++;
      }
    }
    else if (!IU.IDs[0]._TurnOnCmd && WinterDefrostStatus > WIN_DFRST_NONE)
    {
      if (IU.IDs[0]._ModeCmd == MDCMD_HEAT)
      {
        SV_Status = SV_FOR_AIR;
        SetSVA(0);
        SetSVB(1);
      }
      else if (IU.IDs[0]._ModeCmd == MDCMD_HEAT2)
      {
        SV_Status = SV_FOR_WATER;
        SetSVA(1);
        SetSVB(0);
      }
      else
      {
        SV_Status = SV_FOR_AIR;
        SetSVA(0);
        SetSVB(1);
      }
    }
    else
    {
      SV_KeepSec = 0;
    }
  }
  else if (SV_Status == SV_FOR_AIR)
  {
    SetSVA(0);
    SetSVB(1);

    if (IU.IDs[0]._TurnOnCmd)
    {
      if (PumpState == PUMP_ON)
      {
        if (RunSts.Val != RS_HEAT_DEFROST)
        {
          if (IU.IDs[0]._ModeCmd == MDCMD_COOL
              || IU.IDs[0]._ModeCmd == MDCMD_HEAT)
          {
            SV_KeepSec = 0;
            SV_Status = SV_FOR_AIR;
          }
          else if (IU.IDs[0]._ModeCmd == MDCMD_HEAT2 && RunSts.Val < RS_STARTUP)
          {
            SV_KeepSec = 0;
            SV_Status = SV_FOR_WATER;
          }
        }
      }
      else if (PumpState == PUMP_OFF)
      {
        SV_KeepSec = 0;
        SV_Status = SV_OFF;
        SetSVA(0);
        SetSVB(1);
      }
    }
    else if (!IU.IDs[0]._TurnOnCmd && IU.IDs[0]._ModeCmd == MDCMD_HEAT2 && RunSts.Val < RS_STARTUP)
    {
      SV_KeepSec = 0;
      SV_Status = SV_FOR_WATER;
    }
    else
    {
      if (WaterSterilized && RunSts.Val != RS_HEAT_DEFROST)
      {
        SV_Status = SV_FOR_WATER;
        SV_KeepSec = 0;
      }
      else if (PumpState == PUMP_OFF
               && WinterDefrostStatus == WIN_DFRST_NONE)
      {
        SV_KeepSec = 0;
        SetSVA(0);
        SetSVB(1);
        SV_Status = SV_OFF;
      }
      else if (WinterDefrostStatus != WIN_DFRST_NONE)
      {
        if (OutdoorAttribute.HeatWaterType == USE_HEATWATER)
        {
          if (SV_KeepSec >= (u32)15 * 60 * 60 * 40)
          {
            SV_Status = SV_FOR_WATER;
            SV_KeepSec = 0;
          }
          else
            SV_KeepSec++;
        }
        else
          SV_KeepSec = 0;
      }
    }
  }
  else if (SV_Status == SV_FOR_WATER)
  {
    SetSVA(1);
    SetSVB(0);
    if (IU.IDs[0]._TurnOnCmd)
    {
      if (PumpState == PUMP_ON)
      {
        if (  (IU.IDs[0]._ModeCmd == MDCMD_COOL || IU.IDs[0]._ModeCmd == MDCMD_HEAT)
              &&  RunSts.Val < RS_STARTUP)
        {
          SV_KeepSec = 0;
          SV_Status = SV_FOR_AIR;
          SetSVA(0);
          SetSVB(1);
        }
        else if (IU.IDs[0]._ModeCmd == MDCMD_HEAT2)
        {
          //if (RunSts.Val != RS_DEFROST)
          {
            SV_KeepSec = 0;
            SV_Status = SV_FOR_WATER;
            SetSVA(1);
            SetSVB(0);
          }
          //else
          {
            //  SV_KeepSec = 0;
            //  SV_Status = SV_FOR_AIR;
          }
        }
      }
      else if (PumpState == PUMP_OFF)
      {
        SV_KeepSec = 0;
        SV_Status = SV_OFF;
        SetSVA(0);
        SetSVB(1);
      }
    }
    else
    {
      if (PumpState == PUMP_OFF
          && IU.IDs[0]._ModeCmd != MDCMD_HEAT2
          && WinterDefrostStatus == WIN_DFRST_NONE)
      {
        SetSVA(0);
        SetSVB(1);
        SV_Status = SV_OFF;
        SV_KeepSec = 0;
      }
      else if (WinterDefrostStatus != WIN_DFRST_NONE)
      {
        if (OutdoorAttribute.HeatWaterType == USE_HEATWATER)
        {
          if (SV_KeepSec >= (u32)15 * 60 * 60 * 40)
          {
            SV_Status = SV_FOR_WATER;
            SV_KeepSec = 0;
          }
          else
            SV_KeepSec++;
        }
        else
          SV_KeepSec = 0;
      }
    }
  }
}


void SetSVA(u8 state)
{
  ///XCT_SetAutoVal(&SVA_1, state); 
}


void SetSVB(u8 state)
{
  ///XCT_SetAutoVal(&SVB, state); 
}

