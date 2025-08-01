#include "r_cg_macrodriver.h"
#include "Pump.h"
#include "Dio.h"
#include "MyTypedefine.h"
#include "IndoorProxy.h"
#include "SysTimer.h"
#include "SV_Control.h"
#include "WinterDefrostCheck.h"
#include "OutdoorProxy.h"
#include "WaterFlow.h"
#include "EeValue1.h"
#include "WaterSterilized.h"
#include "OtherLoadControl.h"

TTMR* PumpTimer = TMR_NULL;
TTMR* HeatPumpTimer = TMR_NULL;

u8 PumpState = PUMP_OFF;
u8 HeatPumpState = PUMP_OFF;

void SetPump(u8 state);
void SetHeatPump(u8 state);

//末端水泵 0
void PumpControl(void)
{
  static u8 firstTimeWinDfrst = 0;
  
  if (PumpTimer == TMR_NULL) PumpTimer = TMR_Get(TMR_1SEC, TMR_DIR_INC, TMR_STATE_RUNNING, 0);
  //DcPumpPmvControl();
  if (PumpState == PUMP_OFF)
  {
    SetPump(0);
    if ((IU.IDs[0]._TurnOnCmd)&&(SysPreHeat.FirstPower)&&(SysPreHeat.PreHeatState==0))
    {
      PumpState = PUMP_ON;
      TMR_SetVal(PumpTimer, 0);
      TMR_Start(PumpTimer);
    }
    else
    {
      if ( WinterDefrostStatus == WIN_DERST_BOTH_ERR 
        || WinterDefrostStatus == WIN_DFRST_TAO_ERR 
        || WinterDefrostStatus == WIN_DFRST_TWI_ERR 
        || WinterDefrostStatus == WIN_DERST_PUMP_RUN)
      {
        TMR_Start(PumpTimer);
        if (   (TMR_GetVal(PumpTimer) >= 30*60 && firstTimeWinDfrst)
          || !firstTimeWinDfrst)
        {
          PumpState = PUMP_ON;
          TMR_SetVal(PumpTimer, 0);
          TMR_Start(PumpTimer);
          firstTimeWinDfrst = 1;
        }
      }
      else if (  WinterDefrostStatus == WIN_DERST_HEATER_RUN 
          || WinterDefrostStatus == WIN_DERST_OUT_RUN)
      {
        PumpState = PUMP_ON;
        firstTimeWinDfrst = 1;
      }
      else
      {
        TMR_SetVal(PumpTimer, 0);
        TMR_Start(PumpTimer);
      }
    }
    
    if (WaterFlowState == WATERFLOWLOCK)
    {
      PumpState = PUMP_OFF;
      TMR_Stop(PumpTimer);
      TMR_SetVal(PumpTimer, 0);
      firstTimeWinDfrst = 0;
    }
  }
  else if (PumpState == PUMP_ON)
  {
    SetPump(1);
    if (WaterFlowState == WATERFLOWLOCK)
    {
      PumpState = PUMP_OFF;
      TMR_Stop(PumpTimer);
      TMR_SetVal(PumpTimer, 0);
      firstTimeWinDfrst = 0;
    }
    else if (WinterDefrostStatus == WIN_DFRST_NONE)
    {
      firstTimeWinDfrst = 0;
      
      if (XCT_GetCurVal(&INVComp) > 0)
      {
        TMR_Stop(PumpTimer);
        TMR_SetVal(PumpTimer, 0);
      }
      else
      {
        TMR_Start(PumpTimer);
      }
      
      if (!IU.IDs[0]._TurnOnCmd && !IU.IDs[0]._ThermoOn)
      {
        if (TMR_GetVal(PumpTimer) >= 3 * 60)
        {
          SetPump(0);
          PumpState = PUMP_OFF;
          TMR_Stop(PumpTimer);
          TMR_SetVal(PumpTimer, 0);
        }
      }
      else if (IU.IDs[0]._TurnOnCmd && !IU.IDs[0]._ThermoOn)
      {
        if (TMR_GetVal(PumpTimer) >= 4*60)
        {
          TMR_Stop(PumpTimer);
          TMR_SetVal(PumpTimer, 4*60);
        }
      }
    }
    else if (   WinterDefrostStatus == WIN_DERST_BOTH_ERR 
        || WinterDefrostStatus == WIN_DFRST_TAO_ERR 
        || WinterDefrostStatus == WIN_DFRST_TWI_ERR 
        || WinterDefrostStatus == WIN_DERST_PUMP_RUN)
    {
      TMR_Start(PumpTimer);
      if (TMR_GetVal(PumpTimer) >= 5*60)
      {
        TMR_SetVal(PumpTimer, 0);
        TMR_Stop(PumpTimer);
        PumpState = PUMP_OFF;
        firstTimeWinDfrst = 1;
      }
    }
    else if (  WinterDefrostStatus == WIN_DERST_HEATER_RUN 
        || WinterDefrostStatus == WIN_DERST_OUT_RUN)
    {     
      if (TMR_GetVal(PumpTimer) >= 60)
      {
        TMR_Stop(PumpTimer);
        TMR_SetVal(PumpTimer, 60);
        firstTimeWinDfrst = 1;
      }
    }
  }
}

void HeatPumpControl(void)
{
  static u8 firstTimeWinDfrst = 0;
  
  if (HeatPumpTimer == TMR_NULL) HeatPumpTimer = TMR_Get(TMR_1SEC, TMR_DIR_INC, TMR_STATE_RUNNING, 0);
  
  if (HeatPumpState == PUMP_OFF)
  {
    SetHeatPump(0);
    if ((IU.IDs[0]._TurnOnCmd)&&(SysPreHeat.FirstPower)&&(SysPreHeat.PreHeatState==0))
    {
      if (E2Param.IndoorParamValue.PumpStopType == 3)
      {
        HeatPumpState = PUMP_ON;
        
        TMR_SetVal(HeatPumpTimer, 0);
        TMR_Start(HeatPumpTimer);
        
        return;
      }
      
      if (IU.IDs[0]._ThermoOn)
      {
        HeatPumpState = PUMP_ON;
        TMR_SetVal(HeatPumpTimer, 0);
        TMR_Start(HeatPumpTimer);
      }
      else
      { 
        if (E2Param.IndoorParamValue.PumpStopType == 0)  //到温不停水泵 0
        {
          HeatPumpState = PUMP_ON;
          TMR_SetVal(HeatPumpTimer, 0);
          TMR_Start(HeatPumpTimer);
        }
        else if (E2Param.IndoorParamValue.PumpStopType == 2)  //到温停水泵 0
        {
          TMR_SetVal(HeatPumpTimer, 0);
          TMR_Start(HeatPumpTimer);
        }
        else
        {
          TMR_Start(HeatPumpTimer);
          if (TMR_GetVal(HeatPumpTimer) > (u16)E2Param.IndoorParamValue.PumpStopMini * 60)  //间歇运行 0
          {
            HeatPumpState = PUMP_ON;
            TMR_SetVal(HeatPumpTimer, 0);
            TMR_Start(HeatPumpTimer);
          }
        }
      }
    }
    else
    {
      if (   WinterDefrostStatus == WIN_DERST_BOTH_ERR 
        || WinterDefrostStatus == WIN_DFRST_TAO_ERR 
        || WinterDefrostStatus == WIN_DFRST_TWI_ERR 
        || WinterDefrostStatus == WIN_DERST_PUMP_RUN)
      {
        TMR_Start(HeatPumpTimer);
        if (   (TMR_GetVal(HeatPumpTimer) >= 30*60 && firstTimeWinDfrst)
          || !firstTimeWinDfrst)
        {
          HeatPumpState = PUMP_ON;
          TMR_SetVal(HeatPumpTimer, 0);
          TMR_Start(HeatPumpTimer);
          firstTimeWinDfrst = 1;
        }
      }
      else if (  WinterDefrostStatus == WIN_DERST_HEATER_RUN 
          || WinterDefrostStatus == WIN_DERST_OUT_RUN)
      {
        HeatPumpState = PUMP_ON;
        firstTimeWinDfrst = 1;
      }
      else
      {
        TMR_SetVal(HeatPumpTimer, 0);
        TMR_Start(HeatPumpTimer);
      }
    }
    
    if (WaterFlowState == WATERFLOWLOCK)
    {
      HeatPumpState = PUMP_OFF;
      TMR_Stop(HeatPumpTimer);
      TMR_SetVal(HeatPumpTimer, 0);
      firstTimeWinDfrst = 0;
    }
  }
  else if (HeatPumpState == PUMP_ON)
  {
    SetHeatPump(1);
    
    if (E2Param.IndoorParamValue.PumpStopType == 3)
    {
      if (IU.IDs[0]._TurnOnCmd == 0)
      {
        HeatPumpState = PUMP_OFF;
        TMR_Stop(HeatPumpTimer);
        TMR_SetVal(HeatPumpTimer, 0);
      }
      
      return ;
    }
    
    if (WaterFlowState == WATERFLOWLOCK)
    {
      HeatPumpState = PUMP_OFF;
      TMR_Stop(HeatPumpTimer);
      TMR_SetVal(HeatPumpTimer, 0);
      firstTimeWinDfrst = 0;
    }
    else if (WinterDefrostStatus == WIN_DFRST_NONE)
    {
      firstTimeWinDfrst = 0;
      
      if (XCT_GetCurVal(&INVComp) > 0)
      {
        TMR_Stop(HeatPumpTimer);
        TMR_SetVal(HeatPumpTimer, 0);
      }
      else
      {
        TMR_Start(HeatPumpTimer);
      }
      
      if (!IU.IDs[0]._TurnOnCmd && !IU.IDs[0]._ThermoOn)
      {
        if (TMR_GetVal(HeatPumpTimer) >= 3 * 60)
        {
          SetHeatPump(0);
          HeatPumpState = PUMP_OFF;
          TMR_Stop(HeatPumpTimer);
          TMR_SetVal(HeatPumpTimer, 0);
        }
      }
      else if (IU.IDs[0]._TurnOnCmd && !IU.IDs[0]._ThermoOn)
      {
        
        if (TMR_GetVal(HeatPumpTimer) >= 4*60 || E2Param.IndoorParamValue.PumpStopType == 3)
        {
          TMR_Stop(HeatPumpTimer);
          TMR_SetVal(HeatPumpTimer, 4*60);
        }
        
        if (E2Param.IndoorParamValue.PumpStopType == 0)  //到温不停水泵 0
        {
          TMR_SetVal(HeatPumpTimer, 0);
          TMR_Start(HeatPumpTimer);
        }
        else if (E2Param.IndoorParamValue.PumpStopType == 2)  //到温停水泵 0
        {
          TMR_Start(HeatPumpTimer);
          if (TMR_GetVal(HeatPumpTimer) >= 3*60)
          {
            HeatPumpState = PUMP_OFF;
            TMR_Stop(HeatPumpTimer);
            TMR_SetVal(HeatPumpTimer, 3*60);
          }
        }
        else if (E2Param.IndoorParamValue.PumpStopType == 1)
        {
          TMR_Start(HeatPumpTimer);
          if (TMR_GetVal(HeatPumpTimer) > 3 *60)
          {
            HeatPumpState = PUMP_OFF;
            TMR_SetVal(HeatPumpTimer, 0);
            TMR_Start(HeatPumpTimer);
          }
        }
      }
    }
    else if (   WinterDefrostStatus == WIN_DERST_BOTH_ERR 
        || WinterDefrostStatus == WIN_DFRST_TAO_ERR 
        || WinterDefrostStatus == WIN_DFRST_TWI_ERR 
        || WinterDefrostStatus == WIN_DERST_PUMP_RUN)
    {
      TMR_Start(HeatPumpTimer);
      if (TMR_GetVal(HeatPumpTimer) >= 5*60)
      {
        TMR_SetVal(HeatPumpTimer, 0);
        TMR_Stop(HeatPumpTimer);
        HeatPumpState = PUMP_OFF;
        firstTimeWinDfrst = 1;
      }
    }
    else if (  WinterDefrostStatus == WIN_DERST_HEATER_RUN 
        || WinterDefrostStatus == WIN_DERST_OUT_RUN)
    {     
      if (TMR_GetVal(HeatPumpTimer) >= 60)
      {
        TMR_Stop(HeatPumpTimer);
        TMR_SetVal(HeatPumpTimer, 60);
        firstTimeWinDfrst = 1;
      }
    }
  }
}

void SetPump(u8 state)
{
  //XCT_SetAutoVal(&Pump, state); 
}

void SetHeatPump(u8 state)
{
  //XCT_SetAutoVal(&HEATPUMP_1, state); 
}

