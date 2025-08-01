#include "r_cg_macrodriver.h"
#include "BitIO.h"
#include "WaterFlow.h"
#include "mytypedefine.h"
#include "Pump.h"
#include "SysTimer.h"
#include "indoorErrorManager.h"
#include "EeValue1.h"
#include "OutdoorProxy.h"
#include "IndoorProxy.h"

u8 WaterFlowState = WATERFLOWOFF;
u8 WaterFlowState1 = WATERFLOWOFF;

void CheckWaterFlow(void)
{
  static u16 waterFlowKeepSec;
  static u16 waterFlowErrLastSec;
  static u16 pumpOnKeepSec;
  static u16 waterFlowSec;
  static u16 WaterFlowCnt = 0;
  static u16 HourCnt;
  static u32 LockSec;
  static u8 LockEn = 0;
  
  if (0)
  {
    waterFlowSec = 0;
    waterFlowErrLastSec = (u16)3*60*40;
    pumpOnKeepSec = 0;
    waterFlowSec = 0;
    WaterFlowState1 = WATERFLOWNORMAL;
    WaterFlowState = WATERFLOWNORMAL;
  }
  else
  {
    if (WaterFlowState1 == WATERFLOWOFF)
    {
      if (HeatPumpState == PUMP_ON)
      {
        /* 
        if (   (!SwType.SwFlow && OutdoorAttribute.WaterModulerType != SEPARATE)
          || (!IU.IDs[0]._WaterFlowSw && OutdoorAttribute.WaterModulerType == SEPARATE))
        */
        if (0)
        {
          waterFlowSec++;
          if (waterFlowSec > (u16)30 * 40)
          {
            waterFlowSec = 0;
            WaterFlowState1 = WATERFLOWNORMAL;
          }
        }
        else
        {
          waterFlowSec = 0;
        }
      }
    }
    else if (WaterFlowState1 == WATERFLOWNORMAL)
    {
      if (WaterFlowState == WATERFLOWABNORMAL 
        || WaterFlowState == WATERFLOWLOCK
        || WaterFlowState == WATERFLOWOFF)
      {
        WaterFlowState1 = WATERFLOWOFF;
      }
    }
    
    if (WaterFlowState == WATERFLOWOFF)
    {
      if (HeatPumpState == PUMP_ON)
      {
        waterFlowErrLastSec = (u16)3*60*40;
        pumpOnKeepSec = 0;
        WaterFlowState = WATERFLOWCHECKING;
      }
    }
    else if (WaterFlowState == WATERFLOWCHECKING)
    {
      if (HeatPumpState == PUMP_ON)
      {
        if (pumpOnKeepSec >= (u16)((u16)E2Param.IndoorParamValue.WaterFlowCheckDelayMin * 60 * 40))
        {
          pumpOnKeepSec = (u16)((u16)E2Param.IndoorParamValue.WaterFlowCheckDelayMin*60*40);
          
          /* 
          if ( (!SwType.SwFlow && OutdoorAttribute.WaterModulerType != SEPARATE)
          || (!IU.IDs[0]._WaterFlowSw && OutdoorAttribute.WaterModulerType == SEPARATE))
          */
          if (0)
          {
            if (waterFlowKeepSec > (u16)30 * 40)
            {
              pumpOnKeepSec = 0;
              WaterFlowState = WATERFLOWNORMAL;
              waterFlowKeepSec = 0;
              waterFlowErrLastSec = (u16)3*60*40;
            }
            else
            {
              waterFlowKeepSec++;
            }
          }
          else
          {
            if (waterFlowKeepSec <= (u16)30 * 40)
            {
              waterFlowErrLastSec = 3*60*40;
              waterFlowKeepSec = 0;
              WaterFlowState = WATERFLOWABNORMAL;
              pumpOnKeepSec = 0;
            }
          }
        }
        else
        {
          pumpOnKeepSec++;
        }
      }
      else if (HeatPumpState == PUMP_OFF)
      {
        waterFlowKeepSec = 0;
        pumpOnKeepSec = 0;
        WaterFlowState = WATERFLOWOFF;
        waterFlowErrLastSec = (u16)3*60*40;
      }
    }
    else if (WaterFlowState == WATERFLOWNORMAL)
    {
      if (HeatPumpState == PUMP_OFF)
      {
        waterFlowErrLastSec = (u16)3*60*40;
        pumpOnKeepSec = 0;
        waterFlowKeepSec = 0;
        WaterFlowState = WATERFLOWOFF;
      }
      else if (HeatPumpState == PUMP_ON)
      {
        /* 
        if ( (!SwType.SwFlow && OutdoorAttribute.WaterModulerType != SEPARATE)
          || (!IU.IDs[0]._WaterFlowSw && OutdoorAttribute.WaterModulerType == SEPARATE))
        */
        if (0) 
        {
          waterFlowKeepSec = 0;
        }
        else
        {
          waterFlowKeepSec++;
        }
        
        if (waterFlowKeepSec >= (u16)40 * 40) //40 SEC
        {
          WaterFlowCnt = 0;
          waterFlowKeepSec = 0;
          WaterFlowState = WATERFLOWABNORMAL;
          waterFlowErrLastSec = (u16)3*60*40;
        }
      }
    }
    else if (WaterFlowState == WATERFLOWABNORMAL)
    {
      if (HeatPumpState == PUMP_ON)
      {
        IdrFault.fault_Flow = 1;
        /* 
        if ( (!SwType.SwFlow && OutdoorAttribute.WaterModulerType != SEPARATE)
          || (!IU.IDs[0]._WaterFlowSw && OutdoorAttribute.WaterModulerType == SEPARATE))
        */
        if(0)
        {
          waterFlowKeepSec++;
        }
        else
        {
          waterFlowKeepSec = 0;
        }
        waterFlowErrLastSec--;
        if (waterFlowErrLastSec > 0)
        {
          if (waterFlowKeepSec >= (u16)20 * 40)
          {
            WaterFlowCnt = 0;
            IdrFault.fault_Flow = 0;
            WaterFlowState = WATERFLOWNORMAL;
            waterFlowErrLastSec = 3*60*40;
            waterFlowKeepSec = 0;
          }
        }
        else if (waterFlowErrLastSec == 0)
        {
          WaterFlowState = WATERFLOWLOCK;
          waterFlowErrLastSec = (u16)3*60*40;
          waterFlowKeepSec = 0;
          HourCnt++;
        }
      }
      else if (HeatPumpState == PUMP_OFF)
      {
        waterFlowKeepSec = 0;
        WaterFlowState = WATERFLOWOFF;
        IdrFault.fault_Flow = 0;
        waterFlowErrLastSec = 3*60*40;
        WaterFlowCnt = 0;
      }
    }
    else if (WaterFlowState == WATERFLOWLOCK)
    {
      //waiting for Power On again
      IdrFault.fault_Flow = 1;
      LockEn = 1;
      
      if (HourCnt < 3)
      {
        if (WaterFlowCnt > (u16)3*60*40)  //保持3分钟0
        {
          WaterFlowCnt = 0;
          IdrFault.fault_Flow = 0;
          waterFlowKeepSec = 0;
          WaterFlowState = WATERFLOWOFF;
          IdrFault.fault_Flow = 0;
          waterFlowErrLastSec = 3*60*40;
        }
        else
          WaterFlowCnt++;
      }
    }
    
    if (LockEn)
    {
      LockSec++;
      if (LockSec > (u32)1*60*60*40) //如果1小时内机组未报3次故障,则清除 0
      {
        if (HourCnt < 3)
        {
          LockEn = 0;
          LockSec = 0;
          HourCnt = 0;
        }
      }
    }
  }
}


