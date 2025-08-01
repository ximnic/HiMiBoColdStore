#include "r_cg_macrodriver.h"
#include "mytypedefine.h"
#include "DCPump.h"
#include "RunStsMk.h"
#include "MdMake.h"
#include "EeValue1.h"
#include "Sensors.h"
#include "IndoorProxy.h"
#include "WaterFlow.h"

u8 PumpDuty = 50;
u8 MinPumpDuty;

static u16 PumpCnt;

void DcPumpInit(void)
{
  MinPumpDuty = E2Param.IndoorParamValue.DcPumpMinPercent;
}

void DcPumpRun(void)
{ 
  if (RunSts.Val <= RS_THERMOFF)
  {
    PumpDuty = E2Param.IndoorParamValue.DcPumpStandbyPercent;
  }
  else if (RunSts.Val == RS_STARTUP)
  {
    PumpDuty = E2Param.IndoorParamValue.DcPumpStartupPercent;
  }
  else if (RunSts.Val == RS_NORMAL)
  {
    if (PumpCnt > 10*40)
    {
      if (WaterFlowState != WATERFLOWNORMAL)
      {
        MinPumpDuty += 5;
        if (MinPumpDuty > E2Param.IndoorParamValue.DcPumpMaxPercent)
        {
          MinPumpDuty = E2Param.IndoorParamValue.DcPumpMaxPercent;
        }
        
        if (MinPumpDuty < E2Param.IndoorParamValue.DcPumpMinPercent)
        {
          MinPumpDuty = E2Param.IndoorParamValue.DcPumpMinPercent;
        }
      }
      
      PumpCnt = 0;
      if (OpMode == MD_COOL)
      {
        if ((IU.IDs[0]._Tindoor - IU.IDs[0]._Teo) >= (s16)(E2Param.IndoorParamValue.DcPumpCoolRunTarget + 3) degree) 
        {
          PumpDuty += 3;
        }
        else if ((IU.IDs[0]._Tindoor - IU.IDs[0]._Teo) >= (s16)(E2Param.IndoorParamValue.DcPumpCoolRunTarget + 1) degree) 
        {
          PumpDuty += 1;
        }
        else if ((IU.IDs[0]._Tindoor - IU.IDs[0]._Teo) <= (s16)(E2Param.IndoorParamValue.DcPumpCoolRunTarget - 2) degree) 
        {
          PumpDuty -= 3;
        }
        else if ((IU.IDs[0]._Tindoor - IU.IDs[0]._Teo) <= (s16)(E2Param.IndoorParamValue.DcPumpCoolRunTarget - 1) degree) 
        {
          PumpDuty -= 1;
        }
        
        if (PumpDuty > E2Param.IndoorParamValue.DcPumpMaxPercent)
        {
          PumpDuty = E2Param.IndoorParamValue.DcPumpMaxPercent;
        }
        else if (PumpDuty < MinPumpDuty)
        {
          PumpDuty = MinPumpDuty;
        }
      }
      else
      {
        if ((IU.IDs[0]._Teo - IU.IDs[0]._Tindoor) >= (s16)(E2Param.IndoorParamValue.DcPumpHeatRunTarget + 3) degree) 
        {
          PumpDuty += 3;
        }
        else if ((IU.IDs[0]._Teo - IU.IDs[0]._Tindoor) >= (s16)(E2Param.IndoorParamValue.DcPumpHeatRunTarget + 1) degree)  
        {
          PumpDuty += 1;
        }
        else if ((IU.IDs[0]._Teo - IU.IDs[0]._Tindoor) <= (s16)(E2Param.IndoorParamValue.DcPumpHeatRunTarget - 2) degree)  
        {
          PumpDuty -= 3;
        }
        else if ((IU.IDs[0]._Teo - IU.IDs[0]._Tindoor) <= (s16)(E2Param.IndoorParamValue.DcPumpHeatRunTarget - 1) degree)  
        {
          PumpDuty -= 1;
        }
        
        if (PumpDuty > E2Param.IndoorParamValue.DcPumpMaxPercent)
        {
          PumpDuty = E2Param.IndoorParamValue.DcPumpMaxPercent;
        }
        else if (PumpDuty < MinPumpDuty)
        {
          PumpDuty = MinPumpDuty;
        }
      }
    }
    else
    {
      PumpCnt++;
    }
  }
  else if (RunSts.Val == RS_OILRETURN)
  {
    PumpDuty = E2Param.IndoorParamValue.DcPumpOilRetPercent;
  }
  else if (RunSts.Val == RS_HEAT_DEFROST)
  {
    PumpDuty = E2Param.IndoorParamValue.DcPumpDeforstPercent;
  }
  else
  {
    PumpDuty = E2Param.IndoorParamValue.DcPumpMaxPercent;
  }
}

