#include "r_cg_macrodriver.h"
#include "WaterSterilized.h"
#include "EeValue1.h"
#include "BitIO.h"
#include "OutdoorProxy.h"
#include "Sensors.h"
#include "IndoorProxy.h"


u8 WaterSterilized;

static u32 WaterSterilizedCnt;
static u16 WaterSterilizedKeepCnt;

void WaterSterilizedCheck(void)
{
  if (OutdoorAttribute.RefrigerantType == USE_HEATWATER)
  {
    if (E2Param.IndoorParamValue.WaterHeaterEnable)
    {
      if (   E2Param.IndoorParamValue.WaterSterilizedTempr == 0 
        || E2Param.IndoorParamValue.WaterSterilizedPeriod == 0)
      {
        WaterSterilizedCnt = 0;
        WaterSterilized = 0;
      }
      else if (IU.IDs[0]._Ttank < (s16)E2Param.IndoorParamValue.WaterSterilizedTempr degree)
      {
        WaterSterilizedCnt++;
        WaterSterilizedKeepCnt = 0;
        
        if (WaterSterilizedCnt >= (u32)E2Param.IndoorParamValue.WaterSterilizedPeriod * 24 * 3600 * 40)
        {
          WaterSterilizedCnt = (u32)E2Param.IndoorParamValue.WaterSterilizedPeriod * 24 * 3600 * 40;
          WaterSterilized = 1;
        }
      }
      else
      {
        WaterSterilizedKeepCnt++;
        
        if (WaterSterilizedKeepCnt >= (u16)E2Param.IndoorParamValue.WaterSterilizedKeepMin * 60 * 40)
        {
          WaterSterilized = 0;
          WaterSterilizedCnt = 0;
          WaterSterilizedKeepCnt = 0;
        }
      }
    }
    else
    {
      WaterSterilizedKeepCnt = 0;
      WaterSterilizedCnt = 0;
      WaterSterilized = 0;
    }
  }
  else
  {
    WaterSterilizedKeepCnt = 0;
    WaterSterilizedCnt = 0;
    WaterSterilized = 0;
  }
}



