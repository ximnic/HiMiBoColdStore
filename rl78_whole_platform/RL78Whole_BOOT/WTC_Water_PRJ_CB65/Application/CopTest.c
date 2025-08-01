#include "r_cg_macrodriver.h"
#include "mytypedefine.h"
#include "CopTest.h"
#include "Dio.h"
#include "ChINVCompDriver.h"
#include "EEValue1.h"
#include "indoorProxy.h"
#include "myEnumtypesdefine.h"
#include "OutdoorProxy.h"
#include "RunStsMk.h"
#include "Sensors.h"
#include "PmvDriver.h"
#include "MDMAKE.h"
#include "OtherloadControl.h"

static void SeevAction(void);
static void InvAndEevAction(void);

void RunCopTest(void)
{
  static u8 FormalHeatIdx;
  
  if (OpMode == MD_HEAT 
    && FormalHeatIdx != E2Param.IndoorParamValue.COPTestIdx
    && E2Param.IndoorParamValue.COPTestIdx > 10
    && E2Param.IndoorParamValue.COPTestIdx < 23)
  {
    FormalHeatIdx = E2Param.IndoorParamValue.COPTestIdx;
    return;
  }
  
  if (IU.IDs[0]._OpMode == MD_COOL)
  {
    FormalHeatIdx = 0;
    if (E2Param.IndoorParamValue.COPTestIdx >= 1 && E2Param.IndoorParamValue.COPTestIdx <= 4)
    {
      XCT_SetAutoVal(&INVComp, (u16)E2Data.Variables.CoolCopRps[E2Param.IndoorParamValue.COPTestIdx - 1] rps);
      SetDCFan1Level(6);
      SetDCFan2Level(6);
      SetFanCmd(6);
      SetAutoVal(&PMV1,    (u16)E2Data.Variables.CoolCopEEV[E2Param.IndoorParamValue.COPTestIdx - 1] * 2);
      SetAutoVal(&PMV2,    (u16)E2Data.Variables.CoolCopSEEV[E2Param.IndoorParamValue.COPTestIdx - 1] * 2);
      INVComp.PFC_cmd = 1;
    }
    else
    {
      XCT_SetAutoVal(&INVComp, (u16)E2Data.Variables.CoolCopRps[0] rps);
      SetDCFan1Level(6);
      SetDCFan2Level(6);
      SetFanCmd(6);
      SetAutoVal(&PMV1,    (u16)E2Data.Variables.CoolCopEEV[0] * 2);
      SetAutoVal(&PMV2,    (u16)E2Data.Variables.CoolCopSEEV[0] * 2);
      INVComp.PFC_cmd = 1;
    }
  }
  else if (IU.IDs[0]._OpMode == MD_HEAT)
  {
    if (E2Param.IndoorParamValue.COPTestIdx >= 11 && E2Param.IndoorParamValue.COPTestIdx <= 22)
    {
      XCT_SetAutoVal(&INVComp, (u16)E2Data.Variables.HeatCopRps[E2Param.IndoorParamValue.COPTestIdx - 11] rps);
      SetDCFan1Level(E2Data.Variables.HeatCopFanLevel[E2Param.IndoorParamValue.COPTestIdx - 11]);
      SetDCFan2Level(E2Data.Variables.HeatCopFanLevel[E2Param.IndoorParamValue.COPTestIdx - 11]);
      SetFanCmd(E2Data.Variables.HeatCopFanLevel[E2Param.IndoorParamValue.COPTestIdx - 11]);
      SetAutoVal(&PMV1, (u16)E2Data.Variables.HeatCopEEV[E2Param.IndoorParamValue.COPTestIdx - 11] * 2);
      SetAutoVal(&PMV2, (u16)E2Data.Variables.HeatCopSEEV[E2Param.IndoorParamValue.COPTestIdx - 11] * 2);
      INVComp.PFC_cmd = 1;
    }
    else
    {
      XCT_SetAutoVal(&INVComp, (u16)E2Data.Variables.HeatCopRps[0] rps);
      SetDCFan1Level(E2Data.Variables.HeatCopFanLevel[0]);
      SetDCFan2Level(E2Data.Variables.HeatCopFanLevel[0]);
      SetFanCmd(E2Data.Variables.HeatCopFanLevel[0]);
      SetAutoVal(&PMV1, (u16)E2Data.Variables.HeatCopEEV[0] * 2);
      SetAutoVal(&PMV2, (u16)E2Data.Variables.HeatCopSEEV[0] * 2);
      INVComp.PFC_cmd = 1;
    }
  }
}


