#include "r_cg_macrodriver.h"
#include "PortDefine.h"
#include "mytypedefine.h"
#include "Executor.h"
#include "ResourceMap.h"
#include "EeValue1.h"
#include "OutdoorProxy.h"
#include "mdmake.h"
#include "OtherLoadControl.h"
#include "BitIO.h"

Executor* RSCMaps[MaxRSCMapSize];
Executor1* RSCMaps1[DioRSCMapSize];

void RSC_RefreshFastPort(void)
{
  if(Tick_2ms_Flg & TICK_2MS_MASK_RSC1)
  {
    Tick_2ms_Flg &= ~TICK_2MS_MASK_RSC1;
  }
  if(Tick_2ms_Flg & TICK_2MS_MASK_RSC2)
  {
    Tick_2ms_Flg &= ~TICK_2MS_MASK_RSC2;
    RSCMaps[RSCID_INVComp]->Driver();
  }
}

void RSC_RefreshPort(void)
{
  u16 idx = 0;

  //Pd-CD
  if ( SwType.SwTest ) return;

  for(idx = 0; idx < MaxRSCMapSize; ++idx)
  {
    if(RSCMaps[idx])
    {
      if(RSCMaps[idx]->Driver == 0)
      {
        if(RSCMaps[idx]->Cmd_PC == NoManualWord)RSCMaps[idx]->Cmd = RSCMaps[idx]->Cmd_Auto;
        else RSCMaps[idx]->Cmd = RSCMaps[idx]->Cmd_PC;
      }
    }
  }
  
  for(idx = 0; idx < DioRSCMapSize; ++idx)
  {
    if(RSCMaps1[idx])
    {
      if(RSCMaps1[idx]->Cmd_PC == NoManualWord)RSCMaps1[idx]->Cmd = RSCMaps1[idx]->Cmd_Auto;
      else RSCMaps1[idx]->Cmd = RSCMaps1[idx]->Cmd_PC;
    }
  }

  //if (OutdoorAttribute.FanType == ACFAN && OutdoorAttribute.HeatWaterType == NOUSE_HEATWATER) 
  if ( OutdoorAttribute.FanType == ACFAN ) 
  {
    OUT1_RY = XCT_GetCMD(RSCMaps1[RSCID_OUTACFAN1])? 1 : 0;
    XCT_Update(RSCMaps1[RSCID_OUTACFAN1],OUT1_RY);
    
    OUT2_RY = XCT_GetCMD(RSCMaps1[RSCID_OUTACFAN2])? 1 : 0;
    XCT_Update(RSCMaps1[RSCID_OUTACFAN2],OUT2_RY);
  }

  /*
  else if (OutdoorAttribute.FanType == ACFAN 
      && OutdoorAttribute.HeatWaterType == USE_HEATWATER
      && E2Param.IndoorParamValue.ModeTypeSelect > 2)
  {
    SVA = XCT_GetCMD(RSCMaps1[RSCID_ACFAN1])? 1 : 0;
    XCT_Update(RSCMaps1[RSCID_ACFAN1],SVA);
    
    WATER_HEATER = XCT_GetCMD(RSCMaps1[RSCID_ACFAN2])? 1 : 0;
    XCT_Update(RSCMaps1[RSCID_ACFAN2],WATER_HEATER);
    
    HEAT_RY2 = XCT_GetCMD(RSCMaps1[RSCID_HEAT])? 1 : 0;
    XCT_Update(RSCMaps1[RSCID_HEAT],HEAT_RY2); 
    
    XCT_Update(RSCMaps1[RSCID_HEAT],XCT_GetCMD(RSCMaps1[RSCID_HEAT])); 
  }
  else
  {
    HEAT_RY2 = XCT_GetCMD(RSCMaps1[RSCID_HEAT])? 1 : 0;
    XCT_Update(RSCMaps1[RSCID_HEAT],HEAT_RY2); 
    
    XCT_Update(RSCMaps1[RSCID_ACFAN1],XCT_GetCMD(RSCMaps1[RSCID_ACFAN1]));
    XCT_Update(RSCMaps1[RSCID_ACFAN2],XCT_GetCMD(RSCMaps1[RSCID_ACFAN2])); 
  }
  */

  OUT3_RY = XCT_GetCMD(RSCMaps1[RSCID_WV4])? 1 : 0;
  XCT_Update(RSCMaps1[RSCID_WV4],OUT3_RY);
  
  OUT4_RY = XCT_GetCMD(RSCMaps1[RSCID_BTM_HEATER])? 1 : 0;
  XCT_Update(RSCMaps1[RSCID_BTM_HEATER],OUT4_RY); 

  OUT5_RY = XCT_GetCMD(RSCMaps1[RSCID_EVI])? 1 : 0;
  XCT_Update(RSCMaps1[RSCID_EVI],OUT5_RY); 

  OUT6_RY = XCT_GetCMD(RSCMaps1[RSCID_LIQ_SV])? 1 : 0;
  XCT_Update(RSCMaps1[RSCID_LIQ_SV],OUT6_RY); 

  OUT7_RY = XCT_GetCMD(RSCMaps1[RSCID_CRANK_HEATER])? 1 : 0;
  XCT_Update(RSCMaps1[RSCID_CRANK_HEATER],OUT7_RY); 

  OUT8_RY = XCT_GetCMD(RSCMaps1[RSCID_DRAINWATERHEAT])? 1 : 0;
  XCT_Update(RSCMaps1[RSCID_DRAINWATERHEAT],OUT8_RY);

  OUT_K10_RY = XCT_GetCMD(RSCMaps1[RSCID_IDRACFAN])? 1 : 0;
  XCT_Update(RSCMaps1[RSCID_IDRACFAN],OUT_K10_RY);
  
/* 
  PUMP_RY7 = XCT_GetCMD(RSCMaps1[RSCID_PUMP])? 1 : 0;
  XCT_Update(RSCMaps1[RSCID_PUMP],PUMP_RY7); 
*/

/* 
  HeatPump = XCT_GetCMD(RSCMaps1[RSCID_HEATPUMP])? 1 : 0;
  XCT_Update(RSCMaps1[RSCID_HEATPUMP],HeatPump);
*/
}

