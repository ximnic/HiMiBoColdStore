#include "r_cg_macrodriver.h"
#include "DIO.h"
#include "ResourceMap.h"
#include "Executor.h"
#include "mytypedefine.h"
#include "CHINVCompDriver.h"

static void TRelay_Init(TRelay* pSV){}

/****************************************
****************************************/

CreatObj1(OutAcFan1, TRelay, Executor1, RSCID_OUTACFAN1);
CreatObj1(OutAcFan2, TRelay, Executor1, RSCID_OUTACFAN2);
CreatObj1(WV4, TRelay, Executor1, RSCID_WV4);
//CreatObj1(CHi, TRelay, Executor1, RSCID_CRANK_HEATER);
//CreatObj1(CH2, TRelay, Executor1, RSCID_BTM_HEATER);
CreatObj1(BtmHeater, TRelay, Executor1, RSCID_BTM_HEATER);      
CreatObj1(EVI, TRelay, Executor1, RSCID_EVI);
CreatObj1(LIQ_SV, TRelay, Executor1, RSCID_LIQ_SV);
CreatObj1(CrankHeater, TRelay, Executor1, RSCID_CRANK_HEATER);  
CreatObj1(DrainWaterHeat, TRelay, Executor1, RSCID_DRAINWATERHEAT); 
CreatObj1(IdrACFan, TRelay, Executor1, RSCID_IDRACFAN); 

///CreatObj1(SVA_1, TRelay, Executor1, RSCID_SVA);
///CreatObj1(SVB, TRelay, Executor1, RSCID_SVB);
///CreatObj1(Pump, TRelay, Executor1, RSCID_PUMP);
///CreatObj1(Heater, TRelay, Executor1, RSCID_HEAT);
///CreatObj1(WaterHeater,TRelay, Executor1, RSCID_WATERHEATER);
///CreatObj1(HEATPUMP_1, TRelay, Executor1, RSCID_HEATPUMP); 

void TRelayInit(void)
{
  OutAcFan1_Init();
  OutAcFan2_Init();
  WV4_Init();
  BtmHeater_Init();
  EVI_Init();
  LIQ_SV_Init();
  CrankHeater_Init();
  DrainWaterHeat_Init(); 
  IdrACFan_Init(); 
  
  ///SVA_1_Init();
  ///SVB_Init();
  ///Pump_Init();
  ///Heater_Init();
  
  ///WaterHeater_Init();
  ///HEATPUMP_1_Init();
}

