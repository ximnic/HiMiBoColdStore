#define APPCFG_GLOBAL
#define GLOBLE
#include "r_cg_macrodriver.h"
//#include "Vardefine.h"
//
//#include "ADC.h"
#include "Sensors.h"
#include "mytypedefine.h"
#include "Systimer.h"
#include "PCCom.h"
#include "BitIO.h"
#include "PmvDriver.h"
//#include "EEPROM.h"
// #include "FanDriver.h"
// #include "CompDriver.h"
// #include "SV.h"
// #include "CH.h"
// #include "BUSDeviceMan.h"
#include "OutdoorProxy.h"
//#include "DigitalLEDDriver.h"
#include "MacroDefine.h"
#include "PmvDriver.h"
#include "CHINVCompDriver.h"
#include "dio.h"
#include "RunStsMk.h"
#include "EEValue1.h"
#include "indoorproxy.h"
//#include "PCBTestDrv.h"
//#include "LockControl.h"
//#include "Modbus_Rtu.h"
//#include "ModbusCommDrv.h"
//#include "E2Data.h"
#include "LineCommDriver.h"
#include <stdlib.h>
#include "Modbus_Rtu.h"
#include "r_cg_wdt.h"
#include "OtherLoadControl.h"

static void RAM_inia(void);
static void RandInit(void);

/**********************************************************
Description:Application初始化函数调用
Input:      None
Output:     None
Return:     None
**********************************************************/
void App_Config(void)
{
  vu8 idx = 0;
  static u8 ChannelIdx = 0;
  //STM32CpuID_Init();

  dgLed4Init();
  
  TMR_Init();
  RAM_inia();
  Mb_Init(pCOM1_CfgTCB);
  Mb_Init(pCOM0_CfgTCB);
  //GetReleaseDate();
  //EE_Reset();
  //EeInit();
  //EE_Reset();
  RefreshBswIO();
  OutdoorAttributeInit();
  SENSOR_Init();
  R_WDT_Restart();
  InitE2Data();
  R_WDT_Restart();
  //RefreshBitIO(0, Channel4051);
  //Mb_Init(pCOM1_CfgTCB);
  RunSts_Init();
  INVComp.Init();
  //FanPidInit();
  //DCFan2.Init();
  //LEV1.Init();
  //LEV2.Init();
  PmvParamDeInit(&PMV1);
  PmvParamDeInit(&PMV2);
  TRelayInit();
  TDCFanInit();
  //PCCom_Reset();
  //LockStateInit();
  ModbusParamUpdata();
  IndoorInit();
  LineCommParamInit();
  LineCommParamInitForHuida();
  //RandInit();
}

void RAM_inia(void)
{
  //初始化传感器的数值 0
  MyTs = 24 degree;
  MyTao = 24 degree;
  MyTd  = 24 degree;
  MyTcm = 24 degree;
  MyToutDef = 24 degree; 
  MyTindoor = 24 degree; 
  MyTidrFanout = 24 degree; 
  MyTidrEm = 24 degree; 
}



