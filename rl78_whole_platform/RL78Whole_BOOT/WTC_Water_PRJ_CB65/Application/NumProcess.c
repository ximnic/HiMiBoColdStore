#include "r_cg_macrodriver.h"
#include "mytypedefine.h"
#include "Modbus_Rtu.h"
#include "NumProcess.h"
#include "IndoorProxy.h"
#include "OutdoorProxy.h"
#include "ErrorManager.h"
#include "MacroDefine.h"
#include "PCCom.h"
#include "BitIO.h"
#include "Sensors.h"
#include "RunStsMK.h"
#include "MDMake.h"
#include "CHINVCompDriver.h"
#include "RS_Normal.h"
#include "SysTimer.h"
#include "Dio.h"
#include "LockControl.h"
#include "IndoorErrorManager.h"
#include "LineCommDriver.h"
#include "EeValue1.h"
#include "WinterDefrostCheck.h"
#include "Modbus_Rtu.h"
#include "PmvDriver.h"
#include  "User_SysLock_Lg.h"
#include "OtherLoadControl.h"
#include "FuzzyProtect.h"
#include "EEV_Control.h"
#include "DCPump.h"
#include "IndoorErrorManager.h"
#include "MiscFunc.h"
#include "OtherLoadControl.h"

void ByteCpy(u8 *dest, u8 *src, u16 cnt)
{
  u16 i;
  for (i = 0; i < cnt; i++)
  {
    *(dest + i) = *(src + i);
  }
}

u8 GetManucontral(void)
{
  u8 i = 20;
  u8 state = 0;
  u16 GetData22 = 0;

  for (i = 20; i < 32; i++)
  {
    GetData22 = pHoldReg[i];
    if(GetData22 != 1000)
    {
      state = 1;
    }
  }

  if(ManucontralState || state)
  {
    return 1;
  }
  else
    return 0;
}

u8 GetLimitedState2(void)
{
  /*1~7限频会导致频率下降,ActiveOne最多导致不升频00*/
  if(LimitedFlg.PdHigh)
    return 1;
  else if(LimitedFlg.PsLow)
    return 2;
  else if(LimitedFlg.TdHigh)
    return 3;
  else if(LimitedFlg.IOVLHigh)
    return 4;
  else if(LimitedFlg.IiptHigh)
    return 5;
  else if(LimitedFlg.IPMHigh)
    return 6;
  else if(LimitedFlg.TempDiffHigh)
    return 7;
  else if(ActiveOne == CAP_TdHigh)
    return 11;
  else if(ActiveOne == CAP_PdHigh)
    return 12;
  else if(ActiveOne == CAP_IPMHigh)
    return 13;
  else if(ActiveOne == CAP_InvCrntHigh)
    return 14;
  else if(ActiveOne == CAP_IptCrntHigh)
    return 15;
  else if(ActiveOne == CAP_PsLow)
    return 16;

  return 0;
}

extern u16 u16Dg0; //debug,Leo
void GetMonitorData(void)
{
  u16 i = 500;
  
  pHoldReg[i + 0] = LineCmdOnOff;
  pHoldReg[i + 1] = IU.IDs[0]._TrpModeCmd; 
  pHoldReg[i + 1] = IU.IDs[0]._ModeCmd; 
  //pHoldReg[i + 1] = IU.IDs[0]._ColdStoreModeCmd;
  pHoldReg[i + 2] = RunSts.Val;

  if ( RunStsIs(RS_COOL_DEFROST) )
  {
    pHoldReg[i + 2] = RS_HEAT_DEFROST;
  }

  pHoldReg[i + 3] = RunSts.Step;
  pHoldReg[504] = GetLimitedState2(); /* 00限频原因00 */
  pHoldReg[i + 5] = GetManucontral();
  if(INVOnOffTime < 0xFFFF)
    pHoldReg[i + 6] = (u16)INVOnOffTime;
  else
    pHoldReg[i + 6] = 0xFFFE;

  if(SysLock_GetErrorLevel(&SysLockData) == 2)
  {
    pHoldReg[i + 7] =  0x54;
  }
  else if (Errors.WorstCode != 0)
  {
    pHoldReg[i + 7] = Errors.WorstCode;
  } 
  else if ( GetWarningCode() ) 
  { 
    pHoldReg[i + 7] = GetWarningCode();
  }
  else
  {
    //if (SNS_Tin.FailureFlg) 
    if (SNS_Tindoor.FailureFlg) 
      pHoldReg[i + 7]  = 0xf2;
    //else  if (SNS_Tout.FailureFlg) 
    else  if (SNS_TidrFanout.FailureFlg) 
      pHoldReg[i + 7] = 0xf4;
    else
      pHoldReg[i + 7]  = IU.IDs[0]._ErrCode;
  }
  
  pHoldReg[i + 8] = (u16)IU.IDs[0]._TaiCmd ;
  pHoldReg[i + 9] = MyTindoor; //MyTei; 
  pHoldReg[i + 10] = MyTidrFanout; //MyTeo; 
  pHoldReg[i + 11] = MyTao;
  pHoldReg[i + 12] = MyTd;
  pHoldReg[i + 13] = MyTs; 
  //pHoldReg[i + 14] = MyTdef;  
  pHoldReg[i + 14] = MyToutDef; 
  pHoldReg[i + 15] = MyTcm;
  //pHoldReg[i + 16] = MyTliq; 
  pHoldReg[i + 16] = MyTidrEm;
  pHoldReg[i + 17] = MyPd;
  pHoldReg[i + 18] = MyPs;
  pHoldReg[i + 19] = MyPd_t;
  pHoldReg[i + 20] = MyPs_t;
  pHoldReg[i + 21] = (u16)INVComp_GetCommVal(&INVComp);
  pHoldReg[i + 22] = (u16)XCT_GetCurVal(&INVComp);

  if ( SwType.SwTest ) 
  {
    pHoldReg[i + 23] = XCT_GetCMD(&DCFan1);
    pHoldReg[i + 24] = XCT_GetCurVal(&DCFan1);
    pHoldReg[i + 25] = XCT_GetCMD(&DCFan2);
    pHoldReg[i + 26] = XCT_GetCurVal(&DCFan2);
  }
  else if (OutdoorAttribute.FanType == ACFAN)
  {
    pHoldReg[i + 23] = XCT_GetCMD(&OutAcFan1);
    if(XCT_GetCurVal(&OutAcFan1))
      pHoldReg[i + 24] = 1;
    else
      pHoldReg[i + 24] = 0;

    pHoldReg[i + 25] = XCT_GetCMD(&OutAcFan2);
    if(XCT_GetCurVal(&OutAcFan2))
      pHoldReg[i + 26] = 1;
    else
      pHoldReg[i + 26] = 0;
  }
  else
  {
    pHoldReg[i + 23] = XCT_GetCMD(&DCFan1);
    pHoldReg[i + 24] = XCT_GetCurVal(&DCFan1);
    pHoldReg[i + 25] = XCT_GetCMD(&DCFan2);
    pHoldReg[i + 26] = XCT_GetCurVal(&DCFan2);
  }

  pHoldReg[i + 27] = GetCurVal(&PMV1);
  pHoldReg[i + 28] = GetCurVal(&PMV2);
  //pHoldReg[i + 28] = u16Dg0; //debug,Leo
  
  pHoldReg[i + 29] = EevReason;
  pHoldReg[i + 30] = INVComp.Tempture;
  pHoldReg[i + 31] = INVComp.DCCurrent;
  pHoldReg[i + 32] = INVComp.DCVoltage;
  pHoldReg[i + 33] = INVComp.ACCurrent;
  pHoldReg[i + 34] = INVComp.ACVoltage;
  pHoldReg[i + 35] = XCT_IsOpened(&WV4);

  if(SysPreHeat.PreHeatState)
    pHoldReg[i + 36] = 2;
  else
    pHoldReg[i + 36] = XCT_IsOpened(&CrankHeater);

  pHoldReg[i + 37] = XCT_IsOpened(&BtmHeater);

  if(E2Param.IndoorParamValue.DcPumpEnableUseShow)
    pHoldReg[i + 38] = PumpDuty; //XCT_GetCurVal(&Pump);
  else
    pHoldReg[i + 38] = 0; ///XCT_GetCurVal(&HEATPUMP_1); 
  pHoldReg[i + 38] = XCT_GetCurVal(&IdrACFan); //append,Leo

  pHoldReg[i + 39] = 0; ///XCT_GetCurVal(&Heater); 
  pHoldReg[i + 40] = DefrostRatio;

  if(OutdoorAttribute.HeatWaterType == USE_HEATWATER)
  {
    pHoldReg[i + 41] = 0;/// XCT_GetCurVal(&SVA_1);  
    pHoldReg[i + 42] = 0; ///XCT_GetCurVal(&SVB);  
  }
  else
  {
    pHoldReg[i + 41] = SwType.SwHp;
    pHoldReg[i + 42] = SwType.SwLp;
  }

  pHoldReg[i + 43] = (OU_SOFTWARE_RELEASE_VERSION / 16) * 100 + (OU_SOFTWARE_RELEASE_VERSION % 16) * 10;
  pHoldReg[i + 44] = OutdoorAttribute.IsTrple * 100 + OutdoorAttribute.Hp;
  pHoldReg[i + 45] = MyTtank;

  simulateDCFan_INV();
}

void simulated_data_Init(void)
{
  u16 i = 0;
  for(i = 551; i < 600; i++)
  {
    pHoldReg[i] = NOsimulated;
  }
  /*0000数据使用划分
  551~562：温度数据
  563~564：压力数据
  565~572：输入端口数据
  573 : 直流风机
  574 :压缩机模拟使能
  */
}

s16 Getsimulated_TempPDPS(u8 TempNum)
{
  s16 GetData = 0;
  
  GetData = pHoldReg[551 + TempNum];
  return GetData;
}

s16 GetData;
s16 Getsimulated_In(u8 IONum)
{
  GetData = pHoldReg[565 + IONum];
  return GetData;
}

unsigned char  SoftTest_FanData = 0;
unsigned char  SoftTest_INVData = 0;
void simulateDCFan_INV(void)
{
  if(pHoldReg[573] == 1)
    SoftTest_FanData = 1;
  else
    SoftTest_FanData = 0;

  if(pHoldReg[574] == 1)
    SoftTest_INVData = 1;
  else
    SoftTest_INVData = 0;
}


