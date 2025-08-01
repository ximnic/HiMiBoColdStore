#include "r_cg_macrodriver.h"
#include "PCBTest.h"
#include "Sensors.h"
#include "BitIO.h"
#include "mytypedefine.h"
#include "resourcemap.h"
#include "executor.h"
#include "DIO.h"
#include "SysTimer.h"
//#include "DgtlDispDriver.h"
#include "ChInvCompDriver.h"
#include "Modbus_Rtu.h"
#include "PCBTest.h"
#include "PortDefine.h"
#include "mdmake.h"

u8 PCBTestErr = 0;

tNumBit NumBitForBSW;
tNumBit NumBitForSW;
tNumBit NumBitForSensor;
tNumBit NumBitEepAndPower;

u8 ValveTestIdx;
u8 ValveJumpEnable;
//u8 PCBTestEnable = 0;
extern u16 *pInputReg; 

u8 PackPCB_TEST_ECHO_18H(u8 *pBuf);

void PCBTestRun(void)
{ 
  static u8 Idx = 0;
  static u8 EevIdx = 0;
  static u16 Cnt = 0;
  static u16 EevCnt = 0;
  static u16 TestCnt = 0;
  static u16 Wait = 0;
  //u16 DcFanSpeed = 500;
  
  PCBTestErr = 0;
  
  /*
  Wait++;
  if ( Wait < 40 )
  {
    return;
  }
  Wait = 40;

  if (PCBTestEnable == 0)
    return;
  */

  if (SwType.SwTest == 0)
    return;

  /*
  if (POWER_RY1)
  {
    XCT_SetAutoVal(&DCFan1, DcFanSpeed);
    XCT_SetAutoVal(&DCFan2, DcFanSpeed);
    XCT_SetAutoVal(&INVComp, 30 rps);
  }
  */
  
  /* 
  if (BSW_TRP == 1) PCBTestErr = 0xF8;
  else if (BSW_WV4TYPE == 1) PCBTestErr = 0xF1;
  else if (BSW_REF == 1) PCBTestErr = 0xF2;
  else if (BSW_WATEREN == 1) PCBTestErr = 0xF3;
  else if (BSW_FAN == 1) PCBTestErr = 0xF4;
  else if (BSW_HP1 == 1) PCBTestErr = 0xF5;
  else if (BSW_HP2 == 1) PCBTestErr = 0xF6;
  else if (BSW_HP3 == 1) PCBTestErr = 0xF7;
  */
  
  if ( PI_BSW1_1 || PI_BSW1_2 || PI_BSW1_3 || PI_BSW1_4 ) PCBTestErr = 0xCF; //0xF1;
  else if ( PI_BSW2_1 || PI_BSW2_2 || PI_BSW2_3 || PI_BSW2_4 ) PCBTestErr = 0xCE; //0xF2; 

  /*
  else if (SwType.SwHp) PCBTestErr = 0xE1;
  else if (SwType.SwLp) PCBTestErr = 0xE2;
  else if (SwType.SwCp) PCBTestErr = 0xE3;
  //else if (SwType.SwFlow) PCBTestErr = 0xE4;  
  else if (SwType.StoreDoorState) PCBTestErr = 0xE4;  
  else if (SwType.SwOnOff) PCBTestErr = 0xE5;
  */
  else if (PI_SW_TS1 == 0) PCBTestErr = 0xE1;
  else if (PI_SW_TS2 == 0) PCBTestErr = 0xE2;
  else if (PI_SW_TS3 == 0) PCBTestErr = 0xE3;
  //else if (SwType.SwFlow) PCBTestErr = 0xE4;  
  else if (PI_SW_TS4 == 0) PCBTestErr = 0xE4;  
  else if (PI_SW_TS5 == 0) PCBTestErr = 0xE5;

  /*
  else if (MyTao > 30 degree || MyTao < 20 degree) PCBTestErr = 0xE6;
  else if (MyTs > 30 degree  || MyTs  < 20 degree) PCBTestErr = 0xE7;
  //else if (MyTdef > 30 degree || MyTdef < 20 degree) PCBTestErr = 0xE8;  
  else if (MyToutDef > 30 degree || MyToutDef < 20 degree) PCBTestErr = 0xE8;  
  else if (MyTcm > 30 degree || MyTcm < 20 degree) PCBTestErr = 0xE9;
  else if (MyTd > 70 degree || MyTd < 50 degree) PCBTestErr = 0xEA;
  
  //else if (MyTeo > 30 degree || MyTeo < 20 degree) PCBTestErr = 0xEB;
  else if (MyTidrFanout > 30 degree || MyTidrFanout < 20 degree) PCBTestErr = 0xEB; 
  
  //else if (MyTei > 30 degree || MyTei < 20 degree) PCBTestErr = 0xEC; 
  else if (MyTindoor > 30 degree || MyTindoor < 20 degree) PCBTestErr = 0xEC; 
  
  //else if (MyTliq > 30 degree || MyTliq < 20 degree) PCBTestErr = 0xED; 
  else if (MyTidrEm > 30 degree || MyTidrEm < 20 degree) PCBTestErr = 0xED; 
  //else if (MyTtank > 30 degree || MyTtank < 20 degree)PCBTestErr = 0xEE;
  */
  //TH1-C1
  else if (MyToutDef > (s16)30 degree || MyToutDef < (s16)20 degree)   PCBTestErr = 0xA2; //0xC1; //0xEA;  
  //TH2-C2
  else if (MyTcm > (s16)30 degree  || MyTcm  < (s16)20 degree) PCBTestErr = 0xA8; //0xC2; //0xE7; 
  //TH3-C3
  else if (MyTd > (s16)70 degree || MyTd < (s16)60 degree) PCBTestErr = 0xA4; //0xC3; //0xE6; 
  //TH4-C4
  else if (MyTs > (s16)30 degree || MyTs < (s16)20 degree) PCBTestErr = 0xA7; //0xC4; //0xE8; 
  //TH5-C5
  else if (MyTindoor > (s16)30 degree || MyTindoor < (s16)20 degree) PCBTestErr = 0xF2; //0xC5; //0xED;
  //TH6-C6
  else if (MyTao > (s16)30 degree || MyTao < (s16)20 degree) PCBTestErr = 0xA1; //0xC6; //0xE9;
  //TH7-C7
  else if (MyTidrFanout > (s16)30 degree || MyTidrFanout < (s16)20 degree) PCBTestErr = 0xF4; //0xC7; //0xEC;
  //TH8-C8
  else if (MyTidrEm > (s16)30 degree || MyTidrEm < (s16)20 degree) PCBTestErr = 0xF3; //0xC8; //0xEB;
  //Ps-CE
  else if (MyPs > (s16)25 bar || MyPs < (s16)5 bar) PCBTestErr = 0xAC; //0xCE;
  //Pd-CD
  else if (MyPd > (s16)45 bar || MyPd < (s16)10 bar) PCBTestErr = 0xAB; //0xCD;

  /*
  else if (INVCompComNotOK) PCBTestErr = 0x5C;
  else if (INVComp.Error.Flag.IpmTempHighErr) PCBTestErr = 0xD9;
  else if (INVComp.Error.Flag.IpmTempAdcErr)PCBTestErr = 0xD2;
  else if (INVComp.Error.Flag.IpmCurrentCheckErr || INVComp.Error.Flag.CT1_Err || INVComp.Error.Flag.IpmCurrentErr)PCBTestErr = 0xD5;
  else if (INVComp.Error.Flag.CompUpFail || INVComp.Error.Flag.IpmxxErr || INVComp.Error.Flag.IpmLoseStepErr) PCBTestErr = 0xDA;
  else if (INVComp.Error.Flag.IpmErr) PCBTestErr = 0xD1;
  else if (INVComp.Error.Flag.IpmVoltageLow || INVComp.Error.Flag.IpmVoltageHigh || INVComp.Error.Flag.AcVoltageErr) PCBTestErr = 0xD6;
  //else if (INVComp.Error.Byte[0] || INVComp.Error.Byte[1]) PCBTestErr = 0xDB;
  else if (DCFan1.Error) PCBTestErr = 0x63;
  else if (DCFan2.Error) PCBTestErr = 0x33;
  else
  {
    TestCnt++;
    if (Idx >= 8 && TestCnt >= 12*40)
    {
      TestCnt = 12*40;
      PCBTestErr = 0x4A;
    }
    else
    {
      PCBTestErr = 0;
    }
  }
  */
  else
  {
    if ( XCT_GetCurVal(&INVComp) < 20 rps)
    {
      PCBTestErr = 0xED;
    }
    else if((XCT_GetCurVal(&DCFan1) > (u16)(500+300)) || (XCT_GetCurVal(&DCFan1) < (u16)(500-300)))
    {
      PCBTestErr = 0xEE;
    }
    else if((XCT_GetCurVal(&DCFan2) > (u16)(500+300)) || (XCT_GetCurVal(&DCFan2) < (u16)(500-300)))
    {
      PCBTestErr = 0xEF;
    }
    else if (Idx >= 9)
    {
      PCBTestErr = 0x4A;
      //PCBTestErr = 0;
    }
    else
    {
      PCBTestErr = 0x4A;
      //PCBTestErr = 0;
    }
  }
  
  if (Cnt > 20)
  {
    Cnt = 0;
    if (Idx >= 8)
      Idx = 8;
    else
      Idx++;
  }
  else
    Cnt++;
  
  if (Idx >= 4)
  {
    POWER_RY1 = 1;
  }
  
  /* 检测输出量 */
  switch (Idx)
  {
    case 0: OUT1_RY = 1;break;
    case 1: OUT2_RY = 1;break;
    case 2: OUT3_RY = 1;break;
    case 3: OUT4_RY = 1;break;
    case 4: OUT5_RY = 1;break;
    case 5: OUT6_RY = 1;break;
    case 6: OUT7_RY = 1;break;
    case 7: OUT8_RY = 1;break; 
    case 8: OUT_K10_RY = 1;break; 
  }
  
  if (EevCnt > 20)
  {
    EevCnt = 0;
    if (EevIdx >= 8)
      EevIdx = 0;
    else
      EevIdx++;
  }
  else
    EevCnt++;
    
  switch(EevIdx)
  {
    case 0: PMV_A_1 = 1;  PMV_B_4 = 0;  PMV_A_2 = 0; break;
    case 1: PMV_A_2 = 1;  PMV_A_1 = 0;  PMV_A_3 = 0; break;
    case 2: PMV_A_3 = 1;  PMV_A_2 = 0;  PMV_A_4 = 0; break;
    case 3: PMV_A_4 = 1;  PMV_A_3 = 0;  PMV_B_1 = 0; break;
    case 4: PMV_B_1 = 1;  PMV_A_4 = 0;  PMV_B_2 = 0; break;
    case 5: PMV_B_2 = 1;  PMV_B_1 = 0;  PMV_B_3 = 0; break;
    case 6: PMV_B_3 = 1;  PMV_B_2 = 0;  PMV_B_4 = 0; break;
    case 7: PMV_B_4 = 1;  PMV_B_3 = 0;  PMV_A_1 = 0; break;
    default: break;
  }
}

u8 PackPCB_TEST_ECHO_18H(u8 *pBuf)
{
  //PCBTestEnable = 0;
  pBuf[1] = 0xf1;
  pBuf[2] = 0xc1;
  pBuf[3] = 0x18;
  pBuf[4] = 9*2 + 9;
  
  pBuf[5] = 0;
  pBuf[6] = 9;
  /* 监测数量 */
  pBuf[7] = 4; /* 开关 */
  pBuf[8] = 2; /* 拨码 */
  
  /* 开关量 */
  pBuf[9] = NumBitForSW.tNumU8.uHigh8;
  pBuf[10] = NumBitForSW.tNumU8.uLow8;
  
  /* 拨码开关 */
  pBuf[11] = NumBitForBSW.tNumU8.uHigh8;
  pBuf[12] = NumBitForBSW.tNumU8.uLow8;
  
  /* 温度监测数量 */
  pBuf[13] = 8; /* 温度AD */
  pBuf[14] = 0;
  
  /* 温度 */
  pBuf[15] = NumBitForSensor.tNumU8.uHigh8;
  pBuf[16] = NumBitForSensor.tNumU8.uLow8;
  
  /* 其他AD */
  pBuf[17] = 0;
  pBuf[18] = 0;
  
  /* 控制器版本 */
  pBuf[19] = 0x10;
  /* 其他信息监测 */
  pBuf[20] = 0;
  
  if (NumBitEepAndPower.wholeBit.Bit9 == 0)
    pBuf[20] |= 0x01;
  
  if (ModbusComNotOK == 1)
    pBuf[20] |= 0x04;
  
  if (INVCompComNotOK == 1)
    pBuf[20] |= 0x08;
    
  //if (POWER_RY1)
  {
    XCT_SetAutoVal(&INVComp, 40 rps);
  }
  
  /* 软件发布日期 */
  pBuf[21] = 0x18;
  pBuf[22] = 0x10;
  
  /* 软件发布日期2 */
  pBuf[23] = 0x26;
  pBuf[24] = 3;
  
  return pBuf[4];
}

