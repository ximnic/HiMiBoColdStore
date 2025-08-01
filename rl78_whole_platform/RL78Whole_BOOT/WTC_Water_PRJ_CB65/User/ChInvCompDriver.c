#include "r_cg_macrodriver.h"
#include "mytypedefine.h"
#include "CompCommBsp.h"
#include "ChINVCompDriver.h"
#include "SerialDll1.h"
#include "executor.h"
#include "outdoorProxy.h"
#include "ResourceMap.h"
#include "EeValue1.h"
#include "SysTimer.h"
#include "Sensors.h"
#include "ErrorManager.h"
#include "MacroDefine.H"
#include "r_cg_serial.h"
#include "Portdefine.h"
#include "BitIO.h"
#include "NumProcess.h"
#include "OtherLoadControl.h"

#define INVHoldFreq  ((u16)45 rps)

extern u8 const DgCompDrv_Mask;

u16 RPSLimit = 120 rps;
u16 INCAcce = 160;
u16 DECAcce = 80;
u8 INVCompComNotOK = 0;
u16 FanCnt = 30;
static u8 DCFan1Level;
static u8 DCFan2Level;

#define INVCompComTimer      FAST_TIMER_IDX2
#define INVCompComPeriodTime FAST_TIMER_IDX3

#define cstBufferSize 50
#define FRAME_LEN 35

void INVCompCom_FrameChk(void);

void INVCompCom_SetWaitTime(const u16 XXms);
u16 INVCompCom_GetWaitTime(void);
//void INVCompCom_SetIC487TXState(const FunctionalState NewState);
//void INVCompCom_Uart_SendData(u8 data);
//void INVCompCom_Uart_DisableTxINT(void);

u8 INVCompCom_PackPDU(u8 *pBuf);

static u8 TxBuffer1[cstBufferSize];
#define RxBuffer1 TxBuffer1
//static u8 RxBuffer1[cstBufferSize];

static TTMR *INVCompComTimerOut = TMR_NULL;

TSerDllData INVCompCom =
{
  {(u16)(7 ms), (u16)(3 ms), (u16)(20 ms), (u16)(2 ms), (u16)(2 ms),},
  {cstBufferSize, cstBufferSize, TxBuffer1, RxBuffer1,},
  COMSTS_INIT, 0, 0, 0, RESET, RESET, RECVFRAMSTS_NONE, RESET, RESET,
  {INVCompCom_SetWaitTime, INVCompCom_GetWaitTime, INVCompCom_SetIC487TXState,},
  {INVCompCom_Uart_Config, INVCompCom_Uart_StartRecv, INVCompCom_Uart_StopRecv, INVCompCom_Uart_StartTrans, INVCompCom_Uart_SendData, INVCompCom_Uart_DisableTxINT},
};


void CreateINVSpeedStep(void);
void INVCompCom_TxTypeManager_Run(void);
u16 INVComp_UnpackData(u8 *buffer, u8 size);
u16 INVComp_UnPackZJData(u8 *buffer, u8 size);

//static void INVCompCom_Uart_StartRecv(void);
//static void INVCompCom_Uart_StopRecv(void);
//static void INVCompCom_Uart_StartTrans(const u8 firstdata);
//static void INVCompCom_Uart_DisableTxINT(void);

static u8 INVCompCom_PackZJFanData(u8 *pBuf);

CreateObjWithDriver(INVComp, TINVComp, Executor, RSCID_INVComp);
//
static void TDCFan_Init(TDCFan *pSV) {}

CreatObj1(DCFan1, TDCFan, Executor1, RSCID_DCFan1);
//
CreatObj1(DCFan2, TDCFan, Executor1, RSCID_DCFan2);

void SetDCFan1Level(u8 level)
{
  //if (level > 7)
  //  level = 6;
  if (level > 9)
    level = 9;
  else if (level < 1)
  {
    level = 0;
  }

  DCFan1Level = level;

  if (OutdoorAttribute.FanType == ACFAN)
  {
    level = 0;
  }

  switch(level)
  {
    case 0:
      XCT_SetAutoVal(&DCFan1, (u16)E2Data.Variables.UpFanSpeed[0] * 10 rpm);
      break; //0
    case 1:
      XCT_SetAutoVal(&DCFan1, (u16)E2Data.Variables.UpFanSpeed[1] * 10 rpm);
      break; //200
    case 2:
      XCT_SetAutoVal(&DCFan1, (u16)E2Data.Variables.UpFanSpeed[2] * 10 rpm);
      break; //250
    case 3:
      XCT_SetAutoVal(&DCFan1, (u16)E2Data.Variables.UpFanSpeed[3] * 10 rpm);
      break; //350
    case 4:
      XCT_SetAutoVal(&DCFan1, (u16)E2Data.Variables.UpFanSpeed[4] * 10 rpm);
      break; //450
    case 5:
      XCT_SetAutoVal(&DCFan1, (u16)E2Data.Variables.UpFanSpeed[5] * 10 rpm);
      break; //550
    case 6:
      XCT_SetAutoVal(&DCFan1, (u16)E2Data.Variables.UpFanSpeed[6] * 10 rpm);
      break; //650
    case 7:
      XCT_SetAutoVal(&DCFan1, (u16)E2Data.Variables.UpFanSpeed[7] * 10 rpm);
      break; //750
    case 8:
      XCT_SetAutoVal(&DCFan1, (u16)E2Data.Variables.UpFanSpeed[8] * 10 rpm);
      break; //850
    case 9:
      XCT_SetAutoVal(&DCFan1, (u16)E2Data.Variables.UpFanSpeed[9] * 10 rpm);
      break; //900
    default:
      break;
  }
}


void SetDCFan2Level(u8 level)
{
  if (level > 7)level = 6;
  else if (level < 1)level = 0;

  DCFan2Level = level;
  /*
  if (   OutdoorAttribute.Hp < Capacity5HP
    || OutdoorAttribute.FanType == ACFAN)
    */
  if (OutdoorAttribute.FanType == ACFAN)
  {
    level = 0;
  }

  switch(level)
  {
    case 0:
      XCT_SetAutoVal(&DCFan2, (u16)E2Data.Variables.DownFanSpeed[0] * 10 rpm);
      break; //0
    case 1:
      XCT_SetAutoVal(&DCFan2, (u16)E2Data.Variables.DownFanSpeed[1] * 10 rpm);
      break; //200
    case 2:
      XCT_SetAutoVal(&DCFan2, (u16)E2Data.Variables.DownFanSpeed[2] * 10 rpm);
      break; //250
    case 3:
      XCT_SetAutoVal(&DCFan2, (u16)E2Data.Variables.DownFanSpeed[3] * 10 rpm);
      break; //350
    case 4:
      XCT_SetAutoVal(&DCFan2, (u16)E2Data.Variables.DownFanSpeed[4] * 10 rpm);
      break; //450
    case 5:
      XCT_SetAutoVal(&DCFan2, (u16)E2Data.Variables.DownFanSpeed[5] * 10 rpm);
      break; //550
    case 6:
      XCT_SetAutoVal(&DCFan2, (u16)E2Data.Variables.DownFanSpeed[6] * 10 rpm);
      break; //650
    case 7:
      XCT_SetAutoVal(&DCFan2, (u16)E2Data.Variables.DownFanSpeed[7] * 10 rpm);
      break; //750
    case 8:
      XCT_SetAutoVal(&DCFan2, (u16)E2Data.Variables.DownFanSpeed[8] * 10 rpm);
      break; //850
    case 9:
      XCT_SetAutoVal(&DCFan2, (u16)E2Data.Variables.DownFanSpeed[9] * 10 rpm);
      break; //900
    default:
      break;
  }
}

u8 GetDCFan1Level(void)
{
  return DCFan1Level;
}

u8 GetDCFan2Level(void)
{
  return DCFan2Level;
}

void TDCFanInit(void)
{
  DCFan1_Init();
  DCFan2_Init();
}

//void INVCompCom_Uart_Config(void)
//{
//  R_UART2_Create();
//}

//void INVCompCom_Uart_StartRecv(void)
//{
//  COMP_DRIVER = 0;
//  R_UART2_Start();
//}

//void INVCompCom_Uart_StopRecv(void)
//{
//  COMP_DRIVER = 0;
//  R_UART2_Stop();
//}

//void INVCompCom_Uart_StartTrans(const u8 firstdata)
//{
//  R_UART2_Start();
//  COMP_DRIVER = 1;
//  TXD2 = firstdata;
//}


//void INVCompCom_Uart_SendData(u8 data)
//{
//  COMP_DRIVER = 1;
//  TXD2 = data;
//}


//void INVCompCom_Uart_DisableTxINT(void)
//{
//  R_UART2_Stop();
//}


//void INVCompCom_SetIC487TXState(const FunctionalState NewState)
//{
//  COMP_DRIVER = NewState;
//  R_UART2_Start();
//}

void INVCompCom_Reset(void)
{
  SetFastTmrVal(INVCompComPeriodTime, 2000 ms);
}

void INVCompCom_Run(void)
{
  SerDll1_Run(&INVCompCom);

  INVCompCom_TxTypeManager_Run();
  INVCompCom_FrameChk();
}

u16 INVComp_UnpackData(u8 *buffer, u8 size)
{
  u8 i = 0;
  u8 sum = 0;

  /* 数据包格式：
  byte 0: Head --- 0x5a
  byte 1: Head --- 0x5a
  byte 2: Source --- 0xd0
  byte 3: destney --- 0xff
  byte 4: ID1     --- For Testing
  byte 5: ID2     --- For Testing
  byte 6: Length  --- 31
  byte 7: Function Code
  byte 8: P0 ---  For Testing
  byte 9: P1 ---  Fan1 Speed
  byte 10: P2 --- Fan2 Speed
  byte 11: P3 --- INVComp Frequence Feedback
  byte 12: P4 --- INVComp Frequence Cmd
  byte 13: P5 --- For Testing
  byte 14: P6 --- INVComp Current INT Part
  byte 15: P7 --- INVComp Current Float Part
  byte 16: P8 --- INPUT DC-Volt Forward-8 value
  byte 17: P9 --- INPUT DC-Volt Behind-8 value
  byte 18: P10 --- AC Current INT Part
  byte 19: P11 --- AC Current Float Part
  byte 20: P12 --- AC Volt = value / 2
  byte 21: P13 --- Error1-INVComp
  byte 22: P14 --- Error2-INVComp
  byte 23: P15 --- Error3-INVComp
  byte 24: P16 --- INVComp State
  byte 25: P17 --- PFC temprature
  byte 26: P18 --- IPM temprature
  byte 27: P19 --- INVComp Ta
  byte 28: P20 --- INVComp RunSts
  byte 29: P21 --- Lmt/Down resume
  byte 30: P22 --- Procedure Code
  byte 31: P23 --- Param Index
  byte 32: P24 --- Param value
  byte 33: P25 --- Fan Error
  byte 34: P26 --- Reserved
  byte 35: BBC
  */

  if((size < 28) || (buffer[0] != 0x5A || buffer[1] != 0x5A)) return 0;
  //检查检验和是否正确 0
  sum = buffer[0];
  for (i = 1; i < (buffer[6] + 4); i++)
  {
    sum ^= buffer[i];
  }

  if (sum != buffer[buffer[6] + 4]) return 0;

  XCT_Update(&DCFan1, ((u16)buffer[8] << 8) + (u16)buffer[9]);
#if SoftTest
  //XCT_Update(&INVComp, 0);
#else
  XCT_Update(&INVComp, (u16) buffer[11] * 10); //压缩机实际运行频率 0
#endif
  XCT_Update(&DCFan2, ((u16)buffer[12] << 8) + (u16)buffer[13]);

  INVComp.DCCurrent = (u16)((u16)buffer[14] * 10) + buffer[15]; //0.1A单位 0

  INVComp.DCVoltage = (u16)((u16)buffer[16] << 8) + buffer[17];

  if (buffer[19] > 9) buffer[19] = 9;
  INVComp.ACCurrent = (u16)((u16)buffer[18] * 10) + (u16)buffer[19]; //0.1A单位 0

  INVComp.ACVoltage = (u16)buffer[20] * 2;

  INVComp.Error.Byte[0] = buffer[21];
  INVComp.Error.Byte[1] = buffer[22];
  INVComp.Error.Byte[2] = buffer[23];

  DCFan1.Error = buffer[22] & 0x02;
  DCFan2.Error = buffer[22] & 0x10;

  //DCFan1.Error |= buffer[24];
  //DCFan2.Error |= buffer[25];

  INVComp.Tempture =  (s16)(((s16)(buffer[26] - 100)) degree); //IPM模块温度 0

  TMR_SetVal(INVCompComTimerOut, 0);
  return 0xffff;
}


u16 INVComp_PackData(u8 *buffer)
{
  u8 i = 0;
  
  /* 数据包格式：
  byte 0: 固定为5AH
  byte 1: 固定为5AH
  byte 2: 源地址   0xFF
  byte 3: 目标地址 0xD0
  byte 4: ID1 221
  byte 5: ID2 1
  byte 6: 数据长度
  byte 7: 功能码 0xa0
  byte 8：P0--221
  byte 9：P1--设定压缩机频率
  byte 10：P2--驱动反馈运行频率
  byte 11：P3-bit1 预加热
  byte 12：P4--0
  byte 13：P5--0
  byte 14：P6--101
  byte 15：P7--0
  byte 16：P8--0
  byte 17：P9--0
  byte 18：P10--0
  byte 19：P11--预热占空比
  byte 20：P12--待用
  byte 21：P13--BBC校验和
  */
  
  buffer[0] = 0x5a;
  i = buffer[0];
  buffer[1] = 0x5a;
  i ^= buffer[1];
  buffer[2] = 0xff;
  i ^= buffer[2];
  buffer[3] = 0xd0;
  i ^= buffer[3];
  buffer[4] = 1;    //ID1
  i ^= buffer[4];
  buffer[5] = E2Data.Variables.InvCompID;   //ID2
  i ^= buffer[5];
  buffer[6] = 0xA + 2;  //P0~P7 + 4
  i ^= buffer[6];
  buffer[7] = 0xa0;
  i ^= buffer[7];

  if (OpMode == MD_COOL) buffer[8] = 1;
  else if (OpMode == MD_HEAT) buffer[8] = 2;
  else buffer[8] = 0;
  i ^= buffer[8];

  if ( SwType.SwTest && POWER_RY1 ) INVComp_SetCommVal(&INVComp,30 rps);
  buffer[9] = (u8)((u16)(INVComp_GetCommVal(&INVComp) + 5) / 10);   // 设定频率 0

  i ^= buffer[9];
  buffer[10] = (u8)(((MyTao + 5) / 10 + 30) * 2);
  i ^= buffer[10];
  buffer[11] = 0x80;
  i ^= buffer[11];

  if (OutdoorAttribute.FanType == DCFAN || SwType.SwTest)
  {
#if 0
    if ( SwType.SwTest == 0 )
    {
      buffer[12] = (u8)(DCFan1.Cmd >> 8); //(u8)(((u16)DCFan1.Cmd + 5) / 10);
      i ^= buffer[12];
      buffer[13] = (u8)(DCFan1.Cmd);
      i ^= buffer[13];
      buffer[14] = (u8)(DCFan2.Cmd >> 8);
      i ^= buffer[14];
      buffer[15] = (u8)(DCFan2.Cmd);
      i ^= buffer[15];
    }
    else if ( SwType.SwTest && POWER_RY1 )
    {
      buffer[12] = (u8)(500 >> 8); //(u8)(((u16)DCFan1.Cmd + 5) / 10);
      i ^= buffer[12];
      buffer[13] = (u8)(500);
      i ^= buffer[13];
      buffer[14] = (u8)(500 >> 8);
      i ^= buffer[14];
      buffer[15] = (u8)(500);
      i ^= buffer[15];
    }
#endif

    if ( SwType.SwTest && POWER_RY1 )
    {
      DCFan1.Cmd = (u16)500 rpm;
      DCFan2.Cmd = (u16)500 rpm;
    }

    buffer[12] = (u8)(DCFan1.Cmd >> 8); //(u8)(((u16)DCFan1.Cmd + 5) / 10);
    i ^= buffer[12];
    buffer[13] = (u8)(DCFan1.Cmd);
    i ^= buffer[13];
    buffer[14] = (u8)(DCFan2.Cmd >> 8);
    i ^= buffer[14];
    buffer[15] = (u8)(DCFan2.Cmd);
    i ^= buffer[15]; 
  }
  else
  {
    buffer[12] = 0;
    i ^= buffer[12];
    buffer[13] = 0;
    i ^= buffer[13];
    buffer[14] = 0;
    i ^= buffer[14];
    buffer[15] = 0;
    i ^= buffer[15];
  }

  buffer[16] = i;

  if ( DgCompDrv_Mask )  
  {
    INVComp.Current = INVComp_GetCommVal(&INVComp);
    DCFan1.Current = DCFan1.Cmd;
    DCFan2.Current = DCFan2.Cmd;
  }
  
  return 17;
}

static u8 INVCompCom_PackZJData(u8 *pBuf)
{
  u8 i;
  u16 data;
  u8 *buffer = pBuf;

  //if (E2Param.IndoorParamValue.COPTestEnable != 1)
  //INVComp.PFC_cmd = 1;
  i = 0;
  buffer[0] = 0x3C;
  //i += buffer[0];
  data = (u16)(INVComp_GetCommVal(&INVComp)) * 6;

  if (data > 0)
  {
    buffer[1] = (u8)((u16)data >> 8);
    i += buffer[1];
    buffer[2] = (u8)data;
    i += buffer[2];
  }
  else
  {
    buffer[1] = 0;
    buffer[2] = 0;
  }

  buffer[3] = 0;
  i += buffer[3];
  buffer[4] = 0;
  if (INVComp.PFC_cmd)
    buffer[4] &= 0x7E;
  else
    buffer[4] |= 0x80;
  i += buffer[4];

  if (OutdoorAttribute.FanType == DCFAN)
    buffer[5] = (u8)(((u16)DCFan1.Cmd + 5) / 10);
  else
    buffer[5] = 0;
  i += buffer[5];

  if (OutdoorAttribute.FanType == DCFAN)
    buffer[6] = (u8)(((u16)DCFan2.Cmd + 5) / 10);
  else
    buffer[6] = 0;
  i += buffer[6];

  buffer[7] = (i ^ 0xff) + 1;
#if SoftTest
  INVComp.ErrorRecord = 0;
#endif
  TMR_Start(INVCompComTimerOut);
  return 8;
}

static void INVCompCom_TxTypeManager_Run(void)
{
  static u8 state;

  if (INVCompCom.TranReq || RESET == INVCompCom.TranCmplt || RECVFRAMSTS_NONE != INVCompCom.RecvFramSts)
  {
    SetFastTmrVal(INVCompComPeriodTime, 1000 ms);
  }
  else if (0 == GetFastTmrVal(INVCompComPeriodTime))
  {
    INVCompCom.FrameSize = (u8)INVComp_PackData(TxBuffer1);
    INVCompCom.TranReq = SET;
  }
}

static u16 FrameChkHeadCRC(u8 *buffer, u8 size)
{
  return 0;
}

u8 INVCompCom_UnPackZJFanData(u8 *buffer, u8 size)
{
  u8 sum, i;

  if (size < 14) return 0;
  sum = 0;
  for (i = 1; i < 14; i++)
  {
    sum += buffer[i];
  }

  sum = (sum ^ 0xff) + 1;

  if (sum != buffer[14]) return 0;

  DCFan1.Current = buffer[1] * 10;
  DCFan2.Current = buffer[2] * 10;

  DCFan1.Error = buffer[3];
  DCFan2.Error = buffer[4];
  FanCnt = 30;
  return 1;
}

static void INVCompCom_FrameChk(void)
{
  u16 tmp16;
  u8 i;
  if(RECVFRAMSTS_CMPT != INVCompCom.RecvFramSts) return;
  INVCompCom.RecvFramSts = RECVFRAMSTS_NONE;

  tmp16 = FrameChkHeadCRC(RxBuffer1, INVCompCom.FrameSize);

  if(/*RESET == INCom2.IsFrameNG_1dot5 && */255 != tmp16)
  {
    u8 *pBuf = RxBuffer1 + tmp16;
    INVComp_UnpackData(pBuf, INVCompCom.FrameSize);

    for (i = 0; i < 30; i++)
    {
      pBuf[i] = 0;
    }
  }
}


u8 INVCompCom_PackZJFanData(u8 *pBuf)
{
  u8 i;
  u16 data;
  u8 *buffer = pBuf;
  static u8 state;

  /*
   Byte 0:   识别码 3DH
   Byte 1:   目标转速 (高字节)
   Byte 2:   目标转速 (低字节)——恒转速模式
   Byte 3:   参数区块编号
   Byte 4:   电机控制模式+外机控制(00)
   Byte 5:   风机控制指令 (00)
   Byte 6:   EEV控制信息低字节(00)
   Byte 7:   校验字节 (字节1+...字节6 取法)+ 1
  */

  i = 0;
  buffer[0] = 0x3D;

  if (OutdoorAttribute.FanType == DCFAN)
    buffer[1] = (u8)((u16)DCFan1.Cmd / 10);
  else
    buffer[1] = 0;

  i += buffer[1];

  if (OutdoorAttribute.FanType == DCFAN)
    buffer[2] = (u8)((u16)DCFan2.Cmd / 10);
  else
    buffer[2] = 0;

  i += buffer[2];

  buffer[3] = 0;
  i += buffer[3];

  buffer[4] = 0;
  i += buffer[3];

  buffer[5] = 0;
  i += buffer[5];

  buffer[6] = (i ^ 0xff) + 1;

  if (FanCnt > 0) FanCnt--;

  return 7;
}


u16 INVComp_UnPackZJData(u8 *buffer, u8 size)
{
  u8 i;
  u32 temp;
  u8 sum = 0;

  if((size < 20) || (buffer[0] != 0x4B))return 0;
  sum = 0;
  for (i = 1; i < 19; i++)
  {
    sum += buffer[i];
  }

  sum = (sum ^ 0xff) + 1;

  if (sum != buffer[19]) return 0;
#if SoftTest
  //INVComp.Current = 0;
#else
  INVComp.Current = (u16)((u16)((u16)buffer[1] * 256 + (u16)buffer[2] + 3) / 6);
#endif
  INVComp.RpsLimitorDownType = buffer[4];
  INVComp.ACVoltage = (u16)((u16)buffer[5] * 4);
  INVComp.ACCurrent = (u16)((u16)buffer[6] * 5);
  INVComp.DCVoltage = (u16)((u16)buffer[7] * 4);

  temp = (u32)buffer[8] * 5 * 707;
  temp = (temp + 500) / 1000;
  INVComp.DCCurrent = (u16)temp;
  //INVComp.DCCurrent = (u16)(buffer[8] * 5);
  INVComp.Tempture = (s16)((s16)buffer[9] * 10);
  //INVComp.ShellTemprature = (s16)(buffer[10] * 10);
  //INVComp.SinkTemprature = (s16)(buffer[11] * 10);
  //buffer[12]
  INVComp.PFC_State = (buffer[12] & 0x02) ? 1 : 0;
  //DCFan1.Error = (buffer[12] & 0x04) ? 1:0;
  //DCFan2.Error = (buffer[12] & 0x08) ? 1:0;
  //if (OutdoorAttribute.FanType == DCFAN) 
  if ( OutdoorAttribute.FanType == DCFAN || SwType.SwTest )
  {
    XCT_Update(&DCFan1, (u16) buffer[16] * 10);
    XCT_Update(&DCFan2, (u16) buffer[18] * 10);
  }
  //INVComp.Power = (u16)(((u16)buffer[12] << 4) + (u16)buffer[13]) * 10;

  //buffer[16]

  INVComp.Error.Byte[0] = 0;
  INVComp.Error.Byte[1] = 0;
  INVComp.Error.Byte[2] = 0;

#if SoftTest
  INVComp.ErrorRecord = 0;
#else
  INVComp.ErrorRecord = buffer[3];
#endif

  switch (buffer[3])
  {
    case 0:
      break;
    case 1:
      INVComp.Error.Flag.AcVoltageErr = 1;
      break;
    case 2:
      INVComp.Error.Flag.AcVoltageErr = 1;
      break;
    case 3:
      INVComp.Error.Flag.IpmCurrentErr = 1;
      break;
    case 4:
      INVComp.Error.Flag.IpmLoseStepErr = 1;
      break;
    case 5:
    case 6:
      INVComp.Error.Flag.IpmxxErr = 1;
      break;
    case 7:
    case 8:
      INVComp.Error.Flag.IpmErr = 1;
      break;
    case 12:
      INVComp.Error.Flag.IpmCurrentErr = 1;
      break;
    case 14:
      INVComp.Error.Flag.AcVoltageErr = 1;
      break;
    case 15:
      INVComp.Error.Flag.IpmCurrentCheckErr = 1;
      break;
    case 18:
      INVComp.Error.Flag.IpmTempAdcErr = 1;
      break;
    case 20:
      INVComp.Error.Flag.IpmTempAdcErr = 1;
      break;
    case 21:
      INVComp.Error.Flag.IpmCurrentErr = 1;
      break;
    case 22:
      INVComp.Error.Flag.ComErr = 1;
      break;
    case 23:
      INVComp.Error.Flag.IpmErr = 1;
      break;
    case 24:
      DCFan1.Error = 1;
      break;
    case 26:
      INVComp.Error.Flag.IpmTempHighErr = 1;
      break;
    case 27:
      INVComp.Error.Flag.CT1_Err = 1;
      break;
    default:
      INVComp.Error.Flag.IpmErr = 1;
      break;
  }
  TMR_SetVal(INVCompComTimerOut, 0);
  return 20;
}

static void INVCompCom_SetWaitTime(const u16 XXms)
{
  SetFastTmrVal(INVCompComTimer, XXms);
}

static u16 INVCompCom_GetWaitTime(void)
{
  return GetFastTmrVal(INVCompComTimer);
}

static u16 TINVComp_Driver(TINVComp *pComp)
{
  static u8  ms250 = 124;

  if(ms250)ms250--;
  else
  {
    CreateINVSpeedStep();
    ms250 = 125 - 1;
  }

  return HoldPortWord;
}

void TINVComp_Init(TINVComp *p)
{
  TINVComp *tInvComp = p;
  //INVComp_Init();
  if (TMR_NULL == INVCompComTimerOut)
    INVCompComTimerOut = TMR_Get(TMR_1SEC, TMR_DIR_INC, TMR_STATE_RUNNING, 0);

  tInvComp->MaxRPS = 90 rps;
  tInvComp->MinRPS = 20 rps;
  //
  tInvComp->Error.Byte[0] = 0;
  tInvComp->Error.Byte[1] = 0;
  tInvComp->Error.Byte[2] = 0;
  //
  tInvComp->ACVoltage = 220;
  tInvComp->DCVoltage = 300;
  tInvComp->PFC_cmd = 0;
  tInvComp->UpSpeed = 3;
  tInvComp->DownSpeed = 3;
  tInvComp->PFC_cmd = 1;
  tInvComp->Tempture = 60 * 10;
}


//获取压机升频调频等级0
InvSPEED GetCompIncSpeed(void)
{
  if (INCAcce == INV_DEFROST)
  {
    return INV_DEFROST;
  }
  else if (INCAcce == 20)
  {
    return INV_FAST;
  }
  else if (INCAcce == 10)
  {
    return INV_MID_FAST;
  }
  else if (INCAcce == 8)
  {
    return INV_NORMAL;
  }
  else
  {
    return INV_INIT;
  }
}


//获取压机降频调频等级0
InvSPEED GetCompDecSpeed(void)
{
  if (DECAcce == 120)
  {
    return INV_FAST;
  }
  else if (DECAcce == 40)
  {
    return INV_NORMAL;
  }
  else if (DECAcce == 8)
  {
    return INV_MIDDLE;
  }
  else
  {
    return INV_INIT;
  }
}

void SetCompIncSpeed(InvSPEED speed)
{
  if (speed == INV_FAST)
  {
    INCAcce = 20;      //快速升频 1HZ/s
  }
  else if (speed == INV_MID_FAST)
  {
    INCAcce = 10;
  }
  else if (speed == INV_NORMAL)
  {
    INCAcce = 16;      //慢速升频 1HZ/10s
  }
  else if (speed == INV_DEFROST)
  {
    INCAcce = 160;      //慢速升频 4HZ/s
  }
  else
  {
    INCAcce = 10;     //初始0
  }
}

void SetCompDecSpeed(InvSPEED speed)
{
  if (speed == INV_HIGH)
  {
    DECAcce = 200;    //快速降频 5Hz/s
  }
  else if (speed == INV_DEFROST)
  {
    DECAcce = 160;  //快速降频 4Hz/s
  }
  else if (speed == INV_FAST)
  {
    DECAcce = 120;    //快速降频 2Hz/s
  }
  else if (speed == INV_MIDDLE)
  {
    DECAcce = 40;    //中速降频 1Hz/s
  }
  else if (speed == INV_NORMAL)
  {
    DECAcce = 16;    //慢速降频 1Hz/10s
  }
  else
  {
    DECAcce = 20;   //初始0
  }
}

u8 IsInvCompHoldOrFallProtect(void)
{
  return 0;
}

static void CreateINVSpeedStep(void)
{
  static u8 tmr = 3, Start_tmr = 10;
  static u8 ZeroRPS_tmr = 0;
  static u8 DEC;
  static struct
  {
    u8 Counter: 7;
    u8 IsZero: 1;
  } ZeroFlag = {0, 0};
  static u16 BLC = 0;
  u16 v;
  u16 max;
  u16 min;

  //if (OutdoorAttribute.FanType == AC_FAN)
  //  ACFanDriver();

  //1sec计时 0
  if(tmr != 0)tmr--;
  else
  {
    tmr = 3;
    //
    //SetRPSAccelerate();
    if (INVComp.Cmd_PC == NoManualWord) 
      INVComp.Cmd = INVComp.Cmd_Auto;
    else 
      INVComp.Cmd = INVComp.Cmd_PC;
    
    //是否允许 0
    v = XCT_GetCMD(&INVComp);  //INVSpeed_cap;

    //有效目标值 < 最小值? 0
    if(v < 30 rps)   //防止发送小于20rps的转速 0
    {
      if(XCT_IsManual(&INVComp))   //手动控制? 0
      {
        if(v) v = INVComp.MinRPS;
      }
      else
      {
        if(v) v = 30 rps;
      }
    }
    else
    {
    }

    //调整指令转速,目标转速和实际转速的相对位置,使目标转速始终在指令转速和实际转速中间  0
    if(XCT_GetCurVal(&INVComp) >= INVComp.MinRPS)
      // 压机目标频率 < 当前频率 && 压机目标频率 < 指令频率 0
      // 压机目标频率 > 当前频率 && 压机目标频率 > 指令频率 0
      if((INVComp_GetCommVal(&INVComp) < XCT_GetCurVal(&INVComp) && INVComp_GetCommVal(&INVComp) < v) ||
          (INVComp_GetCommVal(&INVComp) > XCT_GetCurVal(&INVComp) && INVComp_GetCommVal(&INVComp) > v))
        INVComp_SetCommVal(&INVComp, XCT_GetCurVal(&INVComp));  //？？是否是 INVComp_SetCommVal(&INVComp, INVComp_GetCommVal(&INVComp));

    //一旦XCT_GetCurVal(&INVComp)=0,将至少维持1min
    if(XCT_GetCurVal(&INVComp) == 0)
    {
      if(Start_tmr)Start_tmr--;
      else if(ZeroRPS_tmr && XCT_IsAuto(&INVComp))
      {
        ZeroRPS_tmr--;
        INVComp_SetCommVal(&INVComp, 0);
        return;
      }
    }
    else
    {
      ZeroRPS_tmr = 30;
      Start_tmr = 10;    //启动时防止波动 0
    }

    if(INVComp_GetCommVal(&INVComp) < v)   //升频计算 0
    {
      if(DEC)BLC = 0;
      DEC = 0;

      if(XCT_GetCurVal(&INVComp) == 0)
      {
        //从0转速开始启动,直接发50rps
        if(v < INVHoldFreq)INVComp_SetCommVal(&INVComp, v);
        else INVComp_SetCommVal(&INVComp, INVHoldFreq);
        BLC = 0;
      }
      else
      {
        //按照指令速度调整目标转速 4S升1HZ？？0
        BLC += INCAcce;
        INVComp_IncCommVal(&INVComp, (s16)((s16)(BLC) / 4));
        BLC -= (BLC / 4 * 4);
        if(INVComp_GetCommVal(&INVComp) > v)
        {
          INVComp_SetCommVal(&INVComp, v);
          BLC = 0;
        }
      }

      ZeroFlag.IsZero = 0;
      ZeroFlag.Counter = 0;
    }
    else       //降频计算 0
    {
      if(DEC == 0)BLC = 0;
      DEC = 1;

      if(v == 0)
      {
        //变频压机停机 0
        //是否是首次遇到指令频率为0,若是的话,设定降到48rps的最大等待时间 0
        if(ZeroFlag.IsZero == 0 && INVComp_GetCommVal(&INVComp))
        {
          ZeroFlag.IsZero = 1;
          if(XCT_GetCurVal(&INVComp) > 48 rps)
            ZeroFlag.Counter = (XCT_GetCurVal(&INVComp) - 48 rps) / 5 + 1;  // 关机降频按照1.0rps/sec计时 0
          else ZeroFlag.Counter = 0;
        }
        else if(ZeroFlag.Counter)ZeroFlag.Counter--;

        if(XCT_GetCurVal(&INVComp) > 48 rps && ZeroFlag.Counter)
        {
          //没有达到20rps,而且在等待时间内,按照-3rps/sec降频 0
          if(INVComp_GetCommVal(&INVComp) > (48 + 3) rps)INVComp_IncCommVal(&INVComp, -3 rps);
          else INVComp_SetCommVal(&INVComp, 48 rps);                 // 关机降频8rps/sec
          BLC = 0;
        }
        else
        {
          //实际频率降到48rps后,直接将目标频率写成0
          INVComp_SetCommVal(&INVComp, 0);
          BLC = 0;
          ZeroFlag.IsZero = 0;
          ZeroFlag.Counter = 0;
        }
      }
      else
      {
        //正常的降频操作 0
        BLC += DECAcce;
        INVComp_IncCommVal(&INVComp, (s16)((s16)(0 - BLC) / 4));
        BLC -= (BLC / 4 * 4);
        if (INVComp_GetCommVal(&INVComp) < (s16)v)
        {
          INVComp_SetCommVal(&INVComp, v);
          BLC = 0;
        }

        ZeroFlag.IsZero = 0;
        ZeroFlag.Counter = 0;
      }
    }

    //考虑限频保护,以及高压过高时的最低运转频率 0
    if(INVComp_GetCommVal(&INVComp) > RPSLimit && v != 0)INVComp_SetCommVal(&INVComp, RPSLimit);

    //处理跳频点 0
    //升频时,跳到上界,降频时,跳到下界 0
    //限频时跳到下界 0
    {
#if 1
      u16 idx, maxRps = 0;

      maxRps = 0;
      for (idx = 0; idx < 4; idx++)
      {
        if ( E2Data.Variables.CompJumpRpsMin[idx] != 255
             && E2Data.Variables.CompJumpRpsMax[idx] != 255
             && (u16)((u16)E2Data.Variables.CompJumpRpsMax[idx] rps) < INVComp.MaxRPS)
        {
          maxRps++;
        }
      }

      v = INVComp_GetCommVal(&INVComp);

      for(idx = 0; idx < maxRps; ++idx)
      {
        max = (u16)((u16)E2Data.Variables.CompJumpRpsMax[idx] rps);
        min = (u16)((u16)E2Data.Variables.CompJumpRpsMin[idx] rps);

        if (   v < max
               && v > min)
        {
          if (  INVComp.Cmd > min
                &&  INVComp.Cmd < max)
          {
            if (((u16)E2Data.Variables.CompJumpRpsMax[idx] rps - INVComp.Cmd) >= (INVComp.Cmd - (u16)((u16)E2Data.Variables.CompJumpRpsMin[idx] rps)))
            {
              v = (u16)((u16)E2Data.Variables.CompJumpRpsMin[idx] rps);
            }
            else
            {
              v = (u16)((u16)E2Data.Variables.CompJumpRpsMax[idx] rps);
            }

            if((v > INVComp.MaxRPS) && v) v = (u16)((u16)E2Data.Variables.CompJumpRpsMin[idx] rps);
          }

          INVComp_SetCommVal(&INVComp, v);
          break;
        }

        //如果遇到压缩机降频或者限频刚好落在跳频点范围,则立马降频到可以到跳频点之外 0
        if (   INVComp.Current > ((u16)E2Data.Variables.CompJumpRpsMax[idx] rps)
               && INVComp.Current < ((u16)E2Data.Variables.CompJumpRpsMin[idx] rps)
               && IsInvCompHoldOrFallProtect())
        {
          v = (u16)E2Data.Variables.CompJumpRpsMin[idx] rps;
          INVComp_SetCommVal(&INVComp, v);
          break;
        }
      }
#endif
    }
  }
}

DefineError(FanComErr, "55-0",
            ERR_Owner_System,
            ERR_Valid_Always,
            ERR_TimerClear,
            LockCount(0), LockTime(0),
            CheckPointCount(1))
{
  30
}
EndErrorDefine

CheckErrorFor(FanComErr)
if(FanCnt == 0)
#if SoftTest
  return CheckPointNone;
else
  return CheckPointNone;
#else
{
  if (FanComErr.pRunTime->Activated)
  {
    if (INVComp.Current == 0)
    {
      XCT_Update(&DCFan1, 0);
      XCT_Update(&DCFan2, 0);
    }
  }
  return CheckPointNone;
}
else
{
  return CheckPointNone;
}
#endif
EndCheckError

/*
DefineError(Fan1SpeedError, "63-0",
  ERR_Owner_System,
  ERR_Valid_Always,
  ERR_TimerClear,
  LockCount(3), LockTime(60),
  CheckPointCount(1)){ 3 }
EndErrorDefine

CheckErrorFor(Fan1SpeedError)
  if(DCFan1.Error)
#if SoftTest
    return CheckPointNone;
#else
    return CheckPoint(1);
#endif
  else
    return CheckPointNone;
EndCheckError


DefineError(Fan2SpeedError, "33-0",
  ERR_Owner_System,
  ERR_Valid_Always,
  ERR_TimerClear,
  LockCount(3), LockTime(60),
  CheckPointCount(1)){ 3 }
EndErrorDefine

CheckErrorFor(Fan2SpeedError)
  if(DCFan2.Error != 0)
#if SoftTest
    return CheckPointNone;
#else
    return CheckPointNone;
#endif
  else
    return CheckPointNone;
EndCheckError
*/

u16 Fan1ErrorCount, Fan1ErrorState;
u16 Fan2ErrorCount, Fan2ErrorState;

DefineError(Fan1SpeedError, "63-0",
            ERR_Owner_System,
            ERR_Valid_Always,
            ERR_TimerClear,
            LockCount(0), LockTime(0),
            CheckPointCount(1))
{
  1
}
EndErrorDefine

CheckErrorFor(Fan1SpeedError)

#if SoftTest
return CheckPointNone;
#endif
if(SoftTest_FanData)
  return CheckPointNone;

if(XCT_GetCMD(&DCFan1) >= 300 && XCT_GetCMD(&DCFan1) <= 900)
{
  if(XCT_GetCurVal(&DCFan1) < 300 || XCT_GetCurVal(&DCFan1) > 1000)
  {
    Fan1ErrorCount++;
    if(Fan1ErrorCount >= 20 * 5)
      Fan1ErrorCount = 100;
  }
  else
    Fan1ErrorCount = 0;
}
else
  Fan1ErrorCount = 0;

if(Fan1ErrorCount == 100 || (DCFan1.Error != 0))
{
  Fan1ErrorState = 3 * 60 * 5;
}
else
{
  if(Fan1ErrorState)
    Fan1ErrorState--;
}

if(Fan1ErrorState)
  return CheckPoint(1);
else if(DCFan1.Error)
  return CheckPoint(1);
else
  return CheckPointNone;


EndCheckError


DefineError(Fan2SpeedError, "33-0",
            ERR_Owner_System,
            ERR_Valid_Always,
            ERR_TimerClear,
            LockCount(0), LockTime(0),
            CheckPointCount(1))
{
  1
}
EndErrorDefine

CheckErrorFor(Fan2SpeedError)

#if SoftTest
return CheckPointNone;
#endif
if(SoftTest_FanData)
  return CheckPointNone;

if(XCT_GetCMD(&DCFan2) >= 300 && XCT_GetCMD(&DCFan2) <= 900)
{
  if(XCT_GetCurVal(&DCFan2) < 300 || XCT_GetCurVal(&DCFan2) > 1000)
  {
    Fan2ErrorCount++;
    if(Fan2ErrorCount >= 20 * 5)
      Fan2ErrorCount = 100;
  }
  else
    Fan2ErrorCount = 0;
}
else
  Fan2ErrorCount = 0;

if(Fan2ErrorCount == 100 || (DCFan2.Error != 0))
{
  Fan2ErrorState = 3 * 60 * 5;
}
else
{
  if(Fan2ErrorState)
    Fan2ErrorState--;
}

if(Fan2ErrorState)
  return CheckPoint(1);
else if(DCFan1.Error)
  return CheckPoint(1);
else
  return CheckPointNone;
EndCheckError

DefineError(INVCompComErr, "5C-0",
            ERR_Owner_System,
            ERR_Valid_Always,
            ERR_TimerClear,
            LockCount(0), LockTime(0),
            CheckPointCount(1))
{
  30
}
EndErrorDefine

CheckErrorFor(INVCompComErr)
#if Macro_MaskCompDrvCom
  return  CheckPointNone; 
#endif

if ( DgCompDrv_Mask ) return CheckPointNone; 

if(SoftTest_INVData)
  return CheckPointNone;
if((TMR_GetVal(INVCompComTimerOut) >= 30 || INVComp.Error.Flag.ComErr))
#if SoftTest
  return CheckPointNone;
else
  return CheckPointNone;
#else
{
  if (INVCompComErr.pRunTime->Activated)
  {
    XCT_Update(&INVComp, 0 rps);
  }
  return CheckPoint(1);
}
else if (TMR_GetVal(INVCompComTimerOut) >= 10)
{
  INVCompComNotOK = 1;
  return CheckPointNone;
}
else
{
  INVCompComNotOK = 0;
  return CheckPointNone;
}
#endif
EndCheckError


