#include "r_cg_macrodriver.h"
#include "LineCommDriver.h"
#include "crc16.h"
#include "indoorProxy.h"
#include "BitIO.h"
#include "Dio.h"
#include "Sensors.h"
#include "EeValue1.h"
#include "IndoorErrorManager.h"
#include "OutdoorProxy.h"
#include "RunStsMk.h"
#include "MDMAKE.H"
#include "LineCommDriver.h"
#include <string.h>
#include "RunStsMk.h"
#include "PmvDriver.h"
#include "MacroDefine.h"
#include "ErrorManager.h"
#include "r_cg_serial.h"
#include "PCCom.h"
#include "Portdefine.h"
#include "WaterSterilized.h"
#include "WinterDefrostCheck.h"
#include "PCBTest.h"
#include "NumProcess.h"
#include "OtherLoadControl.h"
#include  "User_SysLock_Lg.h"
#include "FuzzyProtect.h"
#include "PCCom.h"
#include "Modbus_Rtu.h"
#include "RS_Normal.h"
#include "RS_CoolDefrost.h"

//---UART动态配置---

typedef enum
{
  MS_BROADCAST_IDU_A0 = 0xA0, // Bro IDU Cmd
  MS_SLV_ECHO_57      = 0x57, // ASK Idu Info
  MS_SLV_ECHO_55      = 0x55,
  MS_SLV_ECHO_B2      = 0xB2, // PARAM Cmd
  MS_SLV_ECHO_B3      = 0xB3, // EE
  MS_SLV_ECHO_B9      = 0xB9,
  MS_SLV_ESET_B6      = 0xB6, // EE Set
  MS_SLV_ECHO_B8      = 0xB8, // EE Load
  IDU_CMD_C2          = 0xC2, // Indoor Force Cmd
  IDU_ECHO_04H        = 0x04, // Indoor Param
  IDU_ECHO_02H        = 0x02, // Indoor Info
  IDU_ECHO_03H        = 0x03, // Indoor EE
  PCBA_CHECK_66H      = 0x66
} LineCmd_E;

#define TIMEOUT  200u
#define TIMEREV  10u
#define TIMEWAIT 15u

//#define PARAM_LENGTH  127 
//#define PARAM_LENGTH  137  
#define PARAM_LENGTH    150   

static u8 rcvBuf[RCV_LENGTH1];
static u8 sndBuf[RCV_LENGTH1];

static u16 HuiDaInitBuf[17];                        /* 晖达初始化数据去,共16个-------地址000开始 */
static u16 HuiDaInitParamAreaBuf[PARAM_LENGTH * 2]; /* 晖达参数最大最小值,共120个----地址100开始 */
static u16 HuiDaCtrlBuf[15];                        /* 晖达控制命令区,共14个---------地址600开始 */
static u16 HuiDaReadOnlyParam[40];                  /* 晖达只读参数区-----------------地址400开始 */
u16 HuiDaWriteableParam[PARAM_LENGTH];              /* 晖达可写参数区-----------------地址800开始 */
u8 CheckLockData = 0;

u8 SaveE2DataFlg = 0;
u8 SaveE2ParamFlg = 0;
u8 DisableCmdUpdata = 0;

u8 OutdoorParam[PARAM_LENGTH + 1];

static u8 NeedResponse;
static u8 NeedResponseParam;
static u8 NeedResponseReadOnlyParam;

TLineComm LineComm;

SETPARATYPE SetPara;

u8 CheckData(u8 *data, u8 length);

static void LineCommInit(void);
void LineCommReg(void);

static u8 PackIU_ECHO2_02H_1(u8 *pBuf, u8 ID_id);
static u8 PackIU_ECHO2_02H_2(u8 *pBuf, u8 ID_id);
static u8 PackIU_ECHO02_04H(u8 *pBuf, const u8 ID_id);
static u8 PackIU_ECHO02_03H(u8 *pBuf, const u8 ID_id);
static u8 PackIU_ECHOB6_03H(u8 *pBuf, const u8 ID_id);
static void UnPack_IDU_Cmd_A0(u8 *pBuf);
static void UnPack_EE_Set_B6H(u8 *pBuf);
static u8 PackIU_ECHOD6_03H(u8 *pBuf, const u8 ID_id);

static void UpdataOutdoorParam(void);

u8 Hex2AsciiHigh(u8 i)
{
  char ret = 0;

  switch (i)
  {
    case 0:
      ret = (u8)'0';
      break;
    case 1:
      ret = (u8)'1';
      break;
    case 2:
      ret = (u8)'H';
      break;
    case 3:
      ret = (u8)'J';
      break;
    case 4:
      ret = (u8)'P';
      break;
    case 5:
      ret = (u8)'L';
      break;
    case 6:
      ret = (u8)'Y';
      break;
    case 7:
      ret = (u8)'7';
      break;
    case 8:
      ret = (u8)'8';
      break;
    case 9:
      ret = (u8)'9';
      break;
    case 0xa:
      ret = (u8)'A';
      break;
    case 0xb:
      ret = (u8)'b';
      break;
    case 0xc:
      ret = (u8)'C';
      break;
    case 0xd:
      ret = (u8)'d';
      break;
    case 0xe:
      ret = (u8)'E';
      break;
    case 0xf:
      ret = (u8)'F';
      break;
    default:
      ret = 0;
  }

  return ret;
}


u8 Hex2AsciiLow(u8 i)
{
  u8 ret = 0;

  switch (i)
  {
    case 0:
      ret = (u8)'0';
      break;
    case 1:
      ret = (u8)'1';
      break;
    case 2:
      ret = (u8)'2';
      break;
    case 3:
      ret = (u8)'3';
      break;
    case 4:
      ret = (u8)'4';
      break;
    case 5:
      ret = (u8)'5';
      break;
    case 6:
      ret = (u8)'6';
      break;
    case 7:
      ret = (u8)'7';
      break;
    case 8:
      ret = (u8)'8';
      break;
    case 9:
      ret = (u8)'9';
      break;
    case 0xa:
      ret = (u8)'A';
      break;
    case 0xb:
      ret = (u8)'b';
      break;
    case 0xc:
      ret = (u8)'C';
      break;
    case 0xd:
      ret = (u8)'d';
      break;
    case 0xe:
      ret = (u8)'E';
      break;
    case 0xf:
      ret = (u8)'F';
      break;
    default:
      ret = 0;
  }

  return ret;
}


void HuiDaParamInit(void)
{
  static u8 FoirstPower = 0;

  HuiDaWriteableParam[0] = E2Param.IndoorParamValue.HeatTeoStartTemprDiff;
  HuiDaWriteableParam[1] = E2Param.IndoorParamValue.HeatTeiStartTemprDiff;
  HuiDaWriteableParam[2] = E2Param.IndoorParamValue.CoolTeiStartTemprDiff;
  HuiDaWriteableParam[3] = E2Param.IndoorParamValue.HeatWaterStartTemprDiff;
  HuiDaWriteableParam[4] = E2Param.IndoorParamValue.CoolHeatStopTemprDiff;
  HuiDaWriteableParam[5] = E2Param.IndoorParamValue.HeatWaterStopTemprDiff;
  HuiDaWriteableParam[6] = E2Param.IndoorParamValue.ShutOffMode;
  HuiDaWriteableParam[7] = E2Param.IndoorParamValue.HeatShutOffTempr;
  HuiDaWriteableParam[8] = E2Param.IndoorParamValue.WaterFlowCheckDelayMin;
  HuiDaWriteableParam[9] = E2Param.IndoorParamValue.FpSwEnable;
  HuiDaWriteableParam[10] = E2Param.IndoorParamValue.HeaterEnable;
  HuiDaWriteableParam[11] = E2Param.IndoorParamValue.HeatStartTempr;
  HuiDaWriteableParam[12] = E2Param.IndoorParamValue.WaterHeaterEnable;
  HuiDaWriteableParam[13] = E2Param.IndoorParamValue.WaterSterilizedTempr;
  HuiDaWriteableParam[14] = E2Param.IndoorParamValue.WaterSterilizedPeriod;
  HuiDaWriteableParam[15] = E2Param.IndoorParamValue.WaterSterilizedKeepMin;
  HuiDaWriteableParam[16] = E2Param.IndoorParamValue.RunMode;
  HuiDaWriteableParam[17] = E2Param.IndoorParamValue.HeatInOutWaterSelect;
  HuiDaWriteableParam[18] = E2Data.Variables.HeatDefrostMode;
  HuiDaWriteableParam[19] = E2Data.Variables.InvCompID;
  //HuiDaWriteableParam[20] = 0;
  HuiDaWriteableParam[21] = E2Param.IndoorParamValue.IsAutoRestart;
  HuiDaWriteableParam[22] = 0;
  //HuiDaWriteableParam[23] = 0;
  //HuiDaWriteableParam[24] = 0;

  HuiDaWriteableParam[23] = E2Data.Variables.UsePressureHigh;
  HuiDaWriteableParam[24] = E2Data.Variables.UsePressureLow;
  if(FoirstPower == 0)
  {
    FoirstPower = 1;
    if((E2Data.Variables.password1 > 0 && E2Data.Variables.password1 < 255) &&
        (E2Data.Variables.password2 > 0 && E2Data.Variables.password2 < 255))
    {
      HuiDaWriteableParam[25] = 0;
      HuiDaWriteableParam[26] = 0;
    }
    else if(E2Data.Variables.password1 > 0 && E2Data.Variables.password1 < 255)
    {
      HuiDaWriteableParam[25] = E2Data.Variables.password1;
      HuiDaWriteableParam[26] = 255;
    }
    else  if(E2Data.Variables.password2 > 0 && E2Data.Variables.password2 < 255)
    {
      HuiDaWriteableParam[25] = 255;
      HuiDaWriteableParam[26] = E2Data.Variables.password2;
    }
    else
    {
      HuiDaWriteableParam[25] = 255;
      HuiDaWriteableParam[26] = 255;
    }
  }

  HuiDaWriteableParam[27] = E2Data.Variables.LockDay;
  HuiDaWriteableParam[28] = (u16)E2Data.Variables.Use_PreHeatTime;
  HuiDaWriteableParam[29] = E2Data.Variables.Use_PreHeatFun;
  HuiDaWriteableParam[30] = E2Param.IndoorParamValue.ModeTypeSelect;
  HuiDaWriteableParam[31] = E2Param.IndoorParamValue.PumpStopType;
  HuiDaWriteableParam[32] = E2Param.IndoorParamValue.COPTestIdx;
  HuiDaWriteableParam[33] = E2Param.IndoorParamValue.CompOverloadCheckEn;
  HuiDaWriteableParam[34] = E2Param.IndoorParamValue.IsEvi;
  HuiDaWriteableParam[35] = E2Param.IndoorParamValue.CoolTwoi_DiffHigh;
  HuiDaWriteableParam[36] = E2Param.IndoorParamValue.HeatTwoi_DiffHigh;
  HuiDaWriteableParam[37] = E2Data.Variables.CoolMaxRps;
  HuiDaWriteableParam[38] = E2Data.Variables.HeatMaxRps;
  HuiDaWriteableParam[39] = E2Data.Variables.CompJumpRpsMax[0];
  HuiDaWriteableParam[40] = E2Data.Variables.CompJumpRpsMin[0];
  HuiDaWriteableParam[41] = E2Data.Variables.CompJumpRpsMax[1];
  HuiDaWriteableParam[42] = E2Data.Variables.CompJumpRpsMin[1];
  HuiDaWriteableParam[43] = E2Data.Variables.WaterOutCorrect;
  //HuiDaWriteableParam[44] = E2Data.Variables.WaterInCorrect;
  HuiDaWriteableParam[44] = E2Data.Variables.TindoorCorrect;
  HuiDaWriteableParam[45] = E2Data.Variables.CoolEEVKdCrct[0];
  HuiDaWriteableParam[46] = E2Data.Variables.CoolEEVKdCrct[1];
  HuiDaWriteableParam[47] = E2Data.Variables.CoolEEVKdCrct[2];
  HuiDaWriteableParam[48] = E2Data.Variables.CoolEEVKdCrct[3];
  HuiDaWriteableParam[49] = E2Data.Variables.HeatShsHeatingForPs[0];
  HuiDaWriteableParam[50] = E2Data.Variables.HeatShsHeatingForPs[1];
  HuiDaWriteableParam[51] = E2Data.Variables.HeatShsHeatingForPs[2];
  HuiDaWriteableParam[52] = E2Data.Variables.HeatShsHeatingForTdef[0];
  HuiDaWriteableParam[53] = E2Data.Variables.HeatShsHeatingForTdef[1];
  HuiDaWriteableParam[54] = E2Data.Variables.HeatShsHeatingForTdef[2];
  HuiDaWriteableParam[55] = E2Data.Variables.HeatOdrPmvMin;
  HuiDaWriteableParam[56] = E2Data.Variables.HeatOdrPmvMax;
  HuiDaWriteableParam[57] = E2Data.Variables.HeatMinPls;
  HuiDaWriteableParam[58] = E2Data.Variables.HeatEEVMinPls[0];
  HuiDaWriteableParam[59] = E2Data.Variables.HeatEEVMinPls[1];
  HuiDaWriteableParam[60] = E2Data.Variables.HeatEEVMinPls[2];
  HuiDaWriteableParam[61] = E2Data.Variables.HeatEEVMinPls[3];
  HuiDaWriteableParam[62] = E2Data.Variables.HeatSeevStardPls;
  HuiDaWriteableParam[63] = E2Data.Variables.HeatSeevStartTd;
  HuiDaWriteableParam[64] = E2Data.Variables.HeatSeevStopTd;
  HuiDaWriteableParam[65] = E2Data.Variables.HeatSeevTdTarget;
  HuiDaWriteableParam[66] = E2Data.Variables.HeatSeevMaxPls1;
  HuiDaWriteableParam[67] = E2Data.Variables.HeatSeevMaxPls2;
  HuiDaWriteableParam[68] = E2Data.Variables.HeatSeevMaxPls3;
  HuiDaWriteableParam[69] = E2Data.Variables.HeatSeevTdMin;
  
  HuiDaWriteableParam[70] = E2Data.Variables.HeatDefrostCdt0SumaryMin; 
  HuiDaWriteableParam[71] = E2Data.Variables.HeatDefrostCdt1SumaryMin; 
  HuiDaWriteableParam[72] = E2Data.Variables.HeatDefrostCdt2SumaryMin; 
  HuiDaWriteableParam[73] = E2Data.Variables.HeatDefrostRps; 
  HuiDaWriteableParam[74] = E2Data.Variables.HeatDefrostEevPls; 
  HuiDaWriteableParam[75] = E2Data.Variables.HeatDefrostQutTdef[0]; 
  HuiDaWriteableParam[76] = E2Data.Variables.HeatDefrostQutTdef[1]; 
  HuiDaWriteableParam[77] = E2Data.Variables.HeatDefrostEnterTdef; 
  
  HuiDaWriteableParam[78] = E2Param.IndoorParamValue.PumpStopMini;
  HuiDaWriteableParam[79] = 0;//E2Param.IndoorParamValue.OpenSeevTao;

  HuiDaWriteableParam[80] = E2Data.Variables.UpFanSpeed[6];
  HuiDaWriteableParam[81] = E2Data.Variables.DownFanSpeed[6];
  HuiDaWriteableParam[82] = E2Data.Variables.CoolCopSEEV[0];

  HuiDaWriteableParam[83] = E2Data.Variables.CoolCopRps[1];
  HuiDaWriteableParam[84] = E2Data.Variables.CoolCopEEV[1];
  HuiDaWriteableParam[85] = E2Data.Variables.CoolCopSEEV[1];

  HuiDaWriteableParam[86] = E2Data.Variables.CoolCopRps[2];
  HuiDaWriteableParam[87] = E2Data.Variables.CoolCopEEV[2];
  HuiDaWriteableParam[88] = E2Data.Variables.CoolCopSEEV[2];

  HuiDaWriteableParam[89] = E2Data.Variables.CoolCopRps[3];
  HuiDaWriteableParam[90] = E2Data.Variables.CoolCopEEV[3];
  HuiDaWriteableParam[91] = E2Data.Variables.CoolCopSEEV[3];

  HuiDaWriteableParam[92] = E2Data.Variables.HeatCopRps[0];
  HuiDaWriteableParam[93] = E2Data.Variables.HeatCopEEV[0];
  HuiDaWriteableParam[94] = E2Data.Variables.HeatCopSEEV[0];

  HuiDaWriteableParam[95] = E2Data.Variables.HeatCopRps[1];
  HuiDaWriteableParam[96] = E2Data.Variables.HeatCopEEV[1];
  HuiDaWriteableParam[97] = E2Data.Variables.HeatCopSEEV[1];

  HuiDaWriteableParam[98] = E2Data.Variables.HeatCopRps[2];
  HuiDaWriteableParam[99] = E2Data.Variables.HeatCopEEV[2];
  HuiDaWriteableParam[100] = E2Data.Variables.HeatCopSEEV[2];

  HuiDaWriteableParam[101] = E2Data.Variables.HeatCopRps[3];
  HuiDaWriteableParam[102] = E2Data.Variables.HeatCopEEV[3];
  HuiDaWriteableParam[103] = E2Data.Variables.HeatCopSEEV[3];

  HuiDaWriteableParam[104] = E2Data.Variables.HeatCopRps[4];
  HuiDaWriteableParam[105] = E2Data.Variables.HeatCopEEV[4];
  HuiDaWriteableParam[106] = E2Data.Variables.HeatCopSEEV[4];

  HuiDaWriteableParam[107] = E2Data.Variables.HeatCopRps[5];
  HuiDaWriteableParam[108] = E2Data.Variables.HeatCopEEV[5];
  HuiDaWriteableParam[109] = E2Data.Variables.HeatCopSEEV[5];

  HuiDaWriteableParam[110] = E2Data.Variables.HeatCopRps[6];
  HuiDaWriteableParam[111] = E2Data.Variables.HeatCopEEV[6];
  HuiDaWriteableParam[112] = E2Data.Variables.HeatCopSEEV[6];

  HuiDaWriteableParam[113] = E2Data.Variables.HeatCopRps[7];
  HuiDaWriteableParam[114] = E2Data.Variables.HeatCopEEV[7];
  HuiDaWriteableParam[115] = E2Data.Variables.HeatCopSEEV[7];

  HuiDaWriteableParam[116] = E2Data.Variables.HeatCopRps[8];
  HuiDaWriteableParam[117] = E2Data.Variables.HeatCopEEV[8];
  HuiDaWriteableParam[118] = E2Data.Variables.HeatCopSEEV[8];

  HuiDaWriteableParam[126] = E2Data.Variables.UseColdStart;

  HuiDaWriteableParam[127] = E2Data.Variables.CoolDefCompTotalOn; 
  HuiDaWriteableParam[128] = E2Data.Variables.CoolDefA_1_TSet; 
  HuiDaWriteableParam[129] = E2Data.Variables.CoolDefReadyRps;
  HuiDaWriteableParam[130] = E2Data.Variables.CoolDefRps; 
  HuiDaWriteableParam[131] = E2Data.Variables.CoolDefMEEVPls; 
  HuiDaWriteableParam[132] = E2Data.Variables.CoolDefExitTempr; 
  HuiDaWriteableParam[133] = E2Data.Variables.CoolDefExitTidrEm; 
  HuiDaWriteableParam[134] = E2Data.Variables.CoolDefEndTime; 
}

void HuiDaCtrlUpdata(void)
{
  s16 temp = 0;
  static u8 State = 0;
  static u8 Cnt = 0;
  static u8 Time = 0;

  HuiDaCtrlBuf[0] = 0;

  if (LineCmdOnOff)
  {
    HuiDaCtrlBuf[0] |= 1 << 7;
  }
  else
  {
    HuiDaCtrlBuf[0] &= 0x7F;
  }

  if (IU.IDs[0]._TrpModeCmd == COOL_HEAT2_CMD)
  {
    HuiDaCtrlBuf[0] |= 4;
  }
  else if (IU.IDs[0]._TrpModeCmd == COOL_CMD)
  {
    HuiDaCtrlBuf[0] |= 1;
  }
  else if (IU.IDs[0]._TrpModeCmd == HEAT2_CMD)
  {
    HuiDaCtrlBuf[0] |= 3;
  }
  else if (IU.IDs[0]._TrpModeCmd == HEAT_HEAT2_CMD)
  {
    HuiDaCtrlBuf[0] |= 5;
  }
  else if (IU.IDs[0]._TrpModeCmd == HEAT_CMD)
  {
    HuiDaCtrlBuf[0] |= 2;
  }
  else
  {
    HuiDaCtrlBuf[0] |= 2;
  }

  HuiDaCtrlBuf[1] = (u16)E2Data1.IndoorDataValue.Heat1TemprSetMem degree;
  HuiDaCtrlBuf[2] = (u16)E2Data1.IndoorDataValue.CoolTemprSetMem degree;
  //HuiDaCtrlBuf[3] = (u16)E2Data1.IndoorDataValue.Heat2TemprSetMem * 10; 
  HuiDaCtrlBuf[3] = (u16)E2Data1.IndoorDataValue.AutoTemprSetMem degree; 

  //HuiDaCtrlBuf[4] = 240;  /* 环境温度 */

  //HuiDaCtrlBuf[5] = 0;
  if (IU.IDs[0]._TrpModeCmd == COOL_CMD)
  {
    HuiDaCtrlBuf[5] &= 0xCFFF;
    State = 0;
    Cnt = 0;
  }
  else if (IU.IDs[0]._TrpModeCmd == HEAT_CMD)
  {
    if (E2Param.IndoorParamValue.HeatInOutWaterSelect)
    {
      HuiDaCtrlBuf[5] &= 0xCFFF;
      HuiDaCtrlBuf[5] |= 0xDFFF;
      State = 0;
      Cnt = 0;
    }
    else
    {
      HuiDaCtrlBuf[5] &= 0xCFFF;
      State = 0;
      Cnt = 0;
    }
  }
  else if (IU.IDs[0]._TrpModeCmd == HEAT2_CMD) /* 水箱 */
  {
    HuiDaCtrlBuf[5] &= 0xCFFF;
    HuiDaCtrlBuf[5] |= 0xEFFF;
    State = 0;
    Cnt = 0;
  }
  else if (IU.IDs[0]._TrpModeCmd == COOL_HEAT2_CMD)
  {
    HuiDaCtrlBuf[5] &= 0xCFFF;

    if (State == 0)
    {
      Cnt++;
      if (Cnt > 50)
      {
        Cnt = 0;
        State = 1;
      }
      HuiDaCtrlBuf[5] |= 0xEFFF;
    }
    else
    {
      Cnt++;
      if (Cnt > 50)
      {
        Cnt = 0;
        State = 0; /* 回水 */
      }
    }
  }
  else if (IU.IDs[0]._TrpModeCmd == HEAT_HEAT2_CMD)
  {
    HuiDaCtrlBuf[5] &= 0xCFFF;

    if (State == 0)
    {
      Cnt++;
      if (Cnt > 50)
      {
        Cnt = 0;
        State = 1;
      }
      HuiDaCtrlBuf[5] |= 0xEFFF;
    }
    else
    {
      Cnt++;
      if (Cnt > 50)
      {
        Cnt = 0;
        State = 0;
      }
      if (E2Param.IndoorParamValue.HeatInOutWaterSelect)
        HuiDaCtrlBuf[5] |= 0xDFFF;  /* 出水 */
    }
  }

  ///if (Heater.Current)
  if (0) 
  {
    HuiDaCtrlBuf[5] &= 0xF3FF;
    HuiDaCtrlBuf[5] |= (1 << 10);
  }
  else
    HuiDaCtrlBuf[5] &= 0xF3FF;

  ///if (XCT_GetCurVal(&HEATPUMP_1))
  if (0)
  {
    HuiDaCtrlBuf[5] &= 0xFCFF;
    HuiDaCtrlBuf[5] |=  (1 << 8);
  }
  else
    HuiDaCtrlBuf[5] &= 0xFCFF;

  if (WaterSterilized)
  {
    HuiDaCtrlBuf[5] &= 0xFF3F;
    HuiDaCtrlBuf[5] |=  (1 << 6);
  }
  else
    HuiDaCtrlBuf[5] &= 0xFF3F;

  /* 强劲模式 */
  if (E2Param.IndoorParamValue.RunMode == 2)
  {
    HuiDaCtrlBuf[5] &= 0xFFCF;
    HuiDaCtrlBuf[5] |= (1 << 4);
  }
  else
  {
    HuiDaCtrlBuf[5] &= 0xFFCF;
  }

  //if (RunSts.Val == RS_DEFROST)
  if (RunSts.Val == RS_HEAT_DEFROST || RunSts.Val == RS_COOL_DEFROST ) 
  {
    HuiDaCtrlBuf[5] &=  0xFFFC;
    HuiDaCtrlBuf[5] |=  (1 << 0);
  }
  else
    HuiDaCtrlBuf[5] &=  0xFFFC;

  HuiDaCtrlBuf[6] = 0;
  HuiDaCtrlBuf[6] |= (WinterDefrostStatus != WIN_DFRST_NONE) ? 1 : 0;

  /* 节能模式 */
  if (E2Param.IndoorParamValue.RunMode == 1)
  {
    HuiDaCtrlBuf[6] &= 0x3FFF;
    HuiDaCtrlBuf[6] |= ((u16)1 << 14);
  }
  else
  {
    HuiDaCtrlBuf[6] &= 0x3FFF;
  }

  /* 新增兼容新线控使用 */
  if (E2Param.IndoorParamValue.RunMode == 1)
  {
    HuiDaCtrlBuf[6] &= 0xF3FF;
    HuiDaCtrlBuf[6] |= 0x0400;
  }
  else if (E2Param.IndoorParamValue.RunMode == 2)
  {
    HuiDaCtrlBuf[6] &= 0xF3FF;
    HuiDaCtrlBuf[6] |= 0x0800;
  }
  else
  {
    HuiDaCtrlBuf[6] &= 0xF3FF;
  }

  HuiDaCtrlBuf[7] = 0;
  /*
  if (PCBTestErr)
  {
    HuiDaCtrlBuf[7] |= (u16)Hex2AsciiHigh((PCBTestErr >> 4)) << 8;
    HuiDaCtrlBuf[7] |= PCBTestErr & 0x0f;
  }
  else if (Errors.WorstCode > 0)
  {
    HuiDaCtrlBuf[7] |= (u16)Hex2AsciiHigh((Errors.WorstCode >> 4)) << 8;
    HuiDaCtrlBuf[7] |= Errors.WorstCode & 0x0f;
  }
  else
  {
    HuiDaCtrlBuf[7] |= (u16)Hex2AsciiHigh((IU.IDs[0]._ErrCode >> 4)) << 8;
    HuiDaCtrlBuf[7] |= IU.IDs[0]._ErrCode & 0x0f;
  }
  */
  if (PCBTestErr)
  {
    HuiDaCtrlBuf[7] |= (u16)Hex2AsciiHigh((PCBTestErr >> 4)) << 8;
    HuiDaCtrlBuf[7] |= PCBTestErr & 0x0f;
  }
  else if(SysLock_GetErrorLevel(&SysLockData) == 2)
  {
    HuiDaCtrlBuf[7] |= (u16)Hex2AsciiHigh((0x54 >> 4)) << 8;
    HuiDaCtrlBuf[7] |= 0x54 & 0x0f;
  }
  else if (Errors.WorstCode > 0)
  {
    HuiDaCtrlBuf[7] |= (u16)Hex2AsciiHigh((Errors.WorstCode >> 4)) << 8;
    HuiDaCtrlBuf[7] |= Errors.WorstCode & 0x0f;
  }
  else if ( GetWarningCode() )
  {
    HuiDaCtrlBuf[7] |= (u16)Hex2AsciiHigh((GetWarningCode() >> 4)) << 8;
    HuiDaCtrlBuf[7] |= GetWarningCode() & 0x0f;
  }
  
  /*
  else if(SysLock_GetErrorLevel(&SysLockData)==1&&(L3_Error_NotShow==0))
  {
    HuiDaCtrlBuf[7] |= (u16)Hex2AsciiHigh((0x53 >> 4)) << 8;
    HuiDaCtrlBuf[7] |= 0x53 & 0x0f;
  }
  */
  else
  {
    HuiDaCtrlBuf[7] |= (u16)Hex2AsciiHigh((IU.IDs[0]._ErrCode >> 4)) << 8;
    HuiDaCtrlBuf[7] |= IU.IDs[0]._ErrCode & 0x0f;
  }

  HuiDaCtrlBuf[8] = (s16)IU.IDs[0]._Ttank;

  if (IU.IDs[0]._TrpModeCmd == COOL_CMD || IU.IDs[0]._TrpModeCmd == COOL_HEAT2_CMD)
    //HuiDaCtrlBuf[9] = (s16)IU.IDs[0]._Tei + (s16)(((s16)E2Data.Variables.WaterInCorrect  - 10) degree); 
    HuiDaCtrlBuf[9] = (s16)IU.IDs[0]._Tindoor + (s16)(((s16)E2Data.Variables.TindoorCorrect  - 10) degree);
  else
    //HuiDaCtrlBuf[9] = (s16)IU.IDs[0]._Tei + (s16)(((s16)E2Data.Variables.WaterInCorrect  - 10) degree); 
    HuiDaCtrlBuf[9] = (s16)IU.IDs[0]._Tindoor + (s16)(((s16)E2Data.Variables.TindoorCorrect  - 10) degree);

  if (IU.IDs[0]._TrpModeCmd == HEAT_CMD || IU.IDs[0]._TrpModeCmd == HEAT_HEAT2_CMD)
  {
#if 0 
    if (E2Param.IndoorParamValue.HeatInOutWaterSelect)
      HuiDaCtrlBuf[10] = (s16)IU.IDs[0]._Teo + (s16)(((s16)E2Data.Variables.WaterOutCorrect  - 10) degree);
#endif 
    if (0) 
    {}
    else
      //HuiDaCtrlBuf[10] = (s16)IU.IDs[0]._Tei + (s16)(((s16)E2Data.Variables.WaterInCorrect  - 10) degree); 
      HuiDaCtrlBuf[10] = (s16)IU.IDs[0]._Tindoor + (s16)(((s16)E2Data.Variables.TindoorCorrect  - 10) degree);
  }
  else
    //HuiDaCtrlBuf[10] = (s16)IU.IDs[0]._Teo + (s16)(((s16)E2Data.Variables.WaterOutCorrect  - 10) degree);
    HuiDaCtrlBuf[10] = (s16)IU.IDs[0]._Tindoor + (s16)(((s16)E2Data.Variables.WaterOutCorrect  - 10) degree); 

  HuiDaCtrlBuf[11] = 0;
  Time++;
  if(Time > 4)
    Time = 0;
  if(SysPreHeat.PreHeatState)
  {
    if(Time < 2)
      HuiDaCtrlBuf[11] |= (u16)1 << 14;
  }
  else if (XCT_GetCurVal(&INVComp))
  {
    HuiDaCtrlBuf[11] |= (u16)1 << 14;
  }

  if (GetDCFan1Level())
  {
    HuiDaCtrlBuf[11] |= (u16)1 << 12;
  }

  if (XCT_GetCurVal(&WV4))
  {
    HuiDaCtrlBuf[11] |= (u16)1 << 10;
  }

  ///if (XCT_GetCurVal(&HEATPUMP_1))
  if (0)
  {
    HuiDaCtrlBuf[11] |= (u16)1 << 8;
  }

  HuiDaCtrlBuf[12] = RunSts.Val;

  /* 查询参数 */
  /*
  HuiDaReadOnlyParam[0] = (s16)(MyTao+5)/10;
  HuiDaReadOnlyParam[1] = (s16)(MyTs+5)/10;
  HuiDaReadOnlyParam[2] = (s16)(MyTdef+5)/10;
  HuiDaReadOnlyParam[3] = (s16)(MyTd + 5)/10;
  HuiDaReadOnlyParam[4] = GetCurVal(&PMV1);
  HuiDaReadOnlyParam[5] = GetCurVal(&PMV2);
  HuiDaReadOnlyParam[6] = (XCT_GetCurVal(&INVComp) + 5)/10;
  HuiDaReadOnlyParam[7] = (s16)((IU.IDs[0]._Tei + (s16)(((s16)E2Data.Variables.WaterInCorrect - 10) degree) + 5) / 10);
  HuiDaReadOnlyParam[8] = (s16)((IU.IDs[0]._Teo + (s16)(((s16)E2Data.Variables.WaterOutCorrect - 10) degree) + 5) / 10);
  HuiDaReadOnlyParam[9] = GetLimitedState();//INVComp.ErrorRecord;
  HuiDaReadOnlyParam[10] = (s16)((IU.IDs[0]._Tliq+5) / 10);
  HuiDaReadOnlyParam[11] = (s16)(MyTcm+5)/10;
  HuiDaReadOnlyParam[12] = INVComp.ACCurrent / 10;
  HuiDaReadOnlyParam[13] = INVComp.DCCurrent / 10;
  HuiDaReadOnlyParam[14] = INVComp.ACVoltage;
  HuiDaReadOnlyParam[15] = INVComp.DCVoltage;
  HuiDaReadOnlyParam[16] = MyPs;
  HuiDaReadOnlyParam[17] = (s16)((MyPs_t+5) / 10);
  if (OutdoorAttribute.FanType ==ACFAN)
  {
    if(XCT_GetCurVal(&Fan1))
        HuiDaReadOnlyParam[18]=1;
    else
        HuiDaReadOnlyParam[18]=0;
  }
  else
  {
      HuiDaReadOnlyParam[18]   = XCT_GetCurVal(&DCFan1);  //FAN
  }
  HuiDaReadOnlyParam[19] = (OU_SOFTWARE_RELEASE_VERSION / 16) * 10 + (OU_SOFTWARE_RELEASE_VERSION % 16);// (s16)((MyPd_t+5) / 10);
  */
  /* 查询参数 */

  HuiDaReadOnlyParam[0] = (s16)(MyTao + 5) / 10;
  HuiDaReadOnlyParam[1] = (s16)(MyTs + 5) / 10;
  //HuiDaReadOnlyParam[2] = (s16)(MyTdef + 5) / 10; 
  HuiDaReadOnlyParam[2] = (s16)(MyToutDef + 5) / 10; 
  HuiDaReadOnlyParam[3] = (s16)(MyTd + 5) / 10;
  HuiDaReadOnlyParam[4] = GetCurVal(&PMV1);
  HuiDaReadOnlyParam[5] = GetCurVal(&PMV2);
  HuiDaReadOnlyParam[6] = (XCT_GetCurVal(&INVComp) + 5) / 10;
  //HuiDaReadOnlyParam[7] = (s16)((IU.IDs[0]._Tei + 5) / 10); 
  HuiDaReadOnlyParam[7] = (s16)((IU.IDs[0]._Tindoor + 5) / 10); 
  //HuiDaReadOnlyParam[8] = (s16)((IU.IDs[0]._Teo + 5) / 10);
  HuiDaReadOnlyParam[8] = (s16)((MyTindoor + 5) / 10); 
  //HuiDaReadOnlyParam[7] = (s16)((IU.IDs[0]._Tei + (s16)(((s16)E2Data.Variables.WaterInCorrect - 10) degree) + 5) / 10);
  //HuiDaReadOnlyParam[8] = (s16)((IU.IDs[0]._Teo + (s16)(((s16)E2Data.Variables.HeatWaterOutCorrect - 10) degree) + 5) / 10);
  HuiDaReadOnlyParam[9] = GetLimitedState();//INVComp.ErrorRecord;
  HuiDaReadOnlyParam[10] = (s16)((IU.IDs[0]._Tliq + 5) / 10);
  HuiDaReadOnlyParam[11] = (s16)(MyTcm + 5) / 10;
  HuiDaReadOnlyParam[12] = INVComp.ACCurrent / 10;
  HuiDaReadOnlyParam[13] = INVComp.DCCurrent / 10;
  HuiDaReadOnlyParam[14] = INVComp.ACVoltage;
  HuiDaReadOnlyParam[15] = INVComp.DCVoltage;
  /*
  HuiDaReadOnlyParam[16] = MyPs;
  HuiDaReadOnlyParam[17] = (s16)((MyPs_t+5) / 10);
  HuiDaReadOnlyParam[18] = MyPd;
  HuiDaReadOnlyParam[19] = (s16)((MyPd_t+5) / 10);
  */
  HuiDaReadOnlyParam[16] = MyPs;
  HuiDaReadOnlyParam[17] = (s16)((MyPs_t + 5) / 10);
  HuiDaReadOnlyParam[18] = MyPd;
  HuiDaReadOnlyParam[19] = (s16)((MyPd_t + 5) / 10);

  HuiDaReadOnlyParam[24 - 4] = XCT_GetCurVal(&DCFan1); //FAN1
  HuiDaReadOnlyParam[25 - 4] = XCT_GetCurVal(&DCFan2); //FAN2

  ///HuiDaReadOnlyParam[26 - 4] = SwType.SwFlow ? 0 : 1; 
  HuiDaReadOnlyParam[26 - 4] = SwType.StoreDoorState ? 0 : 1; 
  
  HuiDaReadOnlyParam[27 - 4] = SwType.SwOnOff ? 0 : 1;
  HuiDaReadOnlyParam[28 - 4] = SwType.SwCp ? 0 : 1;
  HuiDaReadOnlyParam[29 - 4] = SwType.SwHp ? 0 : 1;
  HuiDaReadOnlyParam[30 - 4] = SwType.SwLp ? 0 : 1;
  if (OutdoorAttribute.FanType == ACFAN)
  {
    if(XCT_GetCurVal(&OutAcFan1))
      HuiDaReadOnlyParam[31 - 4] = 1;
    else
      HuiDaReadOnlyParam[31 - 4] = 0;
  }
  else
  {
    if(XCT_GetCurVal(&DCFan1))
      HuiDaReadOnlyParam[31 - 4] = 1; //FAN
    else
      HuiDaReadOnlyParam[31 - 4] = 0; //FAN
  }

  HuiDaReadOnlyParam[32 - 4] = 0; ///XCT_GetCurVal(&HEATPUMP_1) ? 1 : 0; 
  HuiDaReadOnlyParam[33 - 4] = XCT_GetCurVal(&WV4) ? 1 : 0;

  HuiDaReadOnlyParam[34 - 4] = 0; ///XCT_GetCurVal(&Heater) ? 1 : 0; 

  HuiDaReadOnlyParam[35 - 4] = 0; /// XCT_GetCurVal(&WaterHeater) ? 1 : 0; 

  HuiDaReadOnlyParam[36 - 4] = 0; ///XCT_GetCurVal(&SVA_1) ? 1 : 0; 
  HuiDaReadOnlyParam[37 - 4] = 0; ///XCT_GetCurVal(&SVB) ? 1 : 0; 


  HuiDaReadOnlyParam[38 - 4] = XCT_GetCurVal(&CrankHeater) ? 1 : 0;
  HuiDaReadOnlyParam[39 - 4] = XCT_GetCurVal(&BtmHeater) ? 1 : 0;

  HuiDaReadOnlyParam[40 - 4] = XCT_GetCurVal(&EVI) ? 1 : 0;


  HuiDaReadOnlyParam[41 - 4] = (WinterDefrostStatus != WIN_DFRST_NONE) ? 1 : 0;

  //if(RunSts.Val == RS_DEFROST) 
  if(RunSts.Val == RS_HEAT_DEFROST || RunSts.Val == RS_COOL_DEFROST) 
    HuiDaReadOnlyParam[42 - 4] = 1;
  else
    HuiDaReadOnlyParam[42 - 4] = 0;

  if(RunSts.Val == RS_OILRETURN )
    HuiDaReadOnlyParam[43 - 4] = 1;
  else
    HuiDaReadOnlyParam[43 - 4] = 0;
}

void LineCommParamInitForHuida(void)
{
  u8 i;

  HuiDaInitBuf[0] = 0;
  HuiDaInitBuf[1]
    = (OU_SOFTWARE_RELEASE_VERSION / 16) * 10 + (OU_SOFTWARE_RELEASE_VERSION % 16);
  HuiDaInitBuf[2] = 0;
  HuiDaInitBuf[3] = 0;

  if (E2Param.IndoorParamValue.ModeTypeSelect == 0)  /* 制冷+制热 */
  {
    if (OutdoorAttribute.HeatWaterType == USE_HEATWATER)
    {
      HuiDaInitBuf[4] = 7; /* 水箱 + 冷暖 */
    }
    else
    {
      HuiDaInitBuf[4] = 6; /* 冷暖 */
    }
  }
  else if (E2Param.IndoorParamValue.ModeTypeSelect == 1) /* 单冷 */
  {
    if (OutdoorAttribute.HeatWaterType == USE_HEATWATER)
    {
      HuiDaInitBuf[4] = 5; /* 水箱 + 单冷 */
    }
    else
    {
      HuiDaInitBuf[4] = 4; /* 单冷 */
    }
  }
  else if (E2Param.IndoorParamValue.ModeTypeSelect == 2) /* 单热 */
  {
    if (OutdoorAttribute.HeatWaterType == USE_HEATWATER)
    {
      HuiDaInitBuf[4] = 3; /* 水箱 + 单热 */
    }
    else
    {
      HuiDaInitBuf[4] = 2; /* 单热 */
    }
  }
  else
  {
    HuiDaInitBuf[4] = 1; /* 单水箱 */
  }

  HuiDaInitBuf[5] = 0 << 8;
  HuiDaInitBuf[5] |= 0;

  HuiDaInitBuf[6] = 0 << 8;
  HuiDaInitBuf[6] |= 0;

  HuiDaInitBuf[7] = 0;

  //HuiDaInitBuf[8] = 20 * 10;    /* 制冷上限 */ 
  HuiDaInitBuf[8] = 40 * 10;   /* 制冷上限 */ 
  
  //HuiDaInitBuf[9] = 10 * 10;    /* 制冷下限 */ 
  HuiDaInitBuf[9] = -40 * 10;  /* 制冷下限 */

  if (E2Param.IndoorParamValue.HeatInOutWaterSelect)
    HuiDaInitBuf[10] = 60 * 10; /* 制热上限 */
  else
    HuiDaInitBuf[10] = 55 * 10; /* 制热上限 */

  HuiDaInitBuf[11] = 15 * 10;

  HuiDaInitBuf[12] = 60 * 10;   /* 水箱上限 */
  HuiDaInitBuf[13] = 15 * 10;

  HuiDaInitBuf[14] = PARAM_LENGTH;
  HuiDaInitBuf[15] = sizeof(HuiDaReadOnlyParam) / 2;

  HuiDaInitBuf[16] = 0;

  for (i = 0; i < 100; i++)
  {
    HuiDaInitParamAreaBuf[i] = 255;      /* 上限 */
    HuiDaInitParamAreaBuf[i + 100] = 0;  /* 下限 */
  }

  HuiDaParamInit();
  HuiDaCtrlUpdata();
}

void UnPackHuiDaSet10(u8 *pBuf)
{
  u16 *pDataBuf = 0;
  u16 i = 0;
  u16 idx = ((u16)pBuf[4] << 8) + (u16)pBuf[5];
  u16 cnt = pBuf[6];
  u16 temp = 0;
  u16 temp2 = 0;
  u8 Password1 = 0, Password2 = 0;
  
  /* 根据Idx 确定采用哪组参数,以及各自的偏移 */
  if (idx < 100)
  {
    pDataBuf = HuiDaInitBuf;
  }
  else if (idx >= 100 && idx < 400)
  {
    pDataBuf = HuiDaInitParamAreaBuf;
  }
  else if (idx >= 400 && idx < 600)
  {
    pDataBuf = HuiDaReadOnlyParam;
  }
  else if (idx >= 600 && idx < 800)
  {
    HuiDaCtrlUpdata();
    pDataBuf = HuiDaCtrlBuf;
  }
  else
  {
    pDataBuf = HuiDaWriteableParam;
  }

  for (i = 0; i < cnt; i++)
  {
    temp = ((u16)pBuf[7 + i * 2] << 8) + (u16)pBuf[8 + i * 2];
    switch (idx + i)
    {
      case 600: //HuiDaCtrlBuf[0] = temp;
        if (DisableCmdUpdata == 0)
        {
          if (temp & 0x80)
          {
            if (LineCmdOnOff == 0)
            {
              LineCmdOnOff = 1;
              FlashParam = 1;
            }
          }
          else
          {
            if (LineCmdOnOff == 1)
            {
              LineCmdOnOff = 0;
              FlashParam = 1;
            }
          }

          temp = temp & 0x7;
          if (temp == 1) /* 制冷 */
          {
            if (IU.IDs[0]._TrpModeCmd != COOL_CMD)
            {
              IU.IDs[0]._TaiCmd = (s16)E2Data1.IndoorDataValue.CoolTemprSetMem degree;
              IU.IDs[0]._TrpModeCmd = COOL_CMD;
              FlashParam = 1;
            }
          }
          else if (temp == 2)
          {
            if (IU.IDs[0]._TrpModeCmd != HEAT_CMD)
            {
              IU.IDs[0]._TaiCmd = (s16)E2Data1.IndoorDataValue.Heat1TemprSetMem degree;
              IU.IDs[0]._TrpModeCmd = HEAT_CMD;
              FlashParam = 1;
            }
          }
          else if (temp == 3)
          {
            if (IU.IDs[0]._TrpModeCmd != HEAT2_CMD)
            {
              IU.IDs[0]._TrpModeCmd = HEAT2_CMD;
              FlashParam = 1;
            }
          }
          else if (temp == 4)
          {
            if (IU.IDs[0]._TrpModeCmd != COOL_HEAT2_CMD)
            {
              IU.IDs[0]._TaiCmd = (s16)E2Data1.IndoorDataValue.CoolTemprSetMem degree;
              IU.IDs[0]._TrpModeCmd = COOL_HEAT2_CMD;
              FlashParam = 1;
            }
          }
          else
          {
            if (IU.IDs[0]._TrpModeCmd != HEAT_HEAT2_CMD)
            {
              IU.IDs[0]._TaiCmd = (s16)E2Data1.IndoorDataValue.Heat1TemprSetMem degree;
              IU.IDs[0]._TrpModeCmd = HEAT_HEAT2_CMD;
              FlashParam = 1;
            }
          }
        }
        break;
      case 601: //HuiDaCtrlBuf[1] = temp;
        if (DisableCmdUpdata == 0)
        {
          if (temp != (s16)E2Data1.IndoorDataValue.Heat1TemprSetMem degree)
          {
            //E2Data1.IndoorDataValue.Heat1TemprSetMem = (u8)((u16)temp / 10);
            E2Data1.IndoorDataValue.Heat1TemprSetMem = temp; 
            FlashParam = 1;
            if (IU.IDs[0]._TrpModeCmd == HEAT_CMD || IU.IDs[0]._TrpModeCmd == HEAT_HEAT2_CMD)
            {
              IU.IDs[0]._TaiCmd = temp;
            }
          }
        }
        break;
      case 602: //HuiDaCtrlBuf[2] = temp;
        if (DisableCmdUpdata == 0)
        {
          if (temp != (s16)E2Data1.IndoorDataValue.CoolTemprSetMem degree)
          {
            //E2Data1.IndoorDataValue.CoolTemprSetMem = (u8)(temp / 10); 
            E2Data1.IndoorDataValue.CoolTemprSetMem = temp; 
            FlashParam = 1;
            if (IU.IDs[0]._TrpModeCmd == COOL_CMD || IU.IDs[0]._TrpModeCmd == COOL_HEAT2_CMD)
            {
              IU.IDs[0]._TaiCmd = temp;
            }
          }
        }
        break;
      case 603: //HuiDaCtrlBuf[3] = temp;
        if (DisableCmdUpdata == 0)
        {
          if (temp != (s16)E2Data1.IndoorDataValue.Heat2TemprSetMem degree)
          {
            //E2Data1.IndoorDataValue.Heat2TemprSetMem = (u8)(temp / 10); 
            E2Data1.IndoorDataValue.Heat2TemprSetMem = temp; 
            IU.IDs[0]._TtankCmd = temp;
            FlashParam = 1;
          }
        }
        break;
      case 604:
        if (DisableCmdUpdata == 0)
        {
          HuiDaCtrlBuf[4] = temp;
          IU.IDs[0]._Tai = temp;
        }
        break;
      case 605: //HuiDaCtrlBuf[5] = temp;
        /* 除霜 */
        temp = temp & 3;
        if (temp == 3)
        {
          //DEF_REQ_MS = 1; 
          //HEAT_DEF_REQ_MS = 1; 
          CoolDefrostManual = 1;
        }
        break;
      case 606: //HuiDaCtrlBuf[6] = temp;
        temp2 = temp & 0x0C00;
        if(temp2 == 0x0400)
        {
          E2Param.IndoorParamValue.RunMode = 1;
        }
        else if(temp2 == 0x0800)
        {
          E2Param.IndoorParamValue.RunMode = 2;
        }
        else
        {
          E2Param.IndoorParamValue.RunMode = 0;
        }
        break;
      case 614:
        SysPreHeat.Line_Hour = (u8)(temp / 256);
        SysPreHeat.LineStateOk = 1;
        break;
      case 615:
        SysPreHeat.Line_Month = (u8)(temp / 256);
        SysPreHeat.Line_Day = (u8)temp;
        break;
      case 616:
        SysPreHeat.Line_Year = (u8)(temp / 256);
        break;
      case 618:
        //password1
        Password1 = (u8)(temp / 100);
        Password2 = (u8)(temp % 100);

        if(Password1 == 0 || Password1 == 255)
        {
          break;
        }
        if(Password2 == 0 || Password2 == 255)
        {
          break;
        }

        if(Password1 == SysLock_GeneralPassword1 && Password2 == SysLock_GeneralPassword2)
        {
          SaveE2DataFlg = 1;
          CheckLockData = 3;
          break;
        }

        if((SysLock_GetLockState(&SysLockData) > 0) && (Password1 != E2Data.Variables.password1))
        {
          CheckLockData &= ~0x03;
          break;
        }
        if((SysLock_GetLockState(&SysLockData) > 0) && ((u8)Password2 != E2Data.Variables.password2))
        {
          CheckLockData &= ~0x03;
          break;
        }

        E2Data.Variables.password1 = Password1;
        E2Data.Variables.password2 = Password2;
        SaveE2DataFlg = 1;
        CheckLockData |= 0x03;
        break;
      case 619:
        if(SysPreHeat.PreHeatState)
          SysPreHeat.PreHeatState = 3;
        break;
      case 800:
        HuiDaWriteableParam[0] = temp;
        E2Param.IndoorParamValue.HeatTeoStartTemprDiff = (u8)HuiDaWriteableParam[0];
        SaveE2ParamFlg = 1;
        break;
      case 801:
        HuiDaWriteableParam[1] = temp;
        E2Param.IndoorParamValue.HeatTeiStartTemprDiff = (u8)HuiDaWriteableParam[1];
        SaveE2ParamFlg = 1;
        break;
      case 802:
        HuiDaWriteableParam[2] = temp;
        E2Param.IndoorParamValue.CoolTeiStartTemprDiff = (u8)HuiDaWriteableParam[2];
        SaveE2ParamFlg = 1;
        break;
      case 803:
        HuiDaWriteableParam[3] = temp;
        E2Param.IndoorParamValue.HeatWaterStartTemprDiff = (u8)HuiDaWriteableParam[3];
        SaveE2ParamFlg = 1;
        break;
      case 804:
        HuiDaWriteableParam[4] = temp;
        E2Param.IndoorParamValue.CoolHeatStopTemprDiff = (u8)HuiDaWriteableParam[4];
        SaveE2ParamFlg = 1;
        break;
      case 805:
        HuiDaWriteableParam[5] = temp;
        E2Param.IndoorParamValue.HeatWaterStopTemprDiff =  (u8)HuiDaWriteableParam[5];
        SaveE2ParamFlg = 1;
        break;
      case 806:
        HuiDaWriteableParam[6] = temp;
        E2Param.IndoorParamValue.ShutOffMode = (u8)HuiDaWriteableParam[6];
        SaveE2ParamFlg = 1;
        break;
      case 807:
        HuiDaWriteableParam[7] = temp;
        E2Param.IndoorParamValue.HeatShutOffTempr =  (u8)HuiDaWriteableParam[7];
        SaveE2ParamFlg = 1;
        break;
      case 808:
        HuiDaWriteableParam[8] = temp;
        E2Param.IndoorParamValue.WaterFlowCheckDelayMin =  (u8)HuiDaWriteableParam[8];
        SaveE2ParamFlg = 1;
        break;
      case 809:
        HuiDaWriteableParam[9] = temp;
        E2Param.IndoorParamValue.FpSwEnable = (u8)HuiDaWriteableParam[9];
        SaveE2ParamFlg = 1;
        break;
      case 810:
        HuiDaWriteableParam[10] = temp;
        E2Param.IndoorParamValue.HeaterEnable = (u8)HuiDaWriteableParam[10];
        SaveE2ParamFlg = 1;
        break;
      case 811:
        HuiDaWriteableParam[11] = temp;
        E2Param.IndoorParamValue.HeatStartTempr =  (u8)HuiDaWriteableParam[11];
        SaveE2ParamFlg = 1;
        break;
      case 812:
        HuiDaWriteableParam[12] = temp;
        E2Param.IndoorParamValue.WaterHeaterEnable =  (u8)HuiDaWriteableParam[12];
        SaveE2ParamFlg = 1;
        break;
      case 813:
        HuiDaWriteableParam[13] = temp;
        E2Param.IndoorParamValue.WaterSterilizedTempr = (u8)HuiDaWriteableParam[13];
        SaveE2ParamFlg = 1;
        break;
      case 814:
        HuiDaWriteableParam[14] = temp;
        E2Param.IndoorParamValue.WaterSterilizedPeriod =  (u8)HuiDaWriteableParam[14];
        SaveE2ParamFlg = 1;
        break;
      case 815:
        HuiDaWriteableParam[15] = temp;
        E2Param.IndoorParamValue.WaterSterilizedKeepMin = (u8)HuiDaWriteableParam[15];
        SaveE2ParamFlg = 1;
        break;
      case 816:
        HuiDaWriteableParam[16] = temp;
        E2Param.IndoorParamValue.RunMode =  (u8)HuiDaWriteableParam[16];
        SaveE2ParamFlg = 1;
        break;
      case 817:
        HuiDaWriteableParam[17] = temp;
        E2Param.IndoorParamValue.HeatInOutWaterSelect = (u8)HuiDaWriteableParam[17];
        SaveE2ParamFlg = 1;
        break;
      case 818:
        HuiDaWriteableParam[18] = temp;
        E2Data.Variables.HeatDefrostMode = (u8)HuiDaWriteableParam[18];
        SaveE2DataFlg = 1;
        break;
      case 819:
        HuiDaWriteableParam[19] = temp;
        E2Data.Variables.InvCompID = (u8)HuiDaWriteableParam[19];
        SaveE2DataFlg = 1;
        break;
      case 820:
        if (temp == 6)
        {
          RecoverParam();
          HuiDaWriteableParam[20] = 0;
        }
        break;
      case 821:
        HuiDaWriteableParam[21] = temp;
        E2Param.IndoorParamValue.IsAutoRestart = (u8)HuiDaWriteableParam[21];
        SaveE2ParamFlg = 1;
        break;
      case 823:
        HuiDaWriteableParam[23] = temp;
        E2Data.Variables.UsePressureHigh =  (u8)HuiDaWriteableParam[23];
        SaveE2DataFlg = 1;
        break;
      case 824:
        HuiDaWriteableParam[24] = temp;
        E2Data.Variables.UsePressureLow = (u8)HuiDaWriteableParam[24];
        SaveE2DataFlg = 1;
        break;
      case 825:
        if(temp == 0 || temp == 255)
        {
          break;
        }
        HuiDaWriteableParam[25] = temp;
        if(HuiDaWriteableParam[25] == SysLock_GeneralPassword1 && HuiDaWriteableParam[26] == SysLock_GeneralPassword2)
        {
          SaveE2DataFlg = 1;
          CheckLockData = 3;
          break;
        }
        if((SysLock_GetLockState(&SysLockData) > 0) && ((u8)HuiDaWriteableParam[25] != E2Data.Variables.password1))
        {
          CheckLockData &= ~0x01;
          break;
        }
        E2Data.Variables.password1 = (u8)HuiDaWriteableParam[25];
        SaveE2DataFlg = 1;
        CheckLockData |= 0x01;
        break;
      case 826:
        if(temp == 0 || temp == 255)
        {
          break;
        }
        HuiDaWriteableParam[26] = temp;
        if(HuiDaWriteableParam[25] == SysLock_GeneralPassword1 && HuiDaWriteableParam[26] == SysLock_GeneralPassword2)
        {
          SaveE2DataFlg = 1;
          CheckLockData = 3;
          break;
        }
        if((SysLock_GetLockState(&SysLockData) > 0) && ((u8)HuiDaWriteableParam[26] != E2Data.Variables.password2))
        {
          CheckLockData &= ~0x02;
          break;
        }
        E2Data.Variables.password2 = (u8)HuiDaWriteableParam[26];
        SaveE2DataFlg = 1;
        CheckLockData |= 0x02;
        break;
      case 827:
        if(SysLock_GetLockState(&SysLockData) == 0)
        {
          HuiDaWriteableParam[27] = temp;
          E2Data.Variables.LockDay = (u8)HuiDaWriteableParam[27];
          SaveE2DataFlg = 1;
        }
        break;
      case 828:
        HuiDaWriteableParam[28] = temp;
        E2Data.Variables.Use_PreHeatTime =   (u8)HuiDaWriteableParam[28];
        SaveE2DataFlg = 1;
        break;
      case 829:
        HuiDaWriteableParam[29] = temp;
        E2Data.Variables.Use_PreHeatFun = (u8)HuiDaWriteableParam[29];
        SaveE2DataFlg = 1;
        break;
      case 830:
        HuiDaWriteableParam[30] = temp;
        E2Param.IndoorParamValue.ModeTypeSelect = (u8)HuiDaWriteableParam[30];
        SaveE2ParamFlg = 1;
        break;
      case 831:
        HuiDaWriteableParam[31] = temp;
        E2Param.IndoorParamValue.PumpStopType =  (u8)HuiDaWriteableParam[31];
        SaveE2ParamFlg = 1;
        break;
      case 832:
        HuiDaWriteableParam[32] = temp;
        E2Param.IndoorParamValue.COPTestIdx = (u8)HuiDaWriteableParam[32];
        break;
      case 833:
        HuiDaWriteableParam[33] = temp;
        E2Param.IndoorParamValue.CompOverloadCheckEn =  (u8)HuiDaWriteableParam[33];
        SaveE2ParamFlg = 1;
        break;
      case 834:
        HuiDaWriteableParam[34] = temp;
        E2Param.IndoorParamValue.IsEvi =  (u8)HuiDaWriteableParam[34];
        SaveE2ParamFlg = 1;
        break;
      case 835:
        HuiDaWriteableParam[35] = temp;
        E2Param.IndoorParamValue.CoolTwoi_DiffHigh =  (u8)HuiDaWriteableParam[35];
        SaveE2ParamFlg = 1;
        break;
      case 836:
        HuiDaWriteableParam[36] = temp;
        E2Param.IndoorParamValue.HeatTwoi_DiffHigh =  (u8)HuiDaWriteableParam[36];
        SaveE2ParamFlg = 1;
        break;
      case 837:
        HuiDaWriteableParam[37] = temp;
        E2Data.Variables.CoolMaxRps = (u8)HuiDaWriteableParam[37];
        SaveE2DataFlg = 1;
        break;
      case 838:
        HuiDaWriteableParam[38] = temp;
        E2Data.Variables.HeatMaxRps = (u8)HuiDaWriteableParam[38];
        SaveE2DataFlg = 1;
        break;
      case 839:
        HuiDaWriteableParam[39] = temp;
        E2Data.Variables.CompJumpRpsMax[0] =  (u8)HuiDaWriteableParam[39];
        SaveE2DataFlg = 1;
        break;
      case 840:
        HuiDaWriteableParam[40] = temp;
        E2Data.Variables.CompJumpRpsMin[0] =  (u8)HuiDaWriteableParam[40];
        SaveE2DataFlg = 1;
        break;
      case 841:
        HuiDaWriteableParam[41] = temp;
        E2Data.Variables.CompJumpRpsMax[1] =  (u8)HuiDaWriteableParam[41];
        SaveE2DataFlg = 1;
        break;
      case 842:
        HuiDaWriteableParam[42] = temp;
        E2Data.Variables.CompJumpRpsMin[1] =  (u8)HuiDaWriteableParam[42];
        SaveE2DataFlg = 1;
        break;
      case 843:
        HuiDaWriteableParam[43] = temp;
        E2Data.Variables.WaterOutCorrect =  (u8)HuiDaWriteableParam[43];
        SaveE2DataFlg = 1;
        break;
      case 844:
        HuiDaWriteableParam[44] = temp;
        //E2Data.Variables.WaterInCorrect = (u8)HuiDaWriteableParam[44];
        E2Data.Variables.TindoorCorrect = (u8)HuiDaWriteableParam[44];
        SaveE2DataFlg = 1;
        break;
      case 845:
        HuiDaWriteableParam[45] = temp;
        E2Data.Variables.CoolEEVKdCrct[0] = (u8)HuiDaWriteableParam[45];
        SaveE2DataFlg = 1;
        break;
      case 846:
        HuiDaWriteableParam[46] = temp;
        E2Data.Variables.CoolEEVKdCrct[1] = (u8)HuiDaWriteableParam[46];
        SaveE2DataFlg = 1;
        break;
      case 847:
        HuiDaWriteableParam[47] = temp;
        E2Data.Variables.CoolEEVKdCrct[2] = (u8)HuiDaWriteableParam[47];
        SaveE2DataFlg = 1;
        break;
      case 848:
        HuiDaWriteableParam[48] = temp;
        E2Data.Variables.CoolEEVKdCrct[3] = (u8)HuiDaWriteableParam[48];
        SaveE2DataFlg = 1;
        break;
      case 849:
        HuiDaWriteableParam[49] = temp;
        E2Data.Variables.HeatShsHeatingForPs[0] = (u8)HuiDaWriteableParam[49];
        SaveE2DataFlg = 1;
        break;
      case 850:
        HuiDaWriteableParam[50] = temp;
        E2Data.Variables.HeatShsHeatingForPs[1] = (u8)HuiDaWriteableParam[50];
        SaveE2DataFlg = 1;
        break;
      case 851:
        HuiDaWriteableParam[51] = temp;
        E2Data.Variables.HeatShsHeatingForPs[2] = (u8)HuiDaWriteableParam[51];
        SaveE2DataFlg = 1;
        break;
      case 852:
        HuiDaWriteableParam[52] = temp;
        E2Data.Variables.HeatShsHeatingForTdef[0] = (u8)HuiDaWriteableParam[52];
        SaveE2DataFlg = 1;
        break;
      case 853:
        HuiDaWriteableParam[53] = temp;
        E2Data.Variables.HeatShsHeatingForTdef[1] = (u8)HuiDaWriteableParam[53];
        SaveE2DataFlg = 1;
        break;
      case 854:
        HuiDaWriteableParam[54] = temp;
        E2Data.Variables.HeatShsHeatingForTdef[2] = (u8)HuiDaWriteableParam[54];
        SaveE2DataFlg = 1;
        break;
      case 855:
        HuiDaWriteableParam[55] = temp;
        E2Data.Variables.HeatOdrPmvMin =  (u8)HuiDaWriteableParam[55];
        SaveE2DataFlg = 1;
        break;
      case 856:
        HuiDaWriteableParam[56] = temp;
        E2Data.Variables.HeatOdrPmvMax =  (u8)HuiDaWriteableParam[56];
        SaveE2DataFlg = 1;
        break;
      case 857:
        HuiDaWriteableParam[57] = temp;
        E2Data.Variables.HeatMinPls = (u8)HuiDaWriteableParam[57];
        SaveE2DataFlg = 1;
        break;
      case 858:
        HuiDaWriteableParam[58] = temp;
        E2Data.Variables.HeatEEVMinPls[0] = (u8)HuiDaWriteableParam[58];
        SaveE2DataFlg = 1;
        break;
      case 859:
        HuiDaWriteableParam[59] = temp;
        E2Data.Variables.HeatEEVMinPls[1] = (u8)HuiDaWriteableParam[59];
        SaveE2DataFlg = 1;
        break;
      case 860:
        HuiDaWriteableParam[60] = temp;
        E2Data.Variables.HeatEEVMinPls[2] = (u8)HuiDaWriteableParam[60];
        SaveE2DataFlg = 1;
        break;
      case 861:
        HuiDaWriteableParam[61] = temp;
        E2Data.Variables.HeatEEVMinPls[3] = (u8)HuiDaWriteableParam[61];
        SaveE2DataFlg = 1;
        break;
      case 862:
        HuiDaWriteableParam[62] = temp;
        E2Data.Variables.HeatSeevStardPls =  (u8)HuiDaWriteableParam[62];
        SaveE2DataFlg = 1;
        break;
      case 863:
        HuiDaWriteableParam[63] = temp;
        E2Data.Variables.HeatSeevStartTd = (u8)HuiDaWriteableParam[63];
        SaveE2DataFlg = 1;
        break;
      case 864:
        HuiDaWriteableParam[64] = temp;
        E2Data.Variables.HeatSeevStopTd = (u8)HuiDaWriteableParam[64];
        SaveE2DataFlg = 1;
        break;
      case 865:
        HuiDaWriteableParam[65] = temp;
        E2Data.Variables.HeatSeevTdTarget = (u8)HuiDaWriteableParam[65];
        SaveE2DataFlg = 1;
        break;
      case 866:
        HuiDaWriteableParam[66] = temp;
        E2Data.Variables.HeatSeevMaxPls1 =  (u8)HuiDaWriteableParam[66];
        SaveE2DataFlg = 1;
        break;
      case 867:
        HuiDaWriteableParam[67] = temp;
        E2Data.Variables.HeatSeevMaxPls2 =  (u8)HuiDaWriteableParam[67];
        SaveE2DataFlg = 1;
        break;
      case 868:
        HuiDaWriteableParam[68] = temp;
        E2Data.Variables.HeatSeevMaxPls3 = (u8)HuiDaWriteableParam[68];
        SaveE2DataFlg = 1;
        break;
      case 869:
        HuiDaWriteableParam[69] = temp;
        E2Data.Variables.HeatSeevTdMin = (u8)HuiDaWriteableParam[69];
        SaveE2DataFlg = 1;
        break;
      case 870:
        HuiDaWriteableParam[70] = temp;
        //E2Data.Variables.DefrostCdt0SumaryMin = (u8)HuiDaWriteableParam[70]; 
        E2Data.Variables.HeatDefrostCdt0SumaryMin = (u8)HuiDaWriteableParam[70]; 
        SaveE2DataFlg = 1;
        break;
      case 871:
        HuiDaWriteableParam[71] = temp;
        //E2Data.Variables.DefrostCdt1SumaryMin = (u8)HuiDaWriteableParam[71]; 
        E2Data.Variables.HeatDefrostCdt1SumaryMin = (u8)HuiDaWriteableParam[71]; 
        SaveE2DataFlg = 1;
        break;
      case 872:
        HuiDaWriteableParam[72] = temp;
        //E2Data.Variables.DefrostCdt2SumaryMin = (u8)HuiDaWriteableParam[72]; 
        E2Data.Variables.HeatDefrostCdt2SumaryMin = (u8)HuiDaWriteableParam[72]; 
        SaveE2DataFlg = 1;
        break;
      case 873:
        HuiDaWriteableParam[73] = temp;
        //E2Data.Variables.DefrostRps = (u8)HuiDaWriteableParam[73]; 
        E2Data.Variables.HeatDefrostRps = (u8)HuiDaWriteableParam[73];
        SaveE2DataFlg = 1;
        break;
      case 874:
        HuiDaWriteableParam[74] = temp;
        //E2Data.Variables.DefrostEevPls = (u8)HuiDaWriteableParam[74]; 
        E2Data.Variables.HeatDefrostEevPls = (u8)HuiDaWriteableParam[74]; 
        SaveE2DataFlg = 1;
        break;
      case 875:
        HuiDaWriteableParam[75] = temp;
        //E2Data.Variables.DefrostQutTdef[0] = (u8)HuiDaWriteableParam[75]; 
        E2Data.Variables.HeatDefrostQutTdef[0] = (u8)HuiDaWriteableParam[75]; 
        SaveE2DataFlg = 1;
        break;
      case 876:
        HuiDaWriteableParam[76] = temp;
        //E2Data.Variables.DefrostQutTdef[1] = (u8)HuiDaWriteableParam[76]; 
        E2Data.Variables.HeatDefrostQutTdef[1] = (u8)HuiDaWriteableParam[76]; 
        SaveE2DataFlg = 1;
        break;
      case 877:
        HuiDaWriteableParam[77] = temp;
        //E2Data.Variables.DefrostEnterTdef = (u8)HuiDaWriteableParam[77]; 
        E2Data.Variables.HeatDefrostEnterTdef = (u8)HuiDaWriteableParam[77];
        SaveE2DataFlg = 1;
        break;
      case 878:
        HuiDaWriteableParam[78] = temp;
        E2Param.IndoorParamValue.PumpStopMini = (u8)HuiDaWriteableParam[78];
        SaveE2ParamFlg = 1;
        break;
      //case 879: HuiDaWriteableParam[79] = temp; E2Param.IndoorParamValue.OpenSeevTao = (u8)HuiDaWriteableParam[79]; SaveE2ParamFlg = 1;break;
      case 880:
        HuiDaWriteableParam[80] = temp;
        E2Data.Variables.UpFanSpeed[6] = (u8)HuiDaWriteableParam[80];
        SaveE2DataFlg = 1;
        break;
      case 881:
        HuiDaWriteableParam[81] = temp;
        E2Data.Variables.DownFanSpeed[6] =  (u8)HuiDaWriteableParam[81];
        SaveE2DataFlg = 1;
        break;
      case 882:
        HuiDaWriteableParam[82] = temp;
        E2Data.Variables.CoolCopSEEV[0] = (u8)HuiDaWriteableParam[82];
        SaveE2DataFlg = 1;
        break;
      case 883:
        HuiDaWriteableParam[83] = temp;
        E2Data.Variables.CoolCopRps[1] = (u8)HuiDaWriteableParam[83];
        SaveE2DataFlg = 1;
        break;
      case 884:
        HuiDaWriteableParam[84] = temp;
        E2Data.Variables.CoolCopEEV[1] = (u8)HuiDaWriteableParam[84];
        SaveE2DataFlg = 1;
        break;
      case 885:
        HuiDaWriteableParam[85] = temp;
        E2Data.Variables.CoolCopSEEV[1] = (u8)HuiDaWriteableParam[85];
        SaveE2DataFlg = 1;
        break;
      case 886:
        HuiDaWriteableParam[86] = temp;
        E2Data.Variables.CoolCopRps[2] = (u8)HuiDaWriteableParam[86];
        SaveE2DataFlg = 1;
        break;
      case 887:
        HuiDaWriteableParam[87] = temp;
        E2Data.Variables.CoolCopEEV[2] = (u8)HuiDaWriteableParam[87] ;
        SaveE2DataFlg = 1;
        break;
      case 888:
        HuiDaWriteableParam[88] = temp;
        E2Data.Variables.CoolCopSEEV[2] = (u8)HuiDaWriteableParam[88];
        SaveE2DataFlg = 1;
        break;
      case 889:
        HuiDaWriteableParam[89] = temp;
        E2Data.Variables.CoolCopRps[3] = (u8)HuiDaWriteableParam[89];
        SaveE2DataFlg = 1;
        break;
      case 890:
        HuiDaWriteableParam[90] = temp;
        E2Data.Variables.CoolCopEEV[3] = (u8)HuiDaWriteableParam[90];
        SaveE2DataFlg = 1;
        break;
      case 891:
        HuiDaWriteableParam[91] = temp;
        E2Data.Variables.CoolCopSEEV[3] = (u8)HuiDaWriteableParam[91];
        SaveE2DataFlg = 1;
        break;
      case 892:
        HuiDaWriteableParam[92] = temp;
        E2Data.Variables.HeatCopRps[0] = (u8)HuiDaWriteableParam[92];
        SaveE2DataFlg = 1;
        break;
      case 893:
        HuiDaWriteableParam[93] = temp;
        E2Data.Variables.HeatCopEEV[0] = (u8)HuiDaWriteableParam[93];
        SaveE2DataFlg = 1;
        break;
      case 894:
        HuiDaWriteableParam[94] = temp;
        E2Data.Variables.HeatCopSEEV[0] = (u8)HuiDaWriteableParam[94];
        SaveE2DataFlg = 1;
        break;
      case 895:
        HuiDaWriteableParam[95] = temp;
        E2Data.Variables.HeatCopRps[1] = (u8)HuiDaWriteableParam[95];
        SaveE2DataFlg = 1;
        break;
      case 896:
        HuiDaWriteableParam[96] = temp;
        E2Data.Variables.HeatCopEEV[1] = (u8)HuiDaWriteableParam[96];
        SaveE2DataFlg = 1;
        break;
      case 897:
        HuiDaWriteableParam[97] = temp;
        E2Data.Variables.HeatCopSEEV[1] = (u8)HuiDaWriteableParam[97];
        SaveE2DataFlg = 1;
        break;
      case 898:
        HuiDaWriteableParam[98] = temp;
        E2Data.Variables.HeatCopRps[2] = (u8)HuiDaWriteableParam[98];
        SaveE2DataFlg = 1;
        break;
      case 899:
        HuiDaWriteableParam[99] = temp;
        E2Data.Variables.HeatCopEEV[2] = (u8)HuiDaWriteableParam[99];
        SaveE2DataFlg = 1;
        break;
      case 900:
        HuiDaWriteableParam[100] = temp;
        E2Data.Variables.HeatCopSEEV[2] = (u8)HuiDaWriteableParam[100];
        SaveE2DataFlg = 1;
        break;
      case 901:
        HuiDaWriteableParam[101] = temp;
        E2Data.Variables.HeatCopRps[3] = (u8)HuiDaWriteableParam[101];
        SaveE2DataFlg = 1;
        break;
      case 902:
        HuiDaWriteableParam[102] = temp;
        E2Data.Variables.HeatCopEEV[3] = (u8)HuiDaWriteableParam[102];
        SaveE2DataFlg = 1;
        break;
      case 903:
        HuiDaWriteableParam[103] = temp;
        E2Data.Variables.HeatCopSEEV[3] = (u8)HuiDaWriteableParam[103];
        SaveE2DataFlg = 1;
        break;
      case 904:
        HuiDaWriteableParam[104] = temp;
        E2Data.Variables.HeatCopRps[4] = (u8)HuiDaWriteableParam[104];
        SaveE2DataFlg = 1;
        break;
      case 905:
        HuiDaWriteableParam[105] = temp;
        E2Data.Variables.HeatCopEEV[4] = (u8)HuiDaWriteableParam[105];
        SaveE2DataFlg = 1;
        break;
      case 906:
        HuiDaWriteableParam[106] = temp;
        E2Data.Variables.HeatCopSEEV[4] = (u8)HuiDaWriteableParam[106];
        SaveE2DataFlg = 1;
        break;
      case 907:
        HuiDaWriteableParam[107] = temp;
        E2Data.Variables.HeatCopRps[5] = (u8)HuiDaWriteableParam[107];
        SaveE2DataFlg = 1;
        break;
      case 908:
        HuiDaWriteableParam[108] = temp;
        E2Data.Variables.HeatCopEEV[5] = (u8)HuiDaWriteableParam[108];
        SaveE2DataFlg = 1;
        break;
      case 909:
        HuiDaWriteableParam[109] = temp;
        E2Data.Variables.HeatCopSEEV[5] = (u8)HuiDaWriteableParam[109];
        SaveE2DataFlg = 1;
        break;
      case 910:
        HuiDaWriteableParam[110] = temp;
        E2Data.Variables.HeatCopRps[6] = (u8)HuiDaWriteableParam[110];
        SaveE2DataFlg = 1;
        break;
      case 911:
        HuiDaWriteableParam[111] = temp;
        E2Data.Variables.HeatCopEEV[6] = (u8)HuiDaWriteableParam[111];
        SaveE2DataFlg = 1;
        break;
      case 912:
        HuiDaWriteableParam[112] = temp;
        E2Data.Variables.HeatCopSEEV[6] = (u8)HuiDaWriteableParam[112];
        SaveE2DataFlg = 1;
        break;
      case 913:
        HuiDaWriteableParam[113] = temp;
        E2Data.Variables.HeatCopRps[7] = (u8)HuiDaWriteableParam[113];
        SaveE2DataFlg = 1;
        break;
      case 914:
        HuiDaWriteableParam[114] = temp;
        E2Data.Variables.HeatCopEEV[7] = (u8)HuiDaWriteableParam[114];
        SaveE2DataFlg = 1;
        break;
      case 915:
        HuiDaWriteableParam[115] = temp;
        E2Data.Variables.HeatCopSEEV[7] = (u8)HuiDaWriteableParam[115];
        SaveE2DataFlg = 1;
        break;
      case 916:
        HuiDaWriteableParam[116] = temp;
        E2Data.Variables.HeatCopRps[8] = (u8)HuiDaWriteableParam[116];
        SaveE2DataFlg = 1;
        break;
      case 917:
        HuiDaWriteableParam[117] = temp;
        E2Data.Variables.HeatCopEEV[8] = (u8)HuiDaWriteableParam[117];
        SaveE2DataFlg = 1;
        break;
      case 918:
        HuiDaWriteableParam[118] = temp;
        E2Data.Variables.HeatCopSEEV[8] = (u8)HuiDaWriteableParam[118];
        SaveE2DataFlg = 1;
        break;
      case 926:
        HuiDaWriteableParam[126] = temp;
        E2Data.Variables.UseColdStart = (u8)HuiDaWriteableParam[126];
        SaveE2DataFlg = 1;
        break;
      case 927: 
        HuiDaWriteableParam[127] = temp;
        E2Data.Variables.CoolDefCompTotalOn = (u8)HuiDaWriteableParam[127];
        SaveE2DataFlg = 1;
        break;
      case 928: 
        HuiDaWriteableParam[128] = temp;
        E2Data.Variables.CoolDefA_1_TSet = (u8)HuiDaWriteableParam[128];
        SaveE2DataFlg = 1;
        break;
      case 929: 
        HuiDaWriteableParam[129] = temp;
        E2Data.Variables.CoolDefReadyRps = (u8)HuiDaWriteableParam[129];
        SaveE2DataFlg = 1;
        break;
      case 930: 
        HuiDaWriteableParam[130] = temp;
        E2Data.Variables.CoolDefRps = (u8)HuiDaWriteableParam[130];
        SaveE2DataFlg = 1;
        break;
      case 931: 
        HuiDaWriteableParam[131] = temp;
        E2Data.Variables.CoolDefMEEVPls = (u8)HuiDaWriteableParam[131];
        SaveE2DataFlg = 1;
        break;
      case 932: 
        HuiDaWriteableParam[132] = temp;
        E2Data.Variables.CoolDefExitTempr = (u8)HuiDaWriteableParam[132];
        SaveE2DataFlg = 1;
        break;
      case 933:
        HuiDaWriteableParam[133] = temp;
        E2Data.Variables.CoolDefExitTidrEm = (u8)HuiDaWriteableParam[133];
        SaveE2DataFlg = 1;
        break;
      case 934: 
        HuiDaWriteableParam[134] = temp;
        E2Data.Variables.CoolDefEndTime = (u8)HuiDaWriteableParam[134];
        SaveE2DataFlg = 1;
        break;
      default:
        break;
    }
  }
}

u8 PackHuiDaEcho13(u8 *psndBuf, u16 idx, u16 cnt)
{
  u16 *pDataBuf = 0;
  u16 maxCnt = 0;
  u16 i = 0;
  u16 initIdx = idx;

  /* 根据Idx 确定采用哪组参数,以及各自的偏移 */
  if (idx >= 0 && idx < 100)
  {
    pDataBuf = HuiDaInitBuf;
    maxCnt = sizeof(HuiDaInitBuf);
  }
  else if (idx >= 100 && idx < 400)
  {
    pDataBuf = HuiDaInitParamAreaBuf;
    idx = idx - 100;
    maxCnt = sizeof(HuiDaInitParamAreaBuf);
  }
  else if (idx >= 400 && idx < 600)
  {
    pDataBuf = HuiDaReadOnlyParam;
    idx = idx - 400;
    maxCnt = sizeof(HuiDaReadOnlyParam);
  }
  else if (idx >= 600 && idx < 800)
  {
    pDataBuf = HuiDaCtrlBuf;
    idx = idx - 600;
    maxCnt = sizeof(HuiDaCtrlBuf);
  }
  else
  {
    pDataBuf = HuiDaWriteableParam;
    idx = idx - 800;
    maxCnt = sizeof(HuiDaWriteableParam);
  }

  psndBuf[0] = 0x7E;
  psndBuf[1] = 0xF1;
  psndBuf[2] = 1;
  psndBuf[3] = 0x13;
  psndBuf[4] = (u8)(initIdx >> 8);
  psndBuf[5] = (u8)(initIdx & 0xff);
  psndBuf[6] = (u8)cnt;

  for (i = 0; i < cnt; i++)
  {
    psndBuf[7 + i * 2] = (u8)(pDataBuf[idx + i] >> 8);
    psndBuf[7 + i * 2 + 1] = (u8)(pDataBuf[idx + i] & 0xff);
  }

  i = GetCRC16(&psndBuf[0], cnt * 2 + 7);

  psndBuf[cnt * 2 + 7] = (u8)(i >> 8);
  psndBuf[cnt * 2 + 8] = (u8)(i);
  //psndBuf[cnt*2+9] = 0;
  return cnt * 2 + 9;
}

void HuiDaDataCheck(u8 *pBuf)
{
  u16 idx = 0;
  u16 cnt = 0;

  u8 temp = pBuf[3];

  switch (temp)
  {
    case 0x03:
      idx = ((u16)pBuf[4] << 8) + (u16)pBuf[5];
      cnt = pBuf[6];
      HuiDaCtrlUpdata();
      LineComm.SndCnt = PackHuiDaEcho13(LineComm.SendBuf, idx, cnt);
      NeedResponse = 1;
      break;
    case 0x10:
      idx = ((u16)pBuf[4] << 8) + (u16)pBuf[5];
      cnt = pBuf[6];
      UnPackHuiDaSet10(pBuf);
      HuiDaCtrlUpdata();
      LineComm.SndCnt = PackHuiDaEcho13(LineComm.SendBuf, idx, cnt);
      NeedResponse = 1;
      break;
  }
}

u8 PackIU_ECHO2_02H_1(u8 *pBuf, const u8 ID_id)
{
  static u8 Idx = 0;
  static u8 Chk = 0;
  u16 tmpU16;
  TIDS *pID = &IU.IDs[0];

  pBuf[0]  = 0x7E;
  pBuf[1]  = 0x80;
  pBuf[2]  = 0xD1;
  pBuf[3]  = IDU_ECHO_02H;
  pBuf[4]  = 51;

  pBuf[5]  = 0x00;
  pBuf[6]  = (pBuf[4] - 9) >> 1;

  pBuf[7] = 0;
  if(LineCmdOnOff)
    pBuf[7] |= 1 << 7;

  pBuf[7] |= ((u8)pID->_TrpModeCmd & 0x07) << 4;

  pBuf[7] |= RunSts.Val;  /* 加入机组当前状态 */

  pBuf[8]  = 0x00;
  if (E2Param.IndoorParamValue.RunMode == 1)
  {
    pBuf[8] |= (1 << 2);  /* 静音 */
  }
  else if (E2Param.IndoorParamValue.RunMode == 2)
  {
    pBuf[8] |= (1 << 3);  /* 强劲 */
  }

  pBuf[9] = 0;
  if (pID->_Heater) pBuf[9] |= 1 << 5;
  if (RunSts.Val == RS_HEAT_DEFROST) pBuf[9] |= 1 << 3;
  if (pID->_IsHeaterEnable) pBuf[9] = 1 << 1;

  pBuf[10] = 0xFC;

  pBuf[11] = 0;
  pBuf[12] = 0;

  tmpU16    = (u16)pID->_TaiCmd;
  pBuf[13]  = (u8)(tmpU16 >> 8);
  pBuf[14]  = (u8)(tmpU16 & 0xff);

  pBuf[15] = 0;
  pBuf[16] = 0;
  //if (pID->_IsCopCmd) pBuf[16] |= 1<<3;
  if (pID->_ThermoOn) pBuf[16] |= 1 << 2;

  if (pID->_DVMode == MD_COOL)     pBuf[16] |= 1;
  else if (pID->_DVMode == MD_HEAT)   pBuf[16] |= 2;

  pBuf[17] = 0x10;  //Line Control Version
  pBuf[18] = OU_SOFTWARE_RELEASE_VERSION; //Indoor Control Version

  pBuf[19] = 0x90;  //Indoor ID
  pBuf[20] = 0;

  pBuf[19] = 0;
  pBuf[20] = 0;

  pBuf[21] = 0;
  pBuf[22] = 0;

  pBuf[23] = 0;
  if (pID->_WaterFlowSw) pBuf[23] |= 1 << 7;
  if (pID->_DefrostSw)   pBuf[23] |= 1 << 6;
  if (pID->_AntiFrostOrHighT) pBuf[23] |= 1 << 1;
  if (XCT_GetCurVal(&INVComp)) pBuf[23] |= 1 << 0;
  pBuf[24] = 0;
  if (GetDCFan1Level()) pBuf[24] |= 1 << 7;
  if (pID->_WV2A) pBuf[24] |= 1 << 6;
  //if (pID->_WV2B) pBuf[24] |= 1<<5;
  if (XCT_GetCurVal(&WV4))  pBuf[24] |= 1 << 5;
  if (pID->_Pump) pBuf[24] |= 1 << 4;
  if (pID->_Heater) pBuf[24] |= 1 << 3;
  if (XCT_GetCurVal(&INVComp)) pBuf[24] |= 1 << 2;

  if (SwType.SwTest)
  {
    pBuf[25] = PCBTestErr;
  }
  else
  {
    pBuf[25] = pID->_XkErrCode;
  }
  pBuf[26] = pID->_Scode;

  tmpU16 = 0;
  pBuf[27]  = (u8)(tmpU16 >> 8);
  pBuf[28]  = (u8)tmpU16;

  tmpU16 = 0;
  pBuf[29]  = (u8)(tmpU16 >> 8);
  pBuf[30]  = (u8)tmpU16;

  tmpU16 = 0;//(u16)MyTtank;
  pBuf[31]  = (u8)(tmpU16 >> 8);
  pBuf[32]  = (u8)tmpU16;

  if (IU.IDs[0]._TrpModeCmd == COOL_CMD || IU.IDs[0]._TrpModeCmd == COOL_HEAT2_CMD)
  {
    //tmpU16 = (s16)(IU.IDs[0]._Tei + (s16)(((s16)E2Data.Variables.WaterInCorrect  - 10) degree)); 
    tmpU16 = (s16)(IU.IDs[0]._Tindoor + (s16)(((s16)E2Data.Variables.TindoorCorrect  - 10) degree)); 
  }
  else if (IU.IDs[0]._TrpModeCmd == HEAT_CMD || IU.IDs[0]._TrpModeCmd == HEAT_HEAT2_CMD)
  {
#if 0 
    if (E2Param.IndoorParamValue.HeatInOutWaterSelect)
      tmpU16 = (s16)(IU.IDs[0]._Teo + (s16)(((s16)E2Data.Variables.WaterOutCorrect - 10) degree));
#endif 
    if (0)
    {}
    else
      //tmpU16 = (s16)(IU.IDs[0]._Tei + (s16)(((s16)E2Data.Variables.WaterInCorrect - 10) degree)); 
      tmpU16 = (s16)(IU.IDs[0]._Tindoor + (s16)(((s16)E2Data.Variables.TindoorCorrect - 10) degree)); 
  }
  else
  {
    tmpU16 = IU.IDs[0]._Ttank;
  }

  pBuf[33]  = (u8)(tmpU16 >> 8);
  pBuf[34]  = (u8)tmpU16;

  //tmpU16 = (s16)(IU.IDs[0]._Teo + (s16)(((s16)E2Data.Variables.WaterOutCorrect - 10) degree)); 
  tmpU16 = MyTindoor; 

  pBuf[35]  = (u8)(tmpU16 >> 8);
  pBuf[36]  = (u8)tmpU16;

  tmpU16 = 0;
  pBuf[37]  = (u8)(tmpU16 >> 8);
  pBuf[38]  = (u8)tmpU16;

  pBuf[39] = 0;
  pBuf[40] = 0;

  pBuf[41] = 0;
  pBuf[42] = 0;

  if (Chk == 0)
  {
    Chk = 1;
    pBuf[43] = 18; //year
    pBuf[44] = 4; //Month
    pBuf[45] = 2; //date
    pBuf[46] = 1; //Month
  }
  else
  {
    Chk = 0;
    pBuf[43] = 19; //year
    pBuf[44] = 7; //Month
    pBuf[45] = 3; //date
    pBuf[46] = 9; //Month
  }

  tmpU16 = 0;
  pBuf[47] = (u8)(tmpU16 >> 8);
  pBuf[48] = (u8)(tmpU16);

  tmpU16 = GetCRC16(&pBuf[1], 48);
  pBuf[49] = (u8)(tmpU16 >> 8);
  pBuf[50] = (u8)(tmpU16);

  return pBuf[4];
}

u8 PackIU_ECHO2_02H_2(u8 *pBuf, const u8 ID_id)
{
  static u8 Idx = 0;
  static u8 Chk = 0;
  u16 tmpU16;

  pBuf[0]  = 0x7E;
  pBuf[1]  = 0x80;
  pBuf[2]  = 0xD1;
  pBuf[3]  = IDU_ECHO_02H;
  pBuf[4]  = 5 * 2 + 9;

  pBuf[5]  = 20;
  pBuf[6]  = (pBuf[4] - 9) >> 1;

  pBuf[7] = 0;
  pBuf[8] = 0;

  tmpU16 = IU.IDs[0]._Ttank;
  pBuf[9]  = (u8)(tmpU16 >> 8);
  pBuf[10] = (u8)tmpU16;

  pBuf[11] = 0;
  pBuf[12] = 0;

  pBuf[13] = 0;
  pBuf[14] = 0;

  tmpU16 = IU.IDs[0]._TtankCmd;
  pBuf[15] = (u8)(tmpU16 >> 8);
  pBuf[16] = (u8)tmpU16;

  tmpU16 = GetCRC16(&pBuf[1], 16);
  pBuf[17] = (u8)(tmpU16 >> 8);
  pBuf[18] = (u8)(tmpU16);

  return pBuf[4];
}

void LineCommParamInit(void)
{
  SetPara.P_BYTE.bWithFanMode = 0;
  LineComm.ErrCnt = 0;
  SetPara.P_BYTE.bWithCoolMode = 0;
  SetPara.P_BYTE.bWithHeatMode = 0;
  SetPara.P_BYTE.bWithHeat2Mode = 0;
  SetPara.P_BYTE.HeaterWaterEn = 0;
  SetPara.P_BYTE.bWithAutoMode = 0;
  SetPara.P_BYTE.bWithDryMode = 0;
  SetPara.P_BYTE.bWithFanMode = 0;

  if (E2Param.IndoorParamValue.ModeTypeSelect == 0)  /* 制冷&制热 */
  {
    SetPara.P_BYTE.bWithCoolMode = 1;
    SetPara.P_BYTE.bWithHeatMode = 1;
    SetPara.P_BYTE.bWithHeat2Mode = 0;

    if (OutdoorAttribute.HeatWaterType == USE_HEATWATER)
    {
      SetPara.P_BYTE.HeaterWaterEn = 1;
      SetPara.P_BYTE.bWithAutoMode = 1; /* 制冷+热水 */
      SetPara.P_BYTE.bWithDryMode = 1;  /* 制热水 */
      SetPara.P_BYTE.bWithFanMode = 1;  /* 制热+热水 */
    }
    else
    {
      SetPara.P_BYTE.HeaterWaterEn = 0;
    }
    SetPara.P_BYTE.CoolMinLimit = 2;  //10
    SetPara.P_BYTE.CoolMaxLimit = 12;

    if (E2Param.IndoorParamValue.HeatInOutWaterSelect)
      SetPara.P_BYTE.HeatMaxLimit = 60 - 20;  //Floor
    else
      SetPara.P_BYTE.HeatMaxLimit = 55 - 20;  //Floor

    SetPara.P_BYTE.Heat2MaxLimit = 60 - 20;
  }
  else if (E2Param.IndoorParamValue.ModeTypeSelect == 1) /* 单制冷 */
  {
    SetPara.P_BYTE.bWithCoolMode = 1;
    SetPara.P_BYTE.bWithHeatMode = 0;
    SetPara.P_BYTE.bWithHeat2Mode = 0;

    if (OutdoorAttribute.HeatWaterType == USE_HEATWATER)
    {
      SetPara.P_BYTE.HeaterWaterEn = 1;  /* 是否制热水,是有三联供 */
      SetPara.P_BYTE.bWithAutoMode = 1; /* 制冷+热水 */
      SetPara.P_BYTE.bWithDryMode = 1;  /* 制热水 */
      SetPara.P_BYTE.bWithFanMode = 0;  /* 制热+热水 */
    }
    else
    {
      SetPara.P_BYTE.HeaterWaterEn = 0;
    }
    SetPara.P_BYTE.CoolMinLimit = 2;  //10
    SetPara.P_BYTE.CoolMaxLimit = 12; //8+12

    if (E2Param.IndoorParamValue.HeatInOutWaterSelect)
      SetPara.P_BYTE.HeatMaxLimit = 60 - 20;  //Floor
    else
      SetPara.P_BYTE.HeatMaxLimit = 55 - 20;  //Floor

    SetPara.P_BYTE.Heat2MaxLimit = 60 - 20;
  }
  else if (E2Param.IndoorParamValue.ModeTypeSelect == 2) /* 单制热 */
  {
    SetPara.P_BYTE.bWithCoolMode = 0;
    SetPara.P_BYTE.bWithHeatMode = 1;
    SetPara.P_BYTE.bWithHeat2Mode = 0;

    if (OutdoorAttribute.HeatWaterType == USE_HEATWATER)
    {
      SetPara.P_BYTE.HeaterWaterEn = 1;
      SetPara.P_BYTE.bWithAutoMode = 0; /* 制冷+热水 */
      SetPara.P_BYTE.bWithDryMode = 1;  /* 制热水 */
      SetPara.P_BYTE.bWithFanMode = 1;  /* 制热+热水 */
    }
    else
    {
      SetPara.P_BYTE.HeaterWaterEn = 0;
    }
    SetPara.P_BYTE.CoolMinLimit = 2;  //10
    SetPara.P_BYTE.CoolMaxLimit = 12; //8+12

    if (E2Param.IndoorParamValue.HeatInOutWaterSelect)
      SetPara.P_BYTE.HeatMaxLimit = 60 - 20;  //Floor
    else
      SetPara.P_BYTE.HeatMaxLimit = 55 - 20;  //Floor

    SetPara.P_BYTE.Heat2MaxLimit = 60 - 20;
  }

  SetPara.P_BYTE.FanSpeedType = 0;

  SetPara.P_BYTE.bDispRoomTemp = 0;
  SetPara.P_BYTE.bWithAutoFan = 0;
  SetPara.P_BYTE.SleepType = 0;
  SetPara.P_BYTE.LRSwingType = 0;
  SetPara.P_BYTE.UDSwingType = 0;

  SetPara.P_BYTE.bWithAirFresh = 0;
  SetPara.P_BYTE.bPM25Disp = 0;
  SetPara.P_BYTE.bHumDisp = 0;
  SetPara.P_BYTE.bHumSet = 0;
  SetPara.P_BYTE.bWithHumInc = 0;
  SetPara.P_BYTE.bWithClean = 0;
  SetPara.P_BYTE.bWithFangmei = 0;
  SetPara.P_BYTE.bPTCCanSet = 0;

  SetPara.P_BYTE.ECOType = 0;
  SetPara.P_BYTE.bCelsiusK = 0;
  SetPara.P_BYTE.TempChange = 0;
  SetPara.P_BYTE.HumSetStep = 0;
  SetPara.P_BYTE.TempSetStep = 3;

  SetPara.P_BYTE.bDualTimer = 1;
  SetPara.P_BYTE.bWithMasterSet = 0;

  SetPara.P_BYTE.bWithHealth = 0;
  SetPara.P_BYTE.bWithQuiet = 0;
  SetPara.P_BYTE.bWithTurbo = 0;

  SetPara.P_BYTE.ReadParaNum = 117;

  SetPara.P_BYTE.bReserv1 = 0;

  SetPara.P_BYTE.Reserv5 = 0;
  SetPara.P_BYTE.CycTimerCnt = 3;

  SetPara.P_BYTE.Reserv6 = 0;
  SetPara.P_BYTE.IsCycTimerEnable = 1;
  SetPara.P_BYTE.IsRTC_Enable = 1;
  SetPara.P_BYTE.IsRmtCtrlDisable = 1;
  SetPara.P_BYTE.AssisTmprDisp = 1;  //Disp Tei
  SetPara.P_BYTE.AssisTmprDispWhenOff = 1;
  SetPara.P_BYTE.ErrDispWhenOff = 1;

  SetPara.P_BYTE.Heat1SetTempMinVal = 15 - 8;
  SetPara.P_BYTE.Heat2SetTempMinVal = 15 - 8;
  SetPara.P_BYTE.ParamLevelEn = 1;
  SetPara.P_BYTE.Reserve7 = 0;
  SetPara.P_BYTE.Reserve8 = 0;

  SetPara.P_BYTE.Heat1InitSetEnable = 1;
  SetPara.P_BYTE.Heat2InitSetEnable = 1;
  SetPara.P_BYTE.CoolInitSetEnable = 1;

  SetPara.P_BYTE.CoolInitTemprSet = E2Data1.IndoorDataValue.CoolTemprSetMem;
  SetPara.P_BYTE.Heat1InitTemprSet = E2Data1.IndoorDataValue.Heat1TemprSetMem;
  //SetPara.P_BYTE.Heat2InitTemprSet = E2Data1.IndoorDataValue.Heat2TemprSetMem;
  SetPara.P_BYTE.Heat2InitTemprSet = E2Data1.IndoorDataValue.AutoTemprSetMem;
}

void LineCommReg(void)
{
  LineComm.RcvBuf = rcvBuf;
  LineComm.SendBuf = sndBuf;
}

static void LineCommInit(void)
{
  //Setbaudrate(9600);
  LineComm.TimerMs = 0;
  LineComm.RcvCnt = 0;
  LineComm.SndIdx = 0;
  LineComm.RcvIdx = 0;
  LineComm.SndCnt = 0;
}

void Uart2RcvEn(void)
{
  XK_DRIVER = 0;
}

void Uart2SndEn(void)
{
  XK_DRIVER = 1;
}

static u8 PCCom_PackPDU(u8 *pBuf)   /* Pack PDU数据包 */
{
  u16 crc, len;

  pBuf[0]  = HDR_0x7E;              //HDR_0x7E
  len      = pBuf[4];

  crc = GetCRC16(pBuf + 1, len - 3);
  pBuf[len - 2] = (u8)(crc >> 8);
  pBuf[len - 1] = (u8)crc;

  return len;
}

void UnPack_Xk_Info_57H(u8 *pBuf)
{
  s16 temp;

  temp = (s16)((u16)((u16)pBuf[5] << 8) + (u16)(pBuf[6]));
  if ((u16)temp != (u16)32768)
  {
    //MyTai = temp;
  }
  else
  {
    //MyTai = 0;
  }
}

u8 PackIU_ECHOD6_06H(u8 *pBuf, const u8 ID_id)
{
  u16 idx;
  u8 i, length;

  pBuf[0] = 0x7E;
  pBuf[1] = ID_id;
  pBuf[2] = 0xd1;
  pBuf[3] = 0x06;
  pBuf[4] = 40 * 2 + 10;
  pBuf[5] = 0;
  pBuf[6] = 0;
  pBuf[7] = 40;

  for (i = 0; i < 40; i++)
  {
    pBuf[8 + i * 2]   = (u8)(HuiDaReadOnlyParam[i] >> 8);
    pBuf[8 + i * 2 + 1] = (u8)HuiDaReadOnlyParam[i];
  }

  idx = GetCRC16(&pBuf[1], pBuf[4] - 3);
  pBuf[pBuf[4] - 2] = (u8)(idx >> 8);
  pBuf[pBuf[4] - 1] = (u8)(idx);
  return pBuf[4];
}

static void LineCommDataCheck(u8 *pBuf)
{
  u16 i = 0;
  static u8 Idx = 0;
  static u8 SendIdx = 0;
  
  //Switch cmd
  switch((LineCmd_E)pBuf[3])
  {
    case MS_BROADCAST_IDU_A0:
      UnPack_IDU_Cmd_A0(pBuf);
      break;  //Cmd
    case PCBA_CHECK_66H:
      SwType.SwTest = 1;
      //PCBTestEnable = 1; 
      if (IU.IDs[0]._Exist)
      {
        if (SendIdx == 0)
        {
          SendIdx = 1;
          LineComm.SndCnt = PackIU_ECHO2_02H_1(LineComm.SendBuf, (pBuf[2] - 0x80) + 1);
        }
        else
        {
          SendIdx = 0;
          LineComm.SndCnt = PackIU_ECHO2_02H_2(LineComm.SendBuf, (pBuf[2] - 0x80) + 1);
        }
        NeedResponse = 1;
      }
      else
        NeedResponse = 0;
      break;  //Cmd
    case MS_SLV_ECHO_57:
      if (pBuf[2] == 0x80)
      {
        if (NeedResponseParam)
        {
          NeedResponse = 1;
          NeedResponseParam = 0;
          LineComm.SndCnt = PackIU_ECHO02_03H(LineComm.SendBuf, pBuf[2]);
        }
        else if (NeedResponseReadOnlyParam)
        {
          NeedResponse = 1;
          NeedResponseReadOnlyParam = 0;
          LineComm.SndCnt = PackIU_ECHOD6_06H(LineComm.SendBuf, pBuf[2]);
        }
        else
        {
          if (IU.IDs[0]._Exist)
          {
            UnPack_Xk_Info_57H(pBuf);
            if (SendIdx == 0)
            {
              SendIdx = 1;
              LineComm.SndCnt = PackIU_ECHO2_02H_1(LineComm.SendBuf, (pBuf[2] - 0x80) + 1);
            }
            else
            {
              SendIdx = 0;
              LineComm.SndCnt = PackIU_ECHO2_02H_2(LineComm.SendBuf, (pBuf[2] - 0x80) + 1);
            }
            NeedResponse = 1;
          }
          else
            NeedResponse = 0;
        }
      }
      break;
    case MS_SLV_ECHO_55:  //Outdoor Information
      if (pBuf[2] == 0xF1)
      {
        LineComm.SendBuf[0] = 0x7E;
        if (Idx == 0)
        {
          Idx = 1;
          LineComm.SndCnt = PackOU_ECHO2_12H(LineComm.SendBuf, 0xF1, 0, 19);
        }
        else if (Idx == 1)
        {
          Idx = 2;
          LineComm.SndCnt = PackOU_ECHO2_12H(LineComm.SendBuf, 0xF1, 19, 19);
        }
        else
        {
          Idx = 0;
          LineComm.SndCnt = PackOU_ECHO2_12H(LineComm.SendBuf, 0xF1, 38, 17);
        }

        i = GetCRC16(&LineComm.SendBuf[1], LineComm.SendBuf[4] - 3);
        LineComm.SendBuf[LineComm.SendBuf[4] - 2] = (u8)(i >> 8);
        LineComm.SendBuf[LineComm.SendBuf[4] - 1] = (u8)i;
        NeedResponse = 1;
      }
      break;
    case MS_SLV_ECHO_B2:
      if (pBuf[2] == 0x80)
      {
        NeedResponse = 1;
        LineComm.SndCnt = PackIU_ECHO02_04H(LineComm.SendBuf, pBuf[2]);
      }
      else
        NeedResponse = 0;
      break;
    case MS_SLV_ECHO_B3:
      if (pBuf[2] == 0x80 || pBuf[2] == 0x81)
      {
        NeedResponse = 1;
        NeedResponseParam = 1;
        LineComm.SendBuf[5] = pBuf[5]; //Idx-H
        LineComm.SendBuf[6] = pBuf[6]; //Idx-L
        LineComm.SendBuf[7] = pBuf[7]; //Length
        LineComm.SndCnt = PackIU_ECHO02_03H(LineComm.SendBuf, pBuf[2]);
      }
      else
        NeedResponse = 0;
      break;
    case MS_SLV_ECHO_B9:
      if (pBuf[2] == 0x80 || pBuf[2] == 0x81)
      {
        HuiDaCtrlUpdata();
        NeedResponse = 1;
        NeedResponseReadOnlyParam = 1;
        LineComm.SendBuf[5] = pBuf[5]; //Idx-H
        LineComm.SendBuf[6] = pBuf[6]; //Idx-L
        LineComm.SendBuf[7] = pBuf[7]; //Length
        LineComm.SndCnt = PackIU_ECHOD6_06H(LineComm.SendBuf, pBuf[2]);
      }
      else
        NeedResponse = 0;
      break;
    case MS_SLV_ESET_B6:
      if (pBuf[2] == 0x80 || pBuf[2] == 0x81)
      {
        NeedResponse = 1;
        UnPack_EE_Set_B6H(pBuf);
        LineComm.SendBuf[5] = pBuf[5]; //Idx-H
        LineComm.SendBuf[6] = pBuf[6]; //Idx-L
        LineComm.SendBuf[7] = pBuf[7]; //Length
        LineComm.SndCnt = PackIU_ECHOB6_03H(LineComm.SendBuf, pBuf[2]);
      }
      else
        NeedResponse = 0;
      break;
    case IDU_CMD_C2:
      break; 
    default:
      break;  //none operation
  }
}

s8 LineCommFrameCRCCheck(u8 *buf, u8 rcvCnt)
{
  s8 offset = 0;
  u8 i = 0;
  u16 crcData = 0;

  if (rcvCnt > 0x35)
    return -1;

  while (buf[offset] != 0x7E && (rcvCnt - offset) > 5)
  {
    offset++;
  }

  if (rcvCnt - offset < 7)
    return -1;

  if (buf[offset + 1] == 1)
  {
    i = rcvCnt - offset;
    crcData = GetCRC16(&buf[offset], i - 2);
  }
  else
  {
    i = *(buf + offset + 4); /* 长度 */
    crcData = GetCRC16(&buf[offset + 1], i - 3);
  }

  if (crcData == ((u16) * (buf + offset + i - 2) << 8 | (u16) * (buf + offset + i - 1)))
  {
    CommTypeLine_RTU = 0;
    return offset;
  }
  
  return -1;
}


void LineCommProcess(void)
{
  s8 offset = 0;
  u8 *pBuf = 0;
  static u16 LineCommErrCnt = 0;
  static u16 Tick = 0;

  if (LineComm.Status == COM_IDLE1)
  {
    R_UART0_Stop();
    LineCommReg();
    LineCommInit();
    R_UART0_Start();
    LineComm.Status = COM_INIT1;
  }
  else if (LineComm.Status == COM_INIT1)
  {
    //R_UART0_Create();
    Uart2RcvEn();
    LineComm.Status = REV1;
    LineComm.TimerMs = 0;
    LineComm.RcvCnt = 0;
    LineComm.SndIdx = 0;
    LineComm.RcvIdx = 0;
    LineComm.SndCnt = 0;
    LineComm.TimerMsEn = 0;
    R_UART0_Stop();
    R_UART0_Start();
  }
  else if (LineComm.Status == REV1)
  {
    if (LineComm.TimerMs >= TIMEREV)
    {
      if (LineComm.RcvCnt > 0)
      {
        LineComm.Status = PROCESS1;
      }
      else if (LineComm.RcvCnt == 0)
      {
        LineComm.TimerMs = 0;
        LineComm.TimerMsEn = 0;
        LineComm.Status = COM_INIT1;
      }
      else if (LineComm.TimerMs >= TIMEOUT)
      {
        LineComm.Status = COM_INIT1;
      }
    }
  }
  else if (LineComm.Status == PROCESS1)
  {
    //offset = CheckFanData(InOutComm.RcvBuf, InOutComm.RcvCnt);
    offset = LineCommFrameCRCCheck(LineComm.RcvBuf, LineComm.RcvCnt);
    LineComm.TimerMsEn = 0;

    if(CommTypeLine_RTU == 0)
      PCCom_FrameChkHeadCRC(LineComm.RcvBuf, LineComm.RcvCnt, 1);

    if (offset >= 0)
    {
      pBuf = LineComm.RcvBuf + offset;
      LineComm.ErrCnt = 0;
      LineCommErrCnt = 0;

      if (  (pBuf[1] >= 0xD0 && pBuf[1] <= 0xDF) //mozong
            ||  (pBuf[1] == 0xb1))
      {
        LineCommDataCheck(pBuf);
        LineComm.SndIdx = 0;

        if (NeedResponse)
        {
          LineComm.Status = BEGINSEND1;
          LineComm.TimerMsEn = 1;
          Uart2SndEn();
          NeedResponse--;
        }
        else
        {
          LineComm.Status = COM_INIT1;
        }

        LineComm.TimerMs = 0;
      }
      else if (pBuf[1] == 1 && pBuf[2] == 0xF1) //xitabaise-huida
      {
        if (DisableCmdUpdata == 1)
        {
          Tick++;
          if (Tick > 10)
          {
            Tick = 0;
            DisableCmdUpdata = 0;
          }
        }
        else
        {
          Tick = 0;
        }

        HuiDaDataCheck(pBuf);
        IdrFault.fault_LinComErr = 0;
        LineComm.SndIdx = 0;

        if (NeedResponse)
        {
          //UpdataOutdoorParam();
          LineComm.Status = BEGINSEND1;
          LineComm.TimerMsEn = 1;
          Uart2SndEn();
          NeedResponse--;
        }
        else
        {
          LineComm.Status = COM_INIT1;
        }
        LineComm.TimerMs = 0;
      }
    }
    else
    {
      LineComm.Status = COM_INIT1;
    }
  }
  else if (LineComm.Status == BEGINSEND1)
  {
    if (LineComm.TimerMs > TIMEWAIT)
    {
      if (LineComm.SndCnt == 0)
      {
        LineComm.Status = COM_INIT1;
      }
      else
      {
        LineComm.TimerMs = 0;
        //Uart_WriteToDataReg(LineComm.SendBuf[LineComm.SndIdx]);
        TXD0 = LineComm.SendBuf[LineComm.SndIdx];
        LineComm.SndIdx++;
        //Uart1SndEn();
        LineComm.Status = SEND1;
      }
    }
  }
  else if (LineComm.Status == SEND1)
  {
    if (LineComm.SndIdx >= LineComm.SndCnt - 1)
    {
      if (LineComm.TimerMs > TIMEWAIT)
      {
        LineComm.Status = COM_INIT1;
      }
    }
    else if (LineComm.TimerMs > TIMEOUT)
    {
      LineComm.Status = COM_INIT1;
    }
  }
  else
  {
    LineComm.Status = COM_IDLE1;
  }
}


void UnPack_IDU_Cmd_A0(u8 *pBuf)
{
  u8 temp;
  u16 temp16;

  if (pBuf[5] & 0x80)
  {
    if (LineCmdOnOff == 0)
    {
      FlashParam = 1;
      LineCmdOnOff = 1;
    }
  }
  else
  {
    if (LineCmdOnOff == 1)
    {
      LineCmdOnOff = 0;
      FlashParam = 1;
    }
  }

  temp = (pBuf[5] & 0x70) >> 4;

  if (temp == COOL_CMD)
  {
    if (IU.IDs[0]._TrpModeCmd != temp)
      FlashParam = 1;

    IU.IDs[0]._TrpModeCmd = COOL_CMD;
  }
  else if (temp == HEAT_CMD)
  {
    if (IU.IDs[0]._TrpModeCmd != temp)
      FlashParam = 1;

    //IU.IDs[0]._TrpModeCmd = HEAT_CMD; 
  }
  else if (temp == COOL_HEAT2_CMD)
  {
    if (OutdoorAttribute.HeatWaterType == USE_HEATWATER)
    {
      if (IU.IDs[0]._TrpModeCmd != temp)
        FlashParam = 1;
      //IU.IDs[0]._TrpModeCmd = COOL_HEAT2_CMD;  
    }
  }
  else if (temp == HEAT2_CMD)
  {
    if (OutdoorAttribute.HeatWaterType == USE_HEATWATER)
    {
      if (IU.IDs[0]._TrpModeCmd != temp)
        FlashParam = 1;
      //IU.IDs[0]._TrpModeCmd = HEAT2_CMD; 
    }
  }
  else if (temp == HEAT_HEAT2_CMD)
  {
    if (OutdoorAttribute.HeatWaterType == USE_HEATWATER)
    {
      if (IU.IDs[0]._TrpModeCmd != temp)
        FlashParam = 1;
      //IU.IDs[0]._TrpModeCmd = HEAT_HEAT2_CMD; 
    }
  }

  temp16 = (s16)((u16)((u16)(pBuf[11]) << 8) + (u16)pBuf[12]);  /* 不包括制热水 */

  if (IU.IDs[0]._TrpModeCmd != HEAT2_CMD)
  {
    if ((s16)temp16 != IU.IDs[0]._TaiCmd)
    {
      FlashParam = 1;
      IU.IDs[0]._TaiCmd = temp16;
    }
  }

  temp16 = (s16)((u16)((u16)(pBuf[13]) << 8) + (u16)pBuf[14]);
  if ((s16)temp16 != IU.IDs[0]._TtankCmd)
  {
    FlashParam = 1;
    IU.IDs[0]._TtankCmd = temp16;
  }
}


u8 PackIU_ECHO02_04H(u8 *pBuf, const u8 ID_id)
{
  u16 tmpU16 = 0;
  
  pBuf[0] = 0x7E;
  pBuf[1] = ID_id;
  pBuf[2] = 0xD1;
  pBuf[3] = 0x04;
  pBuf[4] = 25;
  pBuf[5] = 0;
  pBuf[6] = 16;
  pBuf[7] = SetPara.Para[0];
  pBuf[8] = SetPara.Para[1];
  pBuf[9] = SetPara.Para[2];
  pBuf[10] = SetPara.Para[3];
  pBuf[11] = SetPara.Para[4];
  pBuf[12] = SetPara.Para[5];
  pBuf[13] = SetPara.Para[6];
  pBuf[14] = SetPara.Para[7];
  pBuf[15] = SetPara.Para[8];
  pBuf[16] = SetPara.Para[9];
  pBuf[17] = SetPara.Para[10];
  pBuf[18] = SetPara.Para[11];
  pBuf[19] = SetPara.Para[12];
  pBuf[20] = SetPara.Para[13];
  pBuf[21] = SetPara.Para[14];
  pBuf[22] = SetPara.Para[15];
  tmpU16 = GetCRC16(&pBuf[1], 22);
  pBuf[23] = (u8)(tmpU16 >> 8);
  pBuf[24] = (u8)(tmpU16);
  return pBuf[4];
}


void SaveXKParam(u8 idx, u8 cnt)
{
  u8 i;
  u16 sum;
  for (i = 0; i < cnt; i++)
  {
    switch (idx + i)
    {
      case 0:
        //if (OpMode == MD_HEAT || RunSts.Val == RS_THERMOFF) DEF_REQ_MS =  OutdoorParam[0]; 
        if (OpMode == MD_HEAT || RunSts.Val == RS_THERMOFF) HEAT_DEF_REQ_MS =  OutdoorParam[0]; 
        break;
      case 1:
        E2Param.IndoorParamValue.HeatTeoStartTemprDiff =  OutdoorParam[1];
        SaveE2ParamFlg = 1;
        break;
      case 2:
        E2Param.IndoorParamValue.HeatTeiStartTemprDiff =  OutdoorParam[2];
        SaveE2ParamFlg = 1;
        break;
      case 3:
        E2Param.IndoorParamValue.CoolTeiStartTemprDiff =  OutdoorParam[3];
        SaveE2ParamFlg = 1;
        break;
      case 4:
        E2Param.IndoorParamValue.HeatWaterStartTemprDiff =  OutdoorParam[4];
        SaveE2ParamFlg = 1;
        break;
      case 5:
        E2Param.IndoorParamValue.CoolHeatStopTemprDiff =  OutdoorParam[5];
        SaveE2ParamFlg = 1;
        break;
      case 6:
        E2Param.IndoorParamValue.HeatWaterStopTemprDiff = OutdoorParam[6];
        SaveE2ParamFlg = 1;
        break;
      case 7:
        E2Param.IndoorParamValue.ShutOffMode =  OutdoorParam[7];
        SaveE2ParamFlg = 1;
        break;
      case 8:
        E2Param.IndoorParamValue.HeatShutOffTempr = OutdoorParam[8];
        SaveE2ParamFlg = 1;
        break;
      case 9:
        E2Param.IndoorParamValue.WaterFlowCheckDelayMin = OutdoorParam[9];
        SaveE2ParamFlg = 1;
        break;
      case 10:
        E2Param.IndoorParamValue.FpSwEnable = OutdoorParam[10];
        SaveE2ParamFlg = 1;
        break;
      case 11:
        E2Param.IndoorParamValue.HeaterEnable = OutdoorParam[11];
        SaveE2ParamFlg = 1;
        break;
      case 12:
        E2Param.IndoorParamValue.HeatStartTempr = OutdoorParam[12];
        SaveE2ParamFlg = 1;
        break;
      case 13:
        E2Param.IndoorParamValue.WaterHeaterEnable = OutdoorParam[13];
        SaveE2ParamFlg = 1;
        break;
      case 14:
        E2Param.IndoorParamValue.WaterSterilizedTempr =  OutdoorParam[14];
        SaveE2ParamFlg = 1;
        break;
      case 15:
        E2Param.IndoorParamValue.WaterSterilizedPeriod = OutdoorParam[15];
        SaveE2ParamFlg = 1;
        break;
      case 16:
        E2Param.IndoorParamValue.WaterSterilizedKeepMin =  OutdoorParam[16];
        SaveE2ParamFlg = 1;
        break;
      case 17:
        E2Param.IndoorParamValue.RunMode = OutdoorParam[17];
        SaveE2ParamFlg = 1;
        break;
      case 18:
        E2Param.IndoorParamValue.HeatInOutWaterSelect =  OutdoorParam[18];
        SaveE2ParamFlg = 1;
        break;
      case 19:
        E2Data.Variables.HeatDefrostMode = OutdoorParam[19];
        SaveE2DataFlg = 1;
        break;
      case 20:
        E2Data.Variables.InvCompID =  OutdoorParam[20];
        SaveE2DataFlg = 1;
        break;
      case 21:
        if (OutdoorParam[21] == 6)
        {
          RecoverParam();
          OutdoorParam[21] = 0;
        }
        break;
      case 22:
        E2Param.IndoorParamValue.IsAutoRestart = OutdoorParam[22];
        SaveE2ParamFlg = 1;
        break;
      case 31:
        E2Param.IndoorParamValue.ModeTypeSelect =  OutdoorParam[31];
        SaveE2ParamFlg = 1;
        break;
      case 32:
        E2Param.IndoorParamValue.PumpStopType = OutdoorParam[32];
        SaveE2ParamFlg = 1;
        break;
      case 33:
        E2Param.IndoorParamValue.COPTestIdx = OutdoorParam[33];
        break;
      case 34:
        E2Param.IndoorParamValue.CompOverloadCheckEn = OutdoorParam[34];
        SaveE2ParamFlg = 1;
        break;
      case 35:
        E2Param.IndoorParamValue.IsEvi = OutdoorParam[35];
        SaveE2ParamFlg = 1;
        break;
      case 36:
        E2Param.IndoorParamValue.CoolTwoi_DiffHigh = OutdoorParam[36];
        SaveE2ParamFlg = 1;
        break;
      case 37:
        E2Param.IndoorParamValue.HeatTwoi_DiffHigh = OutdoorParam[37];
        SaveE2ParamFlg = 1;
        break;
      case 38:
        E2Data.Variables.CoolMaxRps =  OutdoorParam[38];
        SaveE2DataFlg = 1;
        break;
      case 39:
        E2Data.Variables.HeatMaxRps =  OutdoorParam[39];
        SaveE2DataFlg = 1;
        break;
      case 40:
        E2Data.Variables.CompJumpRpsMax[0] = OutdoorParam[40];
        SaveE2DataFlg = 1;
        break;
      case 41:
        E2Data.Variables.CompJumpRpsMin[0] = OutdoorParam[41];
        SaveE2DataFlg = 1;
        break;
      case 42:
        E2Data.Variables.CompJumpRpsMax[1] = OutdoorParam[42];
        SaveE2DataFlg = 1;
        break;
      case 43:
        E2Data.Variables.CompJumpRpsMin[1] = OutdoorParam[43];
        SaveE2DataFlg = 1;
        break;
      case 44:
        E2Data.Variables.WaterOutCorrect = OutdoorParam[44];
        SaveE2DataFlg = 1;
        break;
      case 45:
        //E2Data.Variables.WaterInCorrect =  OutdoorParam[45];
        E2Data.Variables.TindoorCorrect =  OutdoorParam[45];
        SaveE2DataFlg = 1;
        break;
      case 46:
        E2Data.Variables.CoolEEVKdCrct[0] =  OutdoorParam[46];
        SaveE2DataFlg = 1;
        break;
      case 47:
        E2Data.Variables.CoolEEVKdCrct[1] =  OutdoorParam[47];
        SaveE2DataFlg = 1;
        break;
      case 48:
        E2Data.Variables.CoolEEVKdCrct[2] =  OutdoorParam[48];
        SaveE2DataFlg = 1;
        break;
      case 49:
        E2Data.Variables.CoolEEVKdCrct[3] =  OutdoorParam[49];
        SaveE2DataFlg = 1;
        break;
      case 50:
        E2Data.Variables.HeatShsHeatingForPs[0] =  OutdoorParam[50];
        SaveE2DataFlg = 1;
        break;
      case 51:
        E2Data.Variables.HeatShsHeatingForPs[1] =  OutdoorParam[51];
        SaveE2DataFlg = 1;
        break;
      case 52:
        E2Data.Variables.HeatShsHeatingForPs[2] =  OutdoorParam[52];
        SaveE2DataFlg = 1;
        break;
      case 53:
        E2Data.Variables.HeatShsHeatingForTdef[0] =  OutdoorParam[53];
        SaveE2DataFlg = 1;
        break;
      case 54:
        E2Data.Variables.HeatShsHeatingForTdef[1] =  OutdoorParam[54];
        SaveE2DataFlg = 1;
        break;
      case 55:
        E2Data.Variables.HeatShsHeatingForTdef[2] =  OutdoorParam[55];
        SaveE2DataFlg = 1;
        break;
      case 56:
        E2Data.Variables.HeatOdrPmvMin = OutdoorParam[56];
        SaveE2DataFlg = 1;
        break;
      case 57:
        E2Data.Variables.HeatOdrPmvMax = OutdoorParam[57];
        SaveE2DataFlg = 1;
        break;
      case 58:
        E2Data.Variables.HeatMinPls =  OutdoorParam[58];
        SaveE2DataFlg = 1;
        break;
      case 59:
        E2Data.Variables.HeatEEVMinPls[0] =  OutdoorParam[59];
        SaveE2DataFlg = 1;
        break;
      case 60:
        E2Data.Variables.HeatEEVMinPls[1] =  OutdoorParam[60];
        SaveE2DataFlg = 1;
        break;
      case 61:
        E2Data.Variables.HeatEEVMinPls[2] =  OutdoorParam[61];
        SaveE2DataFlg = 1;
        break;
      case 62:
        E2Data.Variables.HeatEEVMinPls[3] =  OutdoorParam[62];
        SaveE2DataFlg = 1;
        break;
      case 63:
        E2Data.Variables.HeatSeevStardPls = OutdoorParam[63];
        SaveE2DataFlg = 1;
        break;
      case 64:
        E2Data.Variables.HeatSeevStartTd =  OutdoorParam[64];
        SaveE2DataFlg = 1;
        break;
      case 65:
        E2Data.Variables.HeatSeevStopTd = OutdoorParam[65];
        SaveE2DataFlg = 1;
        break;
      case 66:
        E2Data.Variables.HeatSeevTdTarget = OutdoorParam[66];
        SaveE2DataFlg = 1;
        break;
      case 67:
        E2Data.Variables.HeatSeevMaxPls1 = OutdoorParam[67];
        SaveE2DataFlg = 1;
        break;
      case 68:
        E2Data.Variables.HeatSeevMaxPls2 = OutdoorParam[68];
        SaveE2DataFlg = 1;
        break;
      case 69:
        E2Data.Variables.HeatSeevMaxPls3 = OutdoorParam[69];
        SaveE2DataFlg = 1;
        break;
      case 70:
        E2Data.Variables.HeatSeevTdMin = OutdoorParam[70];
        SaveE2DataFlg = 1;
        break;
      case 71:
        //E2Data.Variables.DefrostCdt0SumaryMin =  OutdoorParam[71]; 
        E2Data.Variables.HeatDefrostCdt0SumaryMin =  OutdoorParam[71]; 
        SaveE2DataFlg = 1;
        break;
      case 72:
        //E2Data.Variables.DefrostCdt1SumaryMin =  OutdoorParam[72]; 
        E2Data.Variables.HeatDefrostCdt1SumaryMin =  OutdoorParam[72]; 
        SaveE2DataFlg = 1;
        break;
      case 73:
        //E2Data.Variables.DefrostCdt2SumaryMin = OutdoorParam[73]; 
        E2Data.Variables.HeatDefrostCdt2SumaryMin = OutdoorParam[73]; 
        SaveE2DataFlg = 1;
        break;
      case 74:
        //E2Data.Variables.DefrostRps = OutdoorParam[74]; 
        E2Data.Variables.HeatDefrostRps = OutdoorParam[74]; 
        SaveE2DataFlg = 1;
        break;
      case 75:
        //E2Data.Variables.DefrostEevPls = OutdoorParam[75]; 
        E2Data.Variables.HeatDefrostEevPls = OutdoorParam[75];
        SaveE2DataFlg = 1;
        break;
      case 76:
        //E2Data.Variables.DefrostQutTdef[0] = OutdoorParam[76]; 
        E2Data.Variables.HeatDefrostQutTdef[0] = OutdoorParam[76]; 
        SaveE2DataFlg = 1;
        break;
      case 77:
        //E2Data.Variables.DefrostQutTdef[1] = OutdoorParam[77]; 
        E2Data.Variables.HeatDefrostQutTdef[1] = OutdoorParam[77]; 
        SaveE2DataFlg = 1;
        break;
      case 78:
        //E2Data.Variables.DefrostEnterTdef = OutdoorParam[78]; 
        E2Data.Variables.HeatDefrostEnterTdef = OutdoorParam[78];
        SaveE2DataFlg = 1;
        break;
      case 79:
        E2Param.IndoorParamValue.PumpStopMini = OutdoorParam[79];
        SaveE2ParamFlg = 1;
        break;
      //case 80: E2Param.IndoorParamValue.OpenSeevTao = OutdoorParam[80]; SaveE2ParamFlg = 1; break;
      case 81:
        E2Data.Variables.UpFanSpeed[6] = OutdoorParam[81];
        SaveE2DataFlg = 1;
        break;
      case 82:
        E2Data.Variables.DownFanSpeed[6] =  OutdoorParam[82];
        SaveE2DataFlg = 1;
        break;
      case 83:
        E2Data.Variables.CoolCopSEEV[0] = OutdoorParam[83];
        SaveE2DataFlg = 1;
        break;
      case 84:
        E2Data.Variables.CoolCopRps[1] = OutdoorParam[84];
        SaveE2DataFlg = 1;
        break;
      case 85:
        E2Data.Variables.CoolCopEEV[1] = OutdoorParam[85];
        SaveE2DataFlg = 1;
        break;
      case 86:
        E2Data.Variables.CoolCopSEEV[1] = OutdoorParam[86];
        SaveE2DataFlg = 1;
        break;
      case 87:
        E2Data.Variables.CoolCopRps[2] = OutdoorParam[87];
        SaveE2DataFlg = 1;
        break;
      case 88:
        E2Data.Variables.CoolCopEEV[2] = OutdoorParam[88] ;
        SaveE2DataFlg = 1;
        break;
      case 89:
        E2Data.Variables.CoolCopSEEV[2] = OutdoorParam[89];
        SaveE2DataFlg = 1;
        break;
      case 90:
        E2Data.Variables.CoolCopRps[3] = OutdoorParam[90];
        SaveE2DataFlg = 1;
        break;
      case 91:
        E2Data.Variables.CoolCopEEV[3] = OutdoorParam[91];
        SaveE2DataFlg = 1;
        break;
      case 92:
        E2Data.Variables.CoolCopSEEV[3] = OutdoorParam[92];
        SaveE2DataFlg = 1;
        break;
      case 93:
        E2Data.Variables.HeatCopRps[0] = OutdoorParam[93];
        SaveE2DataFlg = 1;
        break;
      case 94:
        E2Data.Variables.HeatCopEEV[0] = OutdoorParam[94];
        SaveE2DataFlg = 1;
        break;
      case 95:
        E2Data.Variables.HeatCopSEEV[0] = OutdoorParam[95];
        SaveE2DataFlg = 1;
        break;
      case 96:
        E2Data.Variables.HeatCopRps[1] = OutdoorParam[96];
        SaveE2DataFlg = 1;
        break;
      case 97:
        E2Data.Variables.HeatCopEEV[1] = OutdoorParam[97];
        SaveE2DataFlg = 1;
        break;
      case 98:
        E2Data.Variables.HeatCopSEEV[1] = OutdoorParam[98];
        SaveE2DataFlg = 1;
        break;
      case 99:
        E2Data.Variables.HeatCopRps[2] = OutdoorParam[99];
        SaveE2DataFlg = 1;
        break;
      case 100:
        E2Data.Variables.HeatCopEEV[2] = OutdoorParam[100];
        SaveE2DataFlg = 1;
        break;
      case 101:
        E2Data.Variables.HeatCopSEEV[2] = OutdoorParam[101];
        SaveE2DataFlg = 1;
        break;
      case 102:
        E2Data.Variables.HeatCopRps[3] = OutdoorParam[102];
        SaveE2DataFlg = 1;
        break;
      case 103:
        E2Data.Variables.HeatCopEEV[3] = OutdoorParam[103];
        SaveE2DataFlg = 1;
        break;
      case 104:
        E2Data.Variables.HeatCopSEEV[3] = OutdoorParam[104] ;
        SaveE2DataFlg = 1;
        break;
      case 105:
        E2Data.Variables.HeatCopRps[4] = OutdoorParam[105];
        SaveE2DataFlg = 1;
        break;
      case 106:
        E2Data.Variables.HeatCopEEV[4] = OutdoorParam[106];
        SaveE2DataFlg = 1;
        break;
      case 107:
        E2Data.Variables.HeatCopSEEV[4] = OutdoorParam[107];
        SaveE2DataFlg = 1;
        break;
      case 108:
        E2Data.Variables.HeatCopRps[5] = OutdoorParam[108];
        SaveE2DataFlg = 1;
        break;
      case 109:
        E2Data.Variables.HeatCopEEV[5] = OutdoorParam[109];
        SaveE2DataFlg = 1;
        break;
      case 110:
        E2Data.Variables.HeatCopSEEV[5] = OutdoorParam[110];
        SaveE2DataFlg = 1;
        break;
      case 111:
        E2Data.Variables.HeatCopRps[6] = OutdoorParam[111];
        SaveE2DataFlg = 1;
        break;
      case 112:
        E2Data.Variables.HeatCopEEV[6] = OutdoorParam[112];
        SaveE2DataFlg = 1;
        break;
      case 113:
        E2Data.Variables.HeatCopSEEV[6] = OutdoorParam[113];
        SaveE2DataFlg = 1;
        break;
      case 114:
        E2Data.Variables.HeatCopRps[7] = OutdoorParam[114];
        SaveE2DataFlg = 1;
        break;
      case 115:
        E2Data.Variables.HeatCopEEV[7] = OutdoorParam[115];
        SaveE2DataFlg = 1;
        break;
      case 116:
        E2Data.Variables.HeatCopSEEV[7] = OutdoorParam[116];
        SaveE2DataFlg = 1;
        break;
      case 117:
        E2Data.Variables.HeatCopRps[8] = OutdoorParam[117];
        SaveE2DataFlg = 1;
        break;
      case 118:
        E2Data.Variables.HeatCopEEV[8] = OutdoorParam[118];
        SaveE2DataFlg = 1;
        break;
      case 119:
        E2Data.Variables.HeatCopSEEV[8] = OutdoorParam[119];
        SaveE2DataFlg = 1;
        break;
      case 127:
        E2Data.Variables.UseColdStart = OutdoorParam[127];
        SaveE2DataFlg = 1;
        break;
      case 128: 
        E2Data.Variables.CoolDefCompTotalOn = OutdoorParam[128];
        SaveE2ParamFlg = 1;
        break;
      case 129:
        E2Data.Variables.CoolDefA_1_TSet = OutdoorParam[129];
        SaveE2DataFlg = 1;
        break;
      case 130: 
        E2Data.Variables.CoolDefReadyRps = OutdoorParam[130];
        SaveE2DataFlg = 1;
        break;
      case 131: 
        E2Data.Variables.CoolDefRps = OutdoorParam[131];
        SaveE2DataFlg = 1;
        break;
      case 132: 
        E2Data.Variables.CoolDefMEEVPls = OutdoorParam[132];
        SaveE2DataFlg = 1;
        break;
      case 133: 
        E2Data.Variables.CoolDefExitTempr = OutdoorParam[133];
        SaveE2DataFlg = 1;
        break;
      case 134:
        E2Data.Variables.CoolDefExitTidrEm = OutdoorParam[134];
        SaveE2DataFlg = 1;
        break;
      case 135: 
        E2Data.Variables.CoolDefEndTime = OutdoorParam[135];
        SaveE2DataFlg = 1;
        break;
      default:
        break;
    }
  }
}

void UpdataParam(void)
{
  s16 temp;
  //OutdoorParam[0] = DEF_REQ_MS; 
  OutdoorParam[0] = HEAT_DEF_REQ_MS; 
  OutdoorParam[1] = E2Param.IndoorParamValue.HeatTeoStartTemprDiff;
  OutdoorParam[2] = E2Param.IndoorParamValue.HeatTeiStartTemprDiff;
  OutdoorParam[3] = E2Param.IndoorParamValue.CoolTeiStartTemprDiff;
  OutdoorParam[4] = E2Param.IndoorParamValue.HeatWaterStartTemprDiff;
  OutdoorParam[5] = E2Param.IndoorParamValue.CoolHeatStopTemprDiff;
  OutdoorParam[6] = E2Param.IndoorParamValue.HeatWaterStopTemprDiff;
  OutdoorParam[7] = E2Param.IndoorParamValue.ShutOffMode;
  OutdoorParam[8] = E2Param.IndoorParamValue.HeatShutOffTempr;
  OutdoorParam[9] = E2Param.IndoorParamValue.WaterFlowCheckDelayMin;
  OutdoorParam[10] = E2Param.IndoorParamValue.FpSwEnable;
  OutdoorParam[11] = E2Param.IndoorParamValue.HeaterEnable;
  OutdoorParam[12] = E2Param.IndoorParamValue.HeatStartTempr;
  OutdoorParam[13] = E2Param.IndoorParamValue.WaterHeaterEnable;
  OutdoorParam[14] = E2Param.IndoorParamValue.WaterSterilizedTempr;
  OutdoorParam[15] = E2Param.IndoorParamValue.WaterSterilizedPeriod;
  OutdoorParam[16] = E2Param.IndoorParamValue.WaterSterilizedKeepMin;
  OutdoorParam[17] = E2Param.IndoorParamValue.RunMode;
  OutdoorParam[18] = E2Param.IndoorParamValue.HeatInOutWaterSelect;
  OutdoorParam[19] = E2Data.Variables.HeatDefrostMode;
  OutdoorParam[20] = E2Data.Variables.InvCompID;
  OutdoorParam[22] = E2Param.IndoorParamValue.IsAutoRestart;

  //OutdoorParam[21] = (u8)(GetCurVal(&PMV2)/2);
  //OutdoorParam[22] = (u8)((XCT_GetCurVal(&INVComp) + 5)/10);

  //temp = IU.IDs[0]._Tei; 
  temp = IU.IDs[0]._Tindoor; 
  if (temp > 0)
    //OutdoorParam[23] = (u8)(IU.IDs[0]._Tei / 10); 
    OutdoorParam[23] = (u8)(IU.IDs[0]._Tindoor / 10); 
  else
    OutdoorParam[23] = 0;

#if 0  
  temp = IU.IDs[0]._Teo;
  if (temp > 0)
    OutdoorParam[24] = (u8)(IU.IDs[0]._Teo / 10);
  else
    OutdoorParam[24] = 0;
#endif
  temp = MyTindoor;
  if (temp > 0)
    OutdoorParam[24] = (u8)(MyTindoor / 10);
  else
    OutdoorParam[24] = 0;

  OutdoorParam[25] = GetLimitedState();//INVComp.ErrorRecord;
  OutdoorParam[26] = Errors.WorstCode;
  OutdoorParam[27] = IU.IDs[0]._ErrCode;

  OutdoorParam[28] = 0;
  OutdoorParam[29] = 0;
  OutdoorParam[30] = 0;
  OutdoorParam[31] = E2Param.IndoorParamValue.ModeTypeSelect;
  OutdoorParam[32] = E2Param.IndoorParamValue.PumpStopType;
  OutdoorParam[33] = E2Param.IndoorParamValue.COPTestIdx;
  OutdoorParam[34] = E2Param.IndoorParamValue.CompOverloadCheckEn;
  OutdoorParam[35] = E2Param.IndoorParamValue.IsEvi;
  OutdoorParam[36] = E2Param.IndoorParamValue.CoolTwoi_DiffHigh;
  OutdoorParam[37] = E2Param.IndoorParamValue.HeatTwoi_DiffHigh;
  OutdoorParam[38] = E2Data.Variables.CoolMaxRps;
  OutdoorParam[39] = E2Data.Variables.HeatMaxRps;
  OutdoorParam[40] = E2Data.Variables.CompJumpRpsMax[0];
  OutdoorParam[41] = E2Data.Variables.CompJumpRpsMin[0];
  OutdoorParam[42] = E2Data.Variables.CompJumpRpsMax[1];
  OutdoorParam[43] = E2Data.Variables.CompJumpRpsMin[1];
  OutdoorParam[44] = E2Data.Variables.WaterOutCorrect;
  //OutdoorParam[45] = E2Data.Variables.WaterInCorrect;
  OutdoorParam[45] = E2Data.Variables.TindoorCorrect;
  OutdoorParam[46] = E2Data.Variables.CoolEEVKdCrct[0];
  OutdoorParam[47] = E2Data.Variables.CoolEEVKdCrct[1];
  OutdoorParam[48] = E2Data.Variables.CoolEEVKdCrct[2];
  OutdoorParam[49] = E2Data.Variables.CoolEEVKdCrct[3];
  OutdoorParam[50] = E2Data.Variables.HeatShsHeatingForPs[0];
  OutdoorParam[51] = E2Data.Variables.HeatShsHeatingForPs[1];
  OutdoorParam[52] = E2Data.Variables.HeatShsHeatingForPs[2];
  OutdoorParam[53] = E2Data.Variables.HeatShsHeatingForTdef[0];
  OutdoorParam[54] = E2Data.Variables.HeatShsHeatingForTdef[1];
  OutdoorParam[55] = E2Data.Variables.HeatShsHeatingForTdef[2];
  OutdoorParam[56] = E2Data.Variables.HeatOdrPmvMin;
  OutdoorParam[57] = E2Data.Variables.HeatOdrPmvMax;
  OutdoorParam[58] = E2Data.Variables.HeatMinPls;
  OutdoorParam[59] = E2Data.Variables.HeatEEVMinPls[0];
  OutdoorParam[60] = E2Data.Variables.HeatEEVMinPls[1];
  OutdoorParam[61] = E2Data.Variables.HeatEEVMinPls[2];
  OutdoorParam[62] = E2Data.Variables.HeatEEVMinPls[3];
  OutdoorParam[63] = E2Data.Variables.HeatSeevStardPls;
  OutdoorParam[64] = E2Data.Variables.HeatSeevStartTd;
  OutdoorParam[65] = E2Data.Variables.HeatSeevStopTd;
  OutdoorParam[66] = E2Data.Variables.HeatSeevTdTarget;
  OutdoorParam[67] = E2Data.Variables.HeatSeevMaxPls1;
  OutdoorParam[68] = E2Data.Variables.HeatSeevMaxPls2;
  OutdoorParam[69] = E2Data.Variables.HeatSeevMaxPls3;
  OutdoorParam[70] = E2Data.Variables.HeatSeevTdMin;
  
  //OutdoorParam[71] = E2Data.Variables.DefrostCdt0SumaryMin; 
  OutdoorParam[71] = E2Data.Variables.HeatDefrostCdt0SumaryMin; 
  //OutdoorParam[72] = E2Data.Variables.DefrostCdt1SumaryMin;
  OutdoorParam[72] = E2Data.Variables.HeatDefrostCdt1SumaryMin; 
  //OutdoorParam[73] = E2Data.Variables.DefrostCdt2SumaryMin; 
  OutdoorParam[73] = E2Data.Variables.HeatDefrostCdt2SumaryMin; 
  //OutdoorParam[74] = E2Data.Variables.DefrostRps; 
  OutdoorParam[74] = E2Data.Variables.HeatDefrostRps; 
  //OutdoorParam[75] = E2Data.Variables.DefrostEevPls; 
  OutdoorParam[75] = E2Data.Variables.HeatDefrostEevPls;
  //OutdoorParam[76] = E2Data.Variables.DefrostQutTdef[0];
  OutdoorParam[76] = E2Data.Variables.HeatDefrostQutTdef[0]; 
  //OutdoorParam[77] = E2Data.Variables.DefrostQutTdef[1]; 
  OutdoorParam[77] = E2Data.Variables.HeatDefrostQutTdef[1]; 
  //OutdoorParam[78] = E2Data.Variables.DefrostEnterTdef; 
  OutdoorParam[78] = E2Data.Variables.HeatDefrostEnterTdef; 
  
  OutdoorParam[79] = E2Param.IndoorParamValue.PumpStopMini;
  OutdoorParam[80] = 0;//E2Param.IndoorParamValue.OpenSeevTao;

  OutdoorParam[81] = E2Data.Variables.UpFanSpeed[6];
  OutdoorParam[82] = E2Data.Variables.DownFanSpeed[6];
  OutdoorParam[83] = E2Data.Variables.CoolCopSEEV[0];

  OutdoorParam[84] = E2Data.Variables.CoolCopRps[1];
  OutdoorParam[85] = E2Data.Variables.CoolCopEEV[1];
  OutdoorParam[86] = E2Data.Variables.CoolCopSEEV[1];

  OutdoorParam[87] = E2Data.Variables.CoolCopRps[2];
  OutdoorParam[88] = E2Data.Variables.CoolCopEEV[2];
  OutdoorParam[89] = E2Data.Variables.CoolCopSEEV[2];

  OutdoorParam[90] = E2Data.Variables.CoolCopRps[3];
  OutdoorParam[91] = E2Data.Variables.CoolCopEEV[3];
  OutdoorParam[92] = E2Data.Variables.CoolCopSEEV[3];

  OutdoorParam[93] = E2Data.Variables.HeatCopRps[0];
  OutdoorParam[94] = E2Data.Variables.HeatCopEEV[0];
  OutdoorParam[95] = E2Data.Variables.HeatCopSEEV[0];

  OutdoorParam[96] = E2Data.Variables.HeatCopRps[1];
  OutdoorParam[97] = E2Data.Variables.HeatCopEEV[1];
  OutdoorParam[98] = E2Data.Variables.HeatCopSEEV[1];

  OutdoorParam[99] = E2Data.Variables.HeatCopRps[2];
  OutdoorParam[100] = E2Data.Variables.HeatCopEEV[2];
  OutdoorParam[101] = E2Data.Variables.HeatCopSEEV[2];

  OutdoorParam[102] = E2Data.Variables.HeatCopRps[3];
  OutdoorParam[103] = E2Data.Variables.HeatCopEEV[3];
  OutdoorParam[104] = E2Data.Variables.HeatCopSEEV[3];

  OutdoorParam[105] = E2Data.Variables.HeatCopRps[4];
  OutdoorParam[106] = E2Data.Variables.HeatCopEEV[4];
  OutdoorParam[107] = E2Data.Variables.HeatCopSEEV[4];

  OutdoorParam[108] = E2Data.Variables.HeatCopRps[5];
  OutdoorParam[109] = E2Data.Variables.HeatCopEEV[5];
  OutdoorParam[110] = E2Data.Variables.HeatCopSEEV[5];

  OutdoorParam[111] = E2Data.Variables.HeatCopRps[6];
  OutdoorParam[112] = E2Data.Variables.HeatCopEEV[6];
  OutdoorParam[113] = E2Data.Variables.HeatCopSEEV[6];

  OutdoorParam[114] = E2Data.Variables.HeatCopRps[7];
  OutdoorParam[115] = E2Data.Variables.HeatCopEEV[7];
  OutdoorParam[116] = E2Data.Variables.HeatCopSEEV[7];

  OutdoorParam[117] = E2Data.Variables.HeatCopRps[8];
  OutdoorParam[118] = E2Data.Variables.HeatCopEEV[8];
  OutdoorParam[119] = E2Data.Variables.HeatCopSEEV[8];

  OutdoorParam[127] = E2Data.Variables.UseColdStart;

  OutdoorParam[128] = E2Data.Variables.CoolDefCompTotalOn; 
  OutdoorParam[129] = E2Data.Variables.CoolDefA_1_TSet; 
  OutdoorParam[130] = E2Data.Variables.CoolDefReadyRps; 
  OutdoorParam[131] = E2Data.Variables.CoolDefRps;
  OutdoorParam[132] = E2Data.Variables.CoolDefMEEVPls; 
  OutdoorParam[133] = E2Data.Variables.CoolDefExitTempr; 
  OutdoorParam[134] = E2Data.Variables.CoolDefExitTidrEm; 
  OutdoorParam[135] = E2Data.Variables.CoolDefEndTime; 
}

void UnPack_EE_Set_B6H(u8 *pBuf)
{
  u16 idx = 0, cnt = 0;
  idx = (u16)(pBuf[5] << 8) + (u16)pBuf[6];
  cnt = (u16)pBuf[7];

  if ((idx + cnt - 1) < PARAM_LENGTH)
  {
    //memcpy(&OutdoorParam[idx], &pBuf[8], cnt);
    ByteCpy(&OutdoorParam[idx], &pBuf[8], cnt);
  }

  SaveXKParam((u8)idx, (u8)cnt);
}


u8 PackIU_ECHOD6_03H(u8 *pBuf, const u8 ID_id)
{
  u16 idx;
  u8 i, length;

  UpdataParam();

  pBuf[0] = 0x7E;
  pBuf[1] = ID_id;
  pBuf[2] = 0xd1;
  pBuf[3] = 0x03;

  idx = ((u16)pBuf[5] << 8) + pBuf[6];
  length = pBuf[7];

  for (i = 0; i < length; i++)
  {
    pBuf[8 + i] = E2Data.Array[idx + i];
  }

  idx = GetCRC16(&pBuf[1], pBuf[4] - 3);
  pBuf[pBuf[4] - 2] = (u8)(idx >> 8);
  pBuf[pBuf[4] - 1] = (u8)(idx);
  return pBuf[4];
}


u8 PackIU_ECHO02_03H(u8 *pBuf, const u8 ID_id)
{
  u16 idx;
  u8 i;
  static u8 NowIdx;

  UpdataParam();

  pBuf[0] = 0x7E;
  pBuf[1] = ID_id;
  pBuf[2] = 0xd1;
  pBuf[3] = 0x03;
  //pBuf[4] = pBuf[7] + 10;
  if (NowIdx == 0)
  {
    idx = 0;
    pBuf[4] = 30 + 10;
    pBuf[5] = 0;
    pBuf[6] = 0;
    pBuf[7] = 30;

    for (i = 0; i < 30; i++)
    {
      pBuf[8 + i] = OutdoorParam[idx + i];
    }

    NowIdx = 1;
  }
  else if (NowIdx == 1)
  {
    idx = 30;
    pBuf[4] = 33 + 10;
    pBuf[5] = 0;
    pBuf[6] = 30;
    pBuf[7] = 33;
    for (i = 0; i < 33; i++)
    {
      pBuf[8 + i] = OutdoorParam[idx + i];
    }
    NowIdx = 2;
  }
  else if (NowIdx == 2)
  {
    idx = 63;
    pBuf[4] = 33 + 10;
    pBuf[5] = 0;
    pBuf[6] = 63;
    pBuf[7] = 33;
    for (i = 0; i < 33; i++)
    {
      pBuf[8 + i] = OutdoorParam[idx + i];
    }
    NowIdx = 3;
  }
  else if (NowIdx == 3)
  {
    idx = 96;
    pBuf[4] = 23 + 10;
    pBuf[5] = 0;
    pBuf[6] = 96;
    pBuf[7] = 23;
    for (i = 0; i < 23; i++)
    {
      pBuf[8 + i] = OutdoorParam[idx + i];
    }
    NowIdx = 0;
  }

  idx = GetCRC16(&pBuf[1], pBuf[4] - 3);
  pBuf[pBuf[4] - 2] = (u8)(idx >> 8);
  pBuf[pBuf[4] - 1] = (u8)(idx);
  return pBuf[4];
}


u8 PackIU_ECHOB6_03H(u8 *pBuf, const u8 ID_id)
{
  u16 idx;
  u8 i;
  UpdataParam();
  pBuf[0] = 0x7E;
  pBuf[1] = ID_id;
  pBuf[2] = 0xd1;
  pBuf[3] = 0x03;
  pBuf[4] = pBuf[7] + 10;

  idx = (u16)((u16)pBuf[5] << 8) + (u16)pBuf[6];

  if (idx <= 15)
  {
    for (i = 0; i < pBuf[7]; i++)
    {
      pBuf[8 + i] = OutdoorParam[idx + i] ;
    }
  }
  else if (idx >= 30 && idx <= 62)
  {
    for (i = 0; i < pBuf[7]; i++)
    {
      pBuf[8 + i] = OutdoorParam[idx + i];
    }
  }
  else
  {
    for (i = 0; i < pBuf[7]; i++)
    {
      pBuf[8 + i] = OutdoorParam[idx + i];
    }
  }

  idx = GetCRC16(&pBuf[1], pBuf[4] - 3);
  pBuf[pBuf[4] - 2] = (u8)(idx >> 8);
  pBuf[pBuf[4] - 1] = (u8)(idx);
  return pBuf[4];
}

