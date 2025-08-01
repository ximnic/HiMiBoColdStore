/******************** (C) COPYRIGHT ********************************************
* File Name          : IndoorProxy.c
* Author             : Henry.feng
* Version            : V1.0.0
* Date               : 2011-08-17
* Description        :
* Record             :
********************************************************************************/
#define INDOORPROXY_GLOBAL
#include "r_cg_macrodriver.h"
#include "IndoorProxy.h"
#include "OutdoorProxy.h"
#include "ErrorManager.h"
#include "MacroDefine.h"
#include "PCCom.h"
#include "BitIO.h"
#include "Sensors.h"
#include "string.h"
#include "RunStsMK.h"
#include "MDMake.h"
#include "CHINVCompDriver.h"
#include "RS_Normal.h"
#include "SysTimer.h"
//#include "Modbus_Rtu.h"
#include "Dio.h"
#include "LockControl.h"
#include "IndoorErrorManager.h"
#include "LineCommDriver.h"
#include "EeValue1.h"
//#include "CoilSwControl.h"
#include "WinterDefrostCheck.h"
#include "Modbus_Rtu.h"
#include "PmvDriver.h"
#include "User_SysLock_Lg.h"
#include "OtherLoadControl.h"
#include "FuzzyProtect.h"
#include "RS_CoolDefrost.h"
#include "MiscFunc.h"
#include "PCBTest.h"

#define IDCOM_ERRCNT  (30)  //连续30次poll内机没有回信,则清除该室内机参数 0

u8 LineCmdOnOff;

//没有被调用,0
static void IDModes_Run(TIDS *const pID)
{
  //获取内机的驱动模式  _DVMode------
  {
    ModeType Md_tmp; //enum

    if((RESET != pID->_TurnOnCmd || RESET != pID->_ThermoOn))
    {
      switch(pID->_ModeCmd)
      {
        case MDCMD_COOL:
          Md_tmp = MD_COOL;
          break;
        case MDCMD_HEAT:
          Md_tmp = MD_HEAT;
          break;
        case MDCMD_HEAT2:
          Md_tmp = MD_HEAT;
          break;
        default:
          Md_tmp = MD_IDLE;
      }
    }
    else
    {
      Md_tmp = MD_IDLE;
    }

    //内机的DVMode暂时由外机自己处理  0
    pID->_DVMode = Md_tmp;

    if (WinterDefrostStatus == WIN_DERST_OUT_RUN)
      pID->_DVMode = MD_HEAT;
  }

  //获取内机的运行模式 _OpMode--------
  {
    ModeType DrvMode_temp;

    DrvMode_temp = pID->_OpMode;

    //内机当前的运行模式  与  整机的运行模式  与  内机的命令模式  三者对比  0
    switch(pID->_OpMode)
    {
      case MD_IDLE:
        switch(OpMode) //这个是整机的模式设定 0
        {
          case MD_COOL:
            if(MD_COOL == pID->_DVMode) DrvMode_temp = MD_COOL;
            break;
          case MD_HEAT:
            if(MD_HEAT == pID->_DVMode) DrvMode_temp = MD_HEAT;
            break;
          default:
            DrvMode_temp = pID->_DVMode;
        }
        break;
      case MD_COOL:
        if(MD_COOL != pID->_DVMode || OpModeIs(MD_HEAT)) DrvMode_temp = MD_IDLE;
        break;
      case MD_HEAT:
        if(MD_HEAT != pID->_DVMode || OpModeIs(MD_COOL)) DrvMode_temp = MD_IDLE;
        break;
      default:
        DrvMode_temp =  MD_IDLE;
    }

    pID->_OpMode = DrvMode_temp;
  }
}

void IndoorProxy_Run(void)
{
  u8 i = 0;
  u16 Temp = 0;
  u16 Temp2 = 0;
  s16 s16Temp = 0;
  s32 s32Temp = 0;
  static u16 u16Temp1 = 0;
  static u16 u16Temp2 = 0;
  
  //IDModes_Run(&IU.IDs[0]);
  ModeMkRun();

  if (SendCmdEnable)
  {
    DisableCmdUpdata = 1;
    SendCmdEnable = 0;

    if (*(pHoldReg) >= 1)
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

    if (*(pHoldReg + 1) == 0)
    {
      IU.IDs[0]._TrpModeCmd = COOL_HEAT2_CMD; 
      ///IU.IDs[0]._ColdStoreModeCmd = MDCMD_AUTO;
    }
    else if (*(pHoldReg + 1) == 1)
    {
      IU.IDs[0]._TrpModeCmd = COOL_CMD; 
      //IU.IDs[0]._ColdStoreModeCmd = COOL_CMD;
    }
    else if (*(pHoldReg + 1) == 2)
    {
      IU.IDs[0]._TrpModeCmd = HEAT2_CMD; 
      ///IU.IDs[0]._ColdStoreModeCmd = MDCMD_HEAT;
    }
    else if (*(pHoldReg + 1) == 3) 
    {
      IU.IDs[0]._TrpModeCmd = AUTO_CMD;
    }
    else if (*(pHoldReg + 1) == 4) 
    {
      IU.IDs[0]._TrpModeCmd = HEAT_CMD; 
      //IU.IDs[0]._ColdStoreModeCmd = HEAT_CMD;
    }
    else if (*(pHoldReg + 1) == 6)
    {
      IU.IDs[0]._TrpModeCmd = HEAT_HEAT2_CMD; 
    }
    else if (*(pHoldReg + 1) == 7) 
    {

    }

    if(IU.IDs[0]._TrpModeCmd != E2Data1.IndoorDataValue.TripleModeMem) 
    //if(IU.IDs[0]._ColdStoreModeCmd != E2Data1.IndoorDataValue.ColdStoreModeCmd) 
    {
      FlashParam = 1;
    }

    if (*(pHoldReg + 3) == 1)
    {
      *(pHoldReg + 3) = 0;
      if (OpMode == MD_HEAT)
      {
        //DEF_REQ_MS = 1; 
        HEAT_DEF_REQ_MS = 1; 
      }
      else if ( OpMode == MD_COOL )  
      {
        CoolDefrostManual = 1; 
      }
    }

    if (*(pHoldReg + 4) == 1)
    {
      *(pHoldReg + 4) = 0;
      RstAllOutdoorError();
    }

    if (*(pHoldReg + 2) != E2Data1.IndoorDataValue.CoolTemprSetMem) 
    {
      //E2Data1.IndoorDataValue.CoolTemprSetMem = (u8) * (pHoldReg + 2); 
      //E2Data1.IndoorDataValue.CoolTemprSetMem = *(pHoldReg + 2) degree; 

      s32Temp = (s16)(*(pHoldReg + 2));
      s32Temp = s32Temp degree;
      E2Data1.IndoorDataValue.CoolTemprSetMem = (u16)s32Temp;
      
      FlashParam = 1;
    }

    if (*(pHoldReg + 5) != E2Data1.IndoorDataValue.Heat1TemprSetMem)
    {
      //E2Data1.IndoorDataValue.Heat1TemprSetMem = (u8) * (pHoldReg + 5);  
      E2Data1.IndoorDataValue.Heat1TemprSetMem = *(pHoldReg + 5) degree; 
      FlashParam = 1;
    }

/* 
    if (*(pHoldReg + 6) != E2Data1.IndoorDataValue.Heat2TemprSetMem)
    {
      //E2Data1.IndoorDataValue.Heat2TemprSetMem = (u8) * (pHoldReg + 6); 
      E2Data1.IndoorDataValue.Heat2TemprSetMem = *(pHoldReg + 6) *10; 
      FlashParam = 1; 
    }
*/
    if (*(pHoldReg + 6) != E2Data1.IndoorDataValue.AutoTemprSetMem )
    {
      //E2Data1.IndoorDataValue.Heat2TemprSetMem = (u8) * (pHoldReg + 6); 
      E2Data1.IndoorDataValue.AutoTemprSetMem = *(pHoldReg + 6) degree; 
      FlashParam = 1; 
    }

    if (*(pHoldReg + 7) == 6)
    {
      *(pHoldReg + 7) = 0;
      RecoverParam();
    }
    else if (*(pHoldReg + 7) != 0)
    {
      *(pHoldReg + 7) = 0;
    }

    /* 切换模式,设定温度跟着变 */
    if ( IU.IDs[0]._TrpModeCmd == AUTO_CMD ) 
    {
      IU.IDs[0]._TaiCmd = (s16)E2Data1.IndoorDataValue.AutoTemprSetMem; 
    }
    else if (  IU.IDs[0]._TrpModeCmd == COOL_HEAT2_CMD
             ||IU.IDs[0]._TrpModeCmd == COOL_CMD)  
    //else if ( IU.IDs[0]._ColdStoreModeCmd == (u8)COOL_CMD )  
    {
      //IU.IDs[0]._TaiCmd = (s16)E2Data1.IndoorDataValue.CoolTemprSetMem * 10;  
      IU.IDs[0]._TaiCmd = (s16)E2Data1.IndoorDataValue.CoolTemprSetMem; 
    }
    else if (   IU.IDs[0]._TrpModeCmd == HEAT_HEAT2_CMD
             || IU.IDs[0]._TrpModeCmd == HEAT_CMD)
    //else if ( IU.IDs[0]._ColdStoreModeCmd == (u8)MDCMD_HEAT ) 
    {
      //IU.IDs[0]._TaiCmd = (s16)E2Data1.IndoorDataValue.Heat1TemprSetMem * 10;  
      IU.IDs[0]._TaiCmd = (s16)E2Data1.IndoorDataValue.Heat1TemprSetMem;  
    }
    else
    {
      //IU.IDs[0]._TaiCmd = (s16)E2Data1.IndoorDataValue.Heat1TemprSetMem * 10;  
      IU.IDs[0]._TaiCmd = (s16)E2Data1.IndoorDataValue.CoolTemprSetMem;  
    }

    //IU.IDs[0]._TtankCmd = (s16)((s16) * (pHoldReg + 6) * 10);   
    IU.IDs[0]._TtankCmd = (s16)((s16) *(pHoldReg + 6));
  }
  else
  {
    *(pHoldReg) = *(pInputReg);
    *(pHoldReg + 1) = IU.IDs[0]._TrpModeCmd; 
    //*(pHoldReg + 1) = IU.IDs[0]._ColdStoreModeCmd; 
    //*(pHoldReg + 1) = MDCMD_HEAT; 
    
    //*(pHoldReg + 2) = E2Data1.IndoorDataValue.CoolTemprSetMem; 
    //*(pHoldReg + 2) = E2Data1.IndoorDataValue.CoolTemprSetMem redegree;
    s16Temp = (s16)E2Data1.IndoorDataValue.CoolTemprSetMem;
    s16Temp = s16Temp redegree;
    *(pHoldReg + 2) = (u16)s16Temp;
    
    //*(pHoldReg + 2) = (u16)(-15); 
    //*(pHoldReg + 2) = (u16)IU.IDs[0]._TaiCmd; 
    //*(pHoldReg + 5) = E2Data1.IndoorDataValue.Heat1TemprSetMem;
    *(pHoldReg + 5) = E2Data1.IndoorDataValue.Heat1TemprSetMem redegree; 
    //*(pHoldReg + 6) = E2Data1.IndoorDataValue.Heat2TemprSetMem; 

    //*(pHoldReg + 6) = E2Data1.IndoorDataValue.AutoTemprSetMem redegree; 
    s16Temp = (s16)E2Data1.IndoorDataValue.AutoTemprSetMem;
    s16Temp = s16Temp redegree;
    *(pHoldReg + 6) = (u16)s16Temp;
  }

  if(ManucontralState == 1)
  {
    for (i = 20; i <= 32; i++)
    {
      *(pHoldReg + i) = 1000;
    }
  }
  
  if (CommType == 1 || (CommTypeLine_RTU == 1) && (ManucontralState == 0))
  {
    if (*(pHoldReg + 20) == 1000)
    {
      XCT_CancelManualVal(&INVComp);
    }
    else
    {
      XCT_SetManualVal(&INVComp, *(pHoldReg + 20));
    }

    if (*(pHoldReg + 21) == 1000)
    {
      SetManualVal(&PMV1, 0x8000);
    }
    else
    {
      SetManualVal(&PMV1, *(pHoldReg + 21));
    }

    if (*(pHoldReg + 22) == 1000)
    {
      SetManualVal(&PMV2, 0x8000);
    }
    else
    {
      SetManualVal(&PMV2, *(pHoldReg + 22));
    }
    if (OutdoorAttribute.FanType == ACFAN)
    {

      if (*(pHoldReg + 23) == 1000)
      {
        XCT_CancelManualVal(&OutAcFan1);
      }
      else
      {
        XCT_SetManualVal(&OutAcFan1, *(pHoldReg + 23));
      }
    }
    else
    {
      if (*(pHoldReg + 23) == 1000)
      {
        XCT_CancelManualVal(&DCFan1);
      }
      else
      {
        XCT_SetManualVal(&DCFan1, *(pHoldReg + 23));
      }

      if (*(pHoldReg + 24) == 1000)
      {
        XCT_CancelManualVal(&DCFan2);
      }
      else
      {
        XCT_SetManualVal(&DCFan2, *(pHoldReg + 24));
      }

    }
    if (*(pHoldReg + 25) == 1000)
    {
      XCT_CancelManualVal(&WV4);
    }
    else
    {
      XCT_SetManualVal(&WV4, *(pHoldReg + 25));
    }

    if (*(pHoldReg + 26) == 1000)
    {
      ///XCT_CancelManualVal(&SVA_1); 
    }
    else
    {
      ///XCT_SetManualVal(&SVA_1, *(pHoldReg + 26)); 
    } 

    if (*(pHoldReg + 27) == 1000)
    {
      ///XCT_CancelManualVal(&SVB);
    }
    else
    {
      ///XCT_SetManualVal(&SVB, *(pHoldReg + 27)); 
    }

    if (*(pHoldReg + 28) == 1000)
    {
      XCT_CancelManualVal(&CrankHeater);
    }
    else
    {
      XCT_SetManualVal(&CrankHeater, *(pHoldReg + 28));
    }

    if (*(pHoldReg + 29) == 1000)
    {
      XCT_CancelManualVal(&BtmHeater);
    }
    else
    {
      XCT_SetManualVal(&BtmHeater, *(pHoldReg + 29));
    }

    if (*(pHoldReg + 30) == 1000)
    {
      ///XCT_CancelManualVal(&Pump); 
    }
    else
    { 
      ///XCT_SetManualVal(&Pump, *(pHoldReg + 30)); 
    }

    if (*(pHoldReg + 31) == 1000)
    {
      ///XCT_CancelManualVal(&Heater); 
    }
    else
    {
      ///XCT_SetManualVal(&Heater, *(pHoldReg + 31)); 
    }

    if (*(pHoldReg + 32) == 1000)
    {
      ///XCT_CancelManualVal(&WaterHeater); 
    }
    else
    {
      ///XCT_SetManualVal(&WaterHeater, *(pHoldReg + 32)); 
    }

  }

  Temp = *(pHoldReg + 33);
  Temp2 = *(pHoldReg + 34);

  if(Temp != 0 && Temp2 != 0)
  {
    SysPreHeat.Line_Year = (u8)(Temp / 256);
    SysPreHeat.Line_Month = (u8)(Temp);

    SysPreHeat.Line_Day = (u8)(Temp2 / 256);
    SysPreHeat.Line_Hour = (u8)Temp2;

    SysPreHeat.LineStateOk = 1;
  }

  if(*(pHoldReg + 35))
  {
    if(SysPreHeat.PreHeatState >= 3)
      SysPreHeat.PreHeatState = 3;
    else if(SysPreHeat.PreHeatState == 0)
    {
      SysPreHeat.FirstPower = 1;
    }
  }

  //*(pHoldReg + 2) = E2Data1.IndoorDataValue.CoolTemprSetMem; 
  //*(pHoldReg + 2) = E2Data1.IndoorDataValue.CoolTemprSetMem redegree; 
  s16Temp = (s16)E2Data1.IndoorDataValue.CoolTemprSetMem;
  s16Temp = s16Temp redegree;
  *(pHoldReg + 2) = (u16)s16Temp;
  
  //*(pHoldReg + 5) = E2Data1.IndoorDataValue.Heat1TemprSetMem;
  *(pHoldReg + 5) = E2Data1.IndoorDataValue.Heat1TemprSetMem redegree; 
  //*(pHoldReg + 6) = E2Data1.IndoorDataValue.Heat2TemprSetMem; 
  
  //*(pHoldReg + 6) = E2Data1.IndoorDataValue.AutoTemprSetMem redegree; 
  s16Temp = (s16)E2Data1.IndoorDataValue.AutoTemprSetMem;
  s16Temp = s16Temp redegree;
  *(pHoldReg + 6) = (u16)s16Temp;
  
  //LOCK Error
  if ( SwType.SwTest )
  {
    *(pInputReg + 3) = PCBTestErr;
  }
  else if(SysLock_GetErrorLevel(&SysLockData) == 2)
  {
    *(pInputReg + 3) =  0x54;
  }
  else if (Errors.WorstCode != 0)
  {
    *(pInputReg + 3) = Errors.WorstCode;
  }
  /*
  else if(SysLock_GetErrorLevel(&SysLockData)==1)
  {
    *(pInputReg + 3) =  0x53;
  }
  */
  //else 
  //  *(pInputReg + 3) = IU.IDs[0]._ErrCode;
  else if ( IU.IDs[0]._ErrCode )
    *(pInputReg + 3) = IU.IDs[0]._ErrCode;
  else if ( GetWarningCode() ) 
    *(pInputReg + 3) = GetWarningCode(); 
  else 
    *(pInputReg + 3) = IU.IDs[0]._ErrCode;
  
  *(pInputReg + 4) = RunSts.Val;
  if ( RunStsIs(RS_COOL_DEFROST) ) 
  {
    *(pInputReg + 4) = RS_HEAT_DEFROST;
  }
  *(pInputReg + 5) = (u16)XCT_GetCurVal(&INVComp) ? 1 : 0;
  *(pInputReg + 8) = MyTao;  //MODBUS
  pInputReg[10] = MyPd;
  pInputReg[11] = MyPs;
  pInputReg[12] = MyPd_t;
  pInputReg[13] = MyPs_t;
  pInputReg[14] = MyTd;
  pInputReg[15] = MyTs;
   //pInputReg[16] = MyTdef; 
  pInputReg[16] = MyToutDef; 
  pInputReg[17] = MyTcm;
  *(pInputReg + 19) = INVComp.Cmd;
  *(pInputReg + 20) = INVComp.Current;
  if (OutdoorAttribute.FanType == ACFAN)
  {
    if(XCT_GetCurVal(&OutAcFan1))
      *(pInputReg + 21) = 1;
    else
      *(pInputReg + 21) = 0;

    if(XCT_GetCurVal(&OutAcFan2))
      *(pInputReg + 22) = 1;
    else
      *(pInputReg + 22) = 0;
  }
  else
  {
    *(pInputReg + 21) = DCFan1.Current;
    *(pInputReg + 22) = DCFan2.Current;
  }
  *(pInputReg + 23) = GetCurVal(&PMV1);
  *(pInputReg + 24) = GetCurVal(&PMV2);
  *(pInputReg + 25) = INVComp.Tempture;
  *(pInputReg + 26) = INVComp.DCCurrent;
  *(pInputReg + 27) = INVComp.DCVoltage;
  *(pInputReg + 28) = INVComp.ACCurrent;
  *(pInputReg + 29) = INVComp.ACVoltage;

  *(pInputReg + 30) = SwType.SwHp;
  *(pInputReg + 31) = SwType.SwLp;
  pInputReg[34] = XCT_IsOpened(&WV4);
  pInputReg[35] = XCT_IsOpened(&EVI);
  if(SysPreHeat.PreHeatState)
    pInputReg[36] = 2;
  else
    pInputReg[36] = XCT_IsOpened(&CrankHeater);
  pInputReg[37] = XCT_IsOpened(&BtmHeater);

  INVComp.ErrorRecord;
  
  pInputReg[42] = GetLimitedState();//INVComp.ErrorRecord;
  pInputReg[43] = (OU_SOFTWARE_RELEASE_VERSION / 16) * 10 + OU_SOFTWARE_RELEASE_VERSION % 16;

  pInputReg[49] = OutdoorAttribute.Hp;
  pInputReg[50] = SwType.SwOnOff; 
  pInputReg[51] = E2Param.IndoorParamValue.ModeTypeSelect;

/*
  pInputReg[52] = 55 degree; 
  pInputReg[53] = 16 degree;
  pInputReg[54] = 40 degree; 
  pInputReg[55] = (u16)(-40 degree);
  pInputReg[56] = pInputReg[52]; 
  pInputReg[57] = pInputReg[55]; 
*/
  s16Temp = (s16)E2Data.Variables.SetTemprMax_H;
  s16Temp *= 10;
  pInputReg[52] = (u16)s16Temp; //55 degree //制热设定温度范围上限0
  
  s16Temp = (s16)E2Data.Variables.SetTemprMin_H;
  s16Temp *= 10;
  pInputReg[53] = (u16)s16Temp; //16 degree; //制热设定温度范围下限0

  s16Temp = (s16)E2Data.Variables.SetTemprMax_C;
  s16Temp *= 10;
  pInputReg[54] = (u16)s16Temp; //40 degree; //制冷设定温度范围上限0

  s16Temp = (s16)E2Data.Variables.SetTemprMin_C;
  s16Temp *= 10;
  pInputReg[55] = (u16)s16Temp; //(u16)(-40 degree); //制冷设定温度范围下限0

  s16Temp = (s16)E2Data.Variables.SetAutoTemprMax;
  s16Temp *= 10;
  pInputReg[56] = (u16)s16Temp; //pInputReg[52]; //自动设定温度范围上限0

  s16Temp = (s16)E2Data.Variables.SetAutoTemprMin;
  s16Temp *= 10;
  pInputReg[57] = (u16)s16Temp; //pInputReg[55]; //自动设定温度范围下限0
  
  pInputReg[62] = LINE_LOGO_NO;
}

//没有被调用,0
void Unpack_ECHO2_02H(const u8 *pBuf)
{
  u8 i = 0;
  u16 temp = 0;
  const u8 *pParVal;
  TIDS *const pID = &IU.IDs[0];

  if(pBuf[1] >= 0x40) return;

  pID->_ComCnt = IDCOM_ERRCNT;
  pID->_Exist = SET;

  pParVal = pBuf + 5;  //pBuf[5]参数索引起始号；pBuf[6]参数个数  0

  for (i = 0; i < pBuf[6]; i++)
  {
    pParVal += 2;
    switch(pBuf[5] + i)
    {
      case 0:
        break;
      case 1:
        break;
      case 2:
        break;
      case 3:
        break;
      case 4:
        break;
      case 5:
        //*pParVal预留  0
        pID->_SoftVer     = *(pParVal + 1);
        break;
      case 6:
        pID->_IUType      = *pParVal;               //机型  0
        pID->_IUTerminal  = *(pParVal + 1);         //水机末端  0
        break;
      case 7:
        break;
      case 8:
        pID->_WaterFlowSw =  (*pParVal & 0x80) ? SET : RESET;
        break;
      case 9:
        break;
      case 10:
        break; //膨胀阀当前开度 0
      case 11:
        pID->_Tai    = (s16)(((u16) * pParVal << 8) | *(pParVal + 1));
        *(pInputReg + 9) = pID->_Tai;
        break;
      case 12:
        pID->_Ttank  = (s16)(((u16) * pParVal << 8) | *(pParVal + 1));
        break; //水箱温度 0
      //case 13: pID->_Tei    = (s16)(((u16)*pParVal << 8) | *(pParVal+1));  *(pInputReg + 6) = pID->_Tei; break; //回水温度 0
      case 13:
        pID->_Tindoor    = (s16)(((u16) * pParVal << 8) | *(pParVal + 1));
        *(pInputReg + 6) = pID->_Tindoor;
        break; //回水温度 ,0
      case 14:
        pID->_Teo    = (s16)(((u16) * pParVal << 8) | *(pParVal + 1));
        *(pInputReg + 7) = pID->_Teo;
        break; //出水温度 0
      case 15:
        pID->_Tliq   = (s16)(((u16) * pParVal << 8) | *(pParVal + 1));
        break; //液管温度 0
      case 16:
        temp = ((u16) * pParVal << 8) | *(pParVal + 1);
        pID->_TeiErrFlg = (temp & 0x01) ? SET : RESET;
        pID->_TeoErrFlg = (temp & 0x02) ? SET : RESET;
        pID->_TtankErrFlg = (temp & 0x04) ? SET : RESET;
        pID->_TliqErrFlg = (temp & 0x08) ? SET : RESET;
        pID->_CommErr = (temp & 0x10) ? SET : RESET;
        break;                                                            //EXV目标过热度 0
      case 17:
        break;                                                            //EXV目标过冷度 0
      case 18:
        break;
      case 19:
        break;
      case 20:
        break;
      case 21:
        break;
    }
  }
}

u8 IsAllIndoorErrorAndOff(void)
{
  if (   IU.IDs[0]._ThermoOn == 0
      //&& (IU.IDs[0]._ErrCode > 0 || IdrFault.fault_Defrost || IdrFault.fault_TwoHigh)) 
      && (IU.IDs[0]._ErrCode > 0 || IdrFault.fault_TidrLow || IdrFault.fault_TidrEmHigh))   
    return 1;
  else
    return 0;
}

u8 IsIndoorOn(void)
{
  u8 j = 0;

  if (IU.IDs[0]._ThermoOn != 0)
  {
    j++;
  }

  if (OpMode == MD_IDLE)
  {
    j = 0;
  }

  return j;
}


