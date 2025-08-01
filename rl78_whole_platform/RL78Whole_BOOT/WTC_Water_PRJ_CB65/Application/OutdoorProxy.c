/******************** (C) COPYRIGHT ********************************************
* File Name          : OutdoorProxy.c
* Author             : Henry.feng
* Version            : V1.0.0
* Date               : 2011-08-17
* Description        :
********************************************************************************/
#define OUTDOORPROXY_GLOBAL
#include "r_cg_macrodriver.h"
#include "OutdoorProxy.h"
#include "IndoorProxy.h"
#include "ErrorManager.h"
#include "MacroDefine.h"
#include "PCCom.h"
//#include "CompDriver.h"
//#include "SV.h"
//#include "CH.h"
#include "Sensors.h"
#include "BitIO.h"
#include "CHINVCompDriver.h"
#include "DIO.h"
#include "PmvDriver.h"
//#include "RS_OilReturn.h"
#include "MDMake.h"
#include "RunStsMk.h"
#include "RS_Normal.h"
//#include "FuzzyProtect.h"
//#include "EepromDriver.h"
#include "EeValue1.h"
#include "string.h"
#include "FuzzyProtect.h"
#include "EEV_Control.h"
//#include "Modbus_Rtu.h"
#include "LineCommDriver.h"
#include "NumProcess.h"
#include "User_SysLock_Lg.h"
#include "IndoorErrorManager.h"
#include "RunStsmk.h"
#include "RS_CoolDefrost.h"
#include "NumProcess.h"
#include "CoilSwControl.h"
#include "OtherLoadControl.h"
#include "Modbus_Rtu.h"

u32 GetComponentManualCtl(void);  //返回PC手动控制零部件标志0

OutdoorType OutdoorAttribute;
//u8 DEF_REQ_MS;
u8 HEAT_DEF_REQ_MS; 
u8 OILRET_REQ_MS;

u8 OutdoorCfgErr = 0;
s16 FormalPs = 0;
u8 PsState = 0;

void OutdoorAttributeInit(void)
{
  u8 i = 0;

  if (SwType.BswIsTrp)
    OutdoorAttribute.IsTrple = 1;
  else
    OutdoorAttribute.IsTrple = 0;
  OutdoorAttribute.IsTrple = 0;

  /*
  SW2-1:拨OFF->DCFAN; 拨ON->ACFAN
  */
  if (SwType.BswFanType == 0)
    OutdoorAttribute.FanType = DCFAN;
  else
    OutdoorAttribute.FanType = ACFAN;

  if (SwType.BswWv4Type == 1)  //SW1-2,
    OutdoorAttribute.WV4Type = WV4_ON_HEAT;
  else
    OutdoorAttribute.WV4Type = WV4_OFF_HEAT;

  if (SwType.BswRefrigerantType == 1)
    OutdoorAttribute.RefrigerantType = R32;
  else
    OutdoorAttribute.RefrigerantType = R410a;

  if (SwType.BswWaterEn == 1)
    OutdoorAttribute.HeatWaterType = USE_HEATWATER;
  else
    OutdoorAttribute.HeatWaterType = NOUSE_HEATWATER;

  if (SwType.BswIsAcDblFan == 1)
    OutdoorAttribute.IsAcDblFan = 1;
  else
    OutdoorAttribute.IsAcDblFan = 0;

  OutdoorAttribute.PsType = USE_TCM;
  OutdoorAttribute.WaterModulerType = NOTSURE;

  i = ((u8)SwType.BswHP2 << 1) + (u8)SwType.BswHP3;

  switch(i)
  {
    case 0:
      OutdoorAttribute.Hp = Capacity2HP;
      OutdoorAttribute.PdType = USE_TCM;
      break;
    case 1:
      OutdoorAttribute.Hp = Capacity3HP;
      OutdoorAttribute.PdType = USE_TCM;
      break;
    case 2:
      OutdoorAttribute.Hp = Capacity5HP;
      OutdoorAttribute.PdType = USE_TCM;
      break;
    case 3:
      OutdoorAttribute.Hp = Capacity6HP;
      OutdoorAttribute.PdType = USE_TCM;
      break;
    default:
      OutdoorAttribute.Hp = Capacity3HP;
      OutdoorAttribute.PdType = USE_TCM;
      break;
  }
}


u8 PackECHO_EE_03H(u8 *pBuf)      //打包-EE ECHO
{
  u16 paracnt;
  if(EepTCB.StartIdx + EepTCB.Cnt - EepTCB.ReadingIdx > 32)
  {
    paracnt = 32;
  }
  else
  {
    paracnt = EepTCB.StartIdx + EepTCB.Cnt - EepTCB.ReadingIdx;
  }

  pBuf[ 1] = 0xF1;                    //SA
  pBuf[ 2] = 0xF1;                    //DA
  pBuf[ 3] = TYP_EE_ECHO1_03H;        //CMD

  pBuf[ 4] = (u8)paracnt + (2 + 8);       //BC

  pBuf[ 5] = (u8)((u16)EepTCB.ReadingIdx >> 8);
  pBuf[ 6] = (u8)EepTCB.ReadingIdx;
  pBuf[ 7] = (u8)paracnt;

  //memcpy(pBuf+8, (u8*)E2Data.Array+EepTCB.ReadingIdx,   paracnt);
  ByteCpy(pBuf + 8, (u8 *)E2Data.Array + EepTCB.ReadingIdx,   paracnt);
  EepTCB.ReadingIdx += paracnt;
  return pBuf[4];
}

u8 PackMS_BRDCST1_OU_A5H(u8 *pBuf)  //打包-主设备广播1室外机,返回帧长度0
{
  u8 i = 0;
  u16 tmpU16 = 0;
  u8 *pParVal = 0;

#define PAR_CNT (11)

  pBuf[1]  = 0xF1;                    //SA
  pBuf[2]  = 0xF0;                    //DA
  pBuf[3]  = TYP_MS_BRDCST1_OU_A5H;   //CMD
  pBuf[4]  = PAR_CNT * 2 + (2 + 7);   //BC

  pBuf[5]  = 200;                     //起始索引号0
  pBuf[6]  = PAR_CNT;                 //个数0
#undef PAR_CNT

  pParVal = pBuf + 5;  //pBuf[5]参数索引起始号；pBuf[6]参数个数0

  for(i = 0; i < pBuf[6]; i++)
  {
    pParVal += 2;

    switch(pBuf[5] + i)
    {
      case 200: //室外系统号、运转模式命令、部件同步控制0
        *(pParVal)   = 1;
        tmpU16   = GetOpMode() << 6;
        *(pParVal + 1) = (u8)tmpU16;
        break;
      case 205: //主控运转过程状态00
        *(pParVal)   = RunSts.Step;
        *(pParVal + 1) = GetRunSts() << 4;
        break;
      case 206: //除霜积算系数00
        *(pParVal) = DefrostRatio;
        *(pParVal + 1) = (u8)CapacityRatio;
        break;
      case 207: //回油累计时间0
        tmpU16   = (u16)TMR_GetVal(TMR_INVLessThanAHourTmr);
        *(pParVal)   = (u8)(tmpU16 >> 8);
        *(pParVal + 1) = (u8)tmpU16;
        break;
      case 208: //诊断代码0
        tmpU16   = (u16)Errors.WorstCode;
        *(pParVal)   = (u8)((u16)tmpU16 >> 8);
        *(pParVal + 1) = (u8)tmpU16;
        break;
      default:
        *(pParVal)   = 0;
        *(pParVal + 1) = 0;
    }
  }

  return pBuf[4];
}

//主设备对从设备(室内机)点播0
u8 PackTYP_MS_UNICAST_SL_55H(u8 *pBuf, const u8 slid) //打包-主设备对从设备点播,返回帧长度0
{
  pBuf[1]  = 0xF1;                    //SA
  pBuf[2]  = slid;                    //DA
  pBuf[3]  = TYP_MS_UNICAST_SL_55H;   //CMD
  pBuf[4]  = 10;            //BC

  pBuf[5]  = 0x00;
  pBuf[6]  = 0x00;
  pBuf[7] = OU_SOFTWARE_RELEASE_VERSION;

  return pBuf[4];
}

extern u8 initE2ParamArray[]; 
extern const u8 initE2ParamArrayVal_test[]; 
extern const u8 initE2ParamArrayVal[]; 
u8 PackOU_ECHO2_12H(u8 *pBuf, const u8 slid, const u8 ParStartAddr, const u8 ParCnt)    //打包-室外机应答2
{
  u8 i = 0;
  u16 tmpU16 = 0;
  u8 *pParVal = 0;
  u8 u8Tmp = 0;

  pBuf[1]  = slid;                    //SA
  pBuf[2]  = 0xF1;                    //DA
  pBuf[3]  = TYP_OU_ECHO2_12H;        //CMD
  pBuf[4]  = ParCnt * 2 + (2 + 7);    //BC

  pBuf[5]  = ParStartAddr;            //起始索引号0
  pBuf[6]  = ParCnt;                  //个数0

  pParVal = pBuf + 5;  //pBuf[5]参数索引起始号;pBuf[6]参数个数0

  for(i = 0; i < pBuf[6]; i++)
  {
    pParVal += 2;

    switch(pBuf[5] + i)
    {
      case 0:
        tmpU16   = (u16)MyPd_t;
        *(pParVal)   = (u8)(tmpU16 >> 8);
        *(pParVal + 1) = (u8)tmpU16;
        break;
      case 1:
        tmpU16   = (u16)MyPs_t;
        *(pParVal)   = (u8)(tmpU16 >> 8);
        *(pParVal + 1) = (u8)tmpU16;
        break;
      case 2:
        tmpU16   = (u16)MyTd;
        *(pParVal)   = (u8)(tmpU16 >> 8);
        *(pParVal + 1) = (u8)tmpU16;
        break;
      case 4:
        tmpU16   = MyTcm;
        *(pParVal)   = (u8)(tmpU16 >> 8);
        *(pParVal + 1) = (u8)tmpU16;
        break;
      case 5:
        tmpU16   = (u16)CoolShsKd;
        *(pParVal)   = (u8)(tmpU16 >> 8);
        *(pParVal + 1) = (u8)tmpU16;
        break;
      case 8:
        tmpU16   = (u16)MyTs;
        *(pParVal)   = (u8)(tmpU16 >> 8);
        *(pParVal + 1) = (u8)tmpU16;
        break;
      case 9:
        tmpU16   = (u16)MyTao;
        *(pParVal)   = (u8)(tmpU16 >> 8);
        *(pParVal + 1) = (u8)tmpU16;
        break;
      case 10:
        tmpU16   = (u16)MyToutDef; 
        *(pParVal)   = (u8)(tmpU16 >> 8);
        *(pParVal + 1) = (u8)tmpU16;
        break;
      case 11:
        tmpU16   = (u16)TempSetTCB.LimitedVal * 10;
        *(pParVal)   = (u8)(tmpU16 >> 8);
        *(pParVal + 1) = (u8)tmpU16;
        break;
      case 12:
        tmpU16   = (u16)INVComp.Tempture;  //模块温度0
        *(pParVal)   = (u8)(tmpU16 >> 8);
        *(pParVal + 1) = (u8)tmpU16;
        break;
      case 14:
        tmpU16   = INVComp.DCCurrent;
        *(pParVal)   = (u8)(tmpU16 >> 8);
        *(pParVal + 1) = (u8)tmpU16;
        break;
      case 15:
        tmpU16   = INVComp.ACCurrent;//INVComp1.DrvCurrent;
        *(pParVal)   = (u8)(tmpU16 >> 8);
        *(pParVal + 1) = (u8)tmpU16;
        break;
      case 16:
        tmpU16   = INVComp.DCVoltage;
        *(pParVal)   = (u8)(tmpU16 >> 8);
        *(pParVal + 1) = (u8)tmpU16;
        break;
      case 17:
        tmpU16   = INVComp.ACVoltage;
        *(pParVal)   = (u8)(tmpU16 >> 8);
        *(pParVal + 1) = (u8)tmpU16;
        break;
      case 20:
        tmpU16   = (u16)XCT_GetCurVal(&INVComp);
        *(pParVal)   = (u8)(tmpU16 >> 8);
        *(pParVal + 1) = (u8)tmpU16;
        break;
      case 23:
        if (OutdoorAttribute.FanType == ACFAN)
        {
          if(XCT_GetCurVal(&OutAcFan1))
            tmpU16 = 1;
          else
            tmpU16 = 0;
        }
        else
        {
          tmpU16   = XCT_GetCurVal(&DCFan1);  //FAN

        }
        *(pParVal)   = (u8)(tmpU16 >> 8);
        *(pParVal + 1) = (u8)tmpU16;
        break;
      case 24:
        if (OutdoorAttribute.FanType == ACFAN)
        {
          if(XCT_GetCurVal(&OutAcFan2))
            tmpU16 = 1;
          else
            tmpU16 = 0;
        }
        else
        {
          tmpU16   = XCT_GetCurVal(&DCFan2); //FAN
        }
        *(pParVal)   = (u8)(tmpU16 >> 8);
        *(pParVal + 1) = (u8)tmpU16;
        break;
      case 25:
        tmpU16   = (u16)GetCurVal(&PMV1);
        *(pParVal)   = (u8)(tmpU16 >> 8);
        *(pParVal + 1) = (u8)tmpU16;
        break;
      case 26:
        tmpU16   = (u16)GetCurVal(&PMV2);
        *(pParVal) = (u8)(tmpU16 >> 8);
        *(pParVal + 1) = (u8)tmpU16;
        break;
      case 27:
        tmpU16 = 0;
        *(pParVal)   = (u8)(tmpU16 >> 8);
        *(pParVal + 1) = (u8)tmpU16;
        break;
      case 28:
        *(pParVal) = 0;
        tmpU16   = 0;
        if(XCT_IsOpened(&WV4))  tmpU16 |= 1 << 0; //SV0
        if(XCT_IsOpened(&EVI))  tmpU16 |= 1 << 2; //SV2
        *(pParVal + 1) = (u8)tmpU16;
        break;
      case 29:
        tmpU16   = 0;
        if(SwType.SwHp) tmpU16 |= 1 << 0; //bit8：  高压开关1接通为1,断开为0
        if(SwType.SwLp) tmpU16 |= 1 << 3; //bit11： 低压开关接通为1,断开为0

        *(pParVal)   = (u8)tmpU16;

        tmpU16   = 0;
        if(XCT_GetCurVal(&CrankHeater))       tmpU16 |= 1 << 0; //CHi(CH1)
        if(XCT_GetCurVal(&BtmHeater))       tmpU16 |= 1 << 1; //CH1(CH2)
        if(GetComponentManualCtl())   tmpU16 |= 1 << 7; //PC控制标志0
        *(pParVal + 1) = (u8)tmpU16;
        break;
      case 30:
        *(pParVal)   = ((u8)GetOpMode() & 0x03) << 6;
        *(pParVal + 1) = ((u8)0 & 0x0f) << 4;
        break;
      case 32:
        *(pParVal) = RunSts.Step;
        //*(pParVal + 1) = RunSts.Val << 4; 
        if ( RunStsIs(RS_COOL_DEFROST) )  
        {
          *(pParVal + 1) = (u8)RS_HEAT_DEFROST << 4;
        }
        else
        {
          *(pParVal + 1) = GetRunSts() << 4;
        }
        break;
      case 33:
        tmpU16   = INVComp_GetCommVal(&INVComp);
        *(pParVal)   = (u8)(tmpU16 >> 8);
        *(pParVal + 1) = (u8)tmpU16;
        break;
      case 36:
        tmpU16   = XCT_GetCMD(&DCFan1);
        *(pParVal)   = (u8)(tmpU16 >> 8);
        *(pParVal + 1) = (u8)tmpU16;
        break;
      case 37:
        tmpU16   = XCT_GetCMD(&DCFan2);
        *(pParVal)   = (u8)(tmpU16 >> 8);
        *(pParVal + 1) = (u8)tmpU16;
        break;
      case 39:
        tmpU16   = 0;
        *(pParVal)   = 0;
        if(LimitedFlg.PdHigh)        tmpU16 |= (u16)(1 << 0);
        if(LimitedFlg.PsLow)         tmpU16 |= (u16)(1 << 1);
        if(LimitedFlg.TdHigh)        tmpU16 |= (u16)(1 << 3);
        if(LimitedFlg.IOVLHigh)      tmpU16 |= (u16)(1 << 4);
        if(LimitedFlg.IiptHigh)      tmpU16 |= (u16)(1 << 4);
        *(pParVal + 1) = (u8)tmpU16;
        break;
      case 40:
        tmpU16  |= (u16)(EevReason & 0xf) << 12; //(u16)(LEVMethod&0x0f) << 12; //调阀原因0
        *(pParVal)   = (u8)(tmpU16 >> 8);
        *(pParVal + 1) = (u8)tmpU16;
        break;
      case 42:
        tmpU16   = (u16)(INVOnOffTime >> 16);
        *(pParVal)   = (u8)(tmpU16 >> 8);
        *(pParVal + 1) = (u8)tmpU16;
        break;
      case 43:
        tmpU16   = (u16)(INVOnOffTime);
        *(pParVal)   = (u8)(tmpU16 >> 8);
        *(pParVal + 1) = (u8)tmpU16;
        break;
      case 44:
        if(Errors.Size) 
          *(pParVal) = Errors.WorstCode;
        else if ( GetWarningCode() )  
        {
          *(pParVal) = GetWarningCode();
        }
        else 
        {
          *(pParVal) = 0;
        }
        *(pParVal + 1) = Errors.pItems[Errors.WorstIndex].Level;
        break;
      case 45:
        tmpU16   = INVComp.ErrorRecord;//INVComp1.Error.Total;

        *(pParVal)   = (u8)(tmpU16 >> 8);
        *(pParVal + 1) = (u8)tmpU16;
        break;
      case 46:     //风速等级00
        tmpU16   = GetDCFan1Level();
        *(pParVal)   = (u8)(tmpU16 >> 8);
        *(pParVal + 1) = (u8)tmpU16;
        break;
      case 47:
        *(pParVal)   = 0x40;                //低温热泵0
        *(pParVal + 1) = OutdoorAttribute.Hp; //10HP
        break;
      case 48:
        *(pParVal)   = 0;
        *(pParVal + 1) = OU_SOFTWARE_RELEASE_VERSION;
        break;
      case 49:
        *(pParVal)   = SOFTWARE_YEAR;   /* 年 */
        *(pParVal+1) = SOFTWARE_MONTH;  /* 月 */
        break;
      case 50:
        *(pParVal)   = SOFTWARE_DAY;    /* 日 */
        *(pParVal + 1) = OU_SOFTWARE_RELEASE_VERSION; //附加的版本号0
        break;
      case 53:
        *(pParVal)   = 0;
        *(pParVal + 1) = INVComp.RpsLimitorDownType;
        break;
      default:
        *(pParVal)   = 0;
        *(pParVal + 1) = 0;
    }
  }
  return pBuf[4];
}

#define GetValidVal(val, valMax) (NoManualWord == val ? NoManualWord : (val < valMax ? val : valMax))
u8 ManucontralState;

void UnpackPC_ECHO1_CAH(const u8 *pBuf)    //PC辅助测试帧0
{
  u16 parAddr;
  u16 parVal;
  if(0 == (pBuf[5] & (1 << 0))) return;

  parAddr = (u16)pBuf[6] << 8 | pBuf[7];
  parVal  = (u16)pBuf[8] << 8 | pBuf[9];
  if(parAddr == ParaOD_Component_INV1 || parAddr == ParaOD_Component_FAN1 ||
      parAddr == ParaOD_Component_FAN2 || parAddr == ParaOD_Component_SV0 ||
      parAddr == ParaOD_Component_LEVA1 || parAddr == ParaOD_Component_LEVA2 ||
      parAddr == ParaOD_Component_SV2 || parAddr == ParaOD_Component_CH1 ||
      parAddr == ParaOD_Component_CH2)
  {
    ManucontralState = 1;
  }

  switch(parAddr)
  {
    //PC控制使(失)能      PC控制值变量      控制值  控制值上限0
    case ParaOD_Component_INV1: 
      //XCT_SetManualVal(&INVComp, GetValidVal(parVal, 100 rps));break;
      XCT_SetManualVal(&INVComp, parVal);
      break;
    case ParaOD_Component_COMP1:
      break;
    case ParaOD_Component_COMP2: 
      break;
    case ParaOD_Component_FAN1:
      if(OutdoorAttribute.FanType == DCFAN)
      {
        XCT_SetManualVal(&DCFan1, (u16)parVal rpm);
      }
      else
      {
        XCT_SetManualVal(&OutAcFan1, parVal);
      }
      break;
    case ParaOD_Component_FAN2:
      if(OutdoorAttribute.FanType == DCFAN)
      {
        XCT_SetManualVal(&DCFan2, (u16)parVal rpm);
      }
      else
      {
        XCT_SetManualVal(&OutAcFan2, parVal);
      }
      break;
    case ParaOD_Component_SV0:
      XCT_SetManualVal(&WV4, parVal);
      break; //电磁阀SV0
    case ParaOD_Component_LEVA1      :
      SetManualVal(&PMV1, parVal);
      break;
    case ParaOD_Component_LEVA2      :
      SetManualVal(&PMV2, parVal);
      break;
    case ParaOD_Component_SV2        :
      XCT_SetManualVal(&EVI, parVal);
      break; //电磁阀SV2
    case ParaOD_Component_CH1        :
      XCT_SetManualVal(&CrankHeater, parVal);
      break; //加热带CHi
    case ParaOD_Component_CH2        :
      XCT_SetManualVal(&BtmHeater, parVal);
      break; //加热带CH1
    case ParaOD_Component_OILRET     :
      OILRET_REQ_MS = parVal != 0 ? 0x01 : 0;
      break; //回油请求0
    case ParaOD_Component_DEFST      :
      //DEF_REQ_MS = parVal != 0 ? 0x01 : 0; //强制化霜为制冷化霜,0
      CoolDefrostManual = parVal != 0 ? 0x01 : 0;
      break; //除霜请求0
    case 1081: //pmv shs
      break;
    case ParaOD_Component_CancelAll:                   //取消全部PC控制0
      XCT_CancelManualVal(&INVComp);
      //XCT_CancelManualVal(&FixComp);
      XCT_CancelManualVal(&DCFan1);
      XCT_CancelManualVal(&DCFan2);
      XCT_CancelManualVal(&WV4);
      SetManualVal(&PMV1, 0x8000);
      SetManualVal(&PMV2, 0x8000);
      //XCT_CancelManualVal(&SV1);
      XCT_CancelManualVal(&EVI);
      XCT_CancelManualVal(&OutAcFan1);
      XCT_CancelManualVal(&OutAcFan2);
      //XCT_CancelManualVal(&SV3);
      //XCT_CancelManualVal(&SV5);
      XCT_CancelManualVal(&CrankHeater);
      XCT_CancelManualVal(&BtmHeater);
      ManucontralState = 0;
  }
}


u32 GetComponentManualCtl(void)  //返回PC手动控制零部件标志0
{
  u32 tmpU32 = 0;

  if(XCT_IsManual(&WV4))  tmpU32 |= (u32)((u32)1 <<  0);
  if(XCT_IsManual(&EVI))  tmpU32 |= (u32)((u32)1 <<  2);
  if(XCT_IsManual(&INVComp))   tmpU32 |= (u32)((u32)1 << 16);
  //if(IsManual(&PMV1))      tmpU32 |= (u32)(1 << 19);
  //if(IsManual(&PMV2))      tmpU32 |= (u32)(1 << 20);
  if(XCT_IsManual(&DCFan1))    tmpU32 |= (u32)((u32)1 << 22);
  //if(XCT_IsManual(&DCFan2))  tmpU32 |= (u32)(1 << 23);
  if(XCT_IsManual(&CrankHeater))        tmpU32 |= (u32)((u32)1 << 24);
  if(XCT_IsManual(&BtmHeater))        tmpU32 |= (u32)((u32)1 << 26);
  //  if(XCT_IsManual(&CHa))        tmpU32 |= (u32)(1 << 27);

  return tmpU32;
}

void UnpackCC_ECHO1_C1H(const u8 *pBuf)   //解包-指令帧1
{
  u8 i;
  i = pBuf[13];
  //ON - OFF
  if (pBuf[6] & 0x01)
  {
    if (i >> 7)
    {
      //if (IU.IDs[0]._TurnOnCmd == 0)
      //{
      //  FlashParam = 1;
      LineCmdOnOff = 1;
      //  IU.IDs[0]._TurnOnCmd = 1;
      //}
    }
    else
    {
      //if (IU.IDs[0]._TurnOnCmd == 1)
      //{
      //  FlashParam = 1;
      LineCmdOnOff = 0;
      //  IU.IDs[0]._TurnOnCmd = 0;
      //}
    }
    //Mode
    i = (pBuf[13] >> 4) & 0x07;
    if (i == MDCMD_COOL || i == MDCMD_HEAT)
    {
      if (i != IU.IDs[0]._ModeCmd)
      {
        FlashParam = 1;
        IU.IDs[0]._ModeCmd = (ModeCmdType)i;
      }
    }

    //Temprature
    if (IU.IDs[0]._ModeCmd == MDCMD_COOL) //Lowest  10 degree
    {
      FlashParam = 1;
      IU.IDs[0]._TaiCmd = (s16)(((u16)pBuf[15] << 8) + (u16)pBuf[16]);
    }
    else if (IU.IDs[0]._ModeCmd == MDCMD_HEAT || IU.IDs[0]._ModeCmd == MDCMD_HEAT2)
    {
      FlashParam = 1;
      IU.IDs[0]._TaiCmd = (s16)(((u16)pBuf[15] << 8) + (u16)pBuf[16]);
    }
  }
}

//解包,回复发送的EEPROM应答帧0
void UnPackEE_ECHO1_B3H(const u8 *pBuf)
{
  u16 idx = 0;
  u16 cnt = 0;
  if (pBuf[1] == 0xCF)
  {
    idx = (u16)((u16)pBuf[5] << 8) | pBuf[6];  //EEPROM索引0
    cnt = (u16)((u16)pBuf[8] << 8) | pBuf[7];  //EEPROM数目0

    EepTCB.StartIdx = idx;
    EepTCB.ReadingIdx = idx;
    EepTCB.SendReq = 255;
    EepTCB.Cnt = cnt;
  }
}

void UnPackEE_ECHO1_B6H(const u8 *pBuf)
{
  u16 idx = 0;
  u16 cnt = 0;
  u8 Temp;
  if (pBuf[1] == 0xCF)
  {
    idx = (u16)((u16)pBuf[5] << 8) | pBuf[6];  //EEPROM索引0
    cnt = pBuf[7];  //EEPROM数目0

    EepTCB.StartIdx = idx;
    EepTCB.ReadingIdx = idx;
    EepTCB.Cnt = cnt;
    EepTCB.SendReq = 0;

    Temp = CheckPasswordData((u8)idx, pBuf[8]);
    if(Temp == 0)
      return ;
    if ((idx + cnt - 1) < 251)
    {
      ByteCpy((u8*)(&E2Data.Array[EepTCB.StartIdx]), (u8*)(&pBuf[8]), EepTCB.Cnt);
      //cnt = 0;
      //for (idx = 0; idx < 251; idx++)
      //{
      //  cnt += E2Data.Array[idx];
      //}
      //E2Data.Variables.ChkSum = cnt;
      EepTCB.SendReq = 255;
      SaveE2DataFlg = 1;
      //SaveE2Data();
    }
  }
}
unsigned char CheckPasswordData(unsigned char idx, unsigned char Data)
{
  static u8 Databuf[2];
  if((idx == 243) && (Data > 0 && Data < 255))
  {

    if(SysLock_GetLockState(&SysLockData) > 0)
    {
      if((Data == E2Data.Variables.password1) || (Data == SysLock_GeneralPassword1))
      {
        CheckLockData |= 0x01;
        Databuf[0] = Data;
      }

      else
      {
        CheckLockData &= ~0x01;
        Databuf[0] = Data;
      }

    }
    else
    {
      CheckLockData |= 0x01;
    }

  }
  else if((idx == 244) && (Data > 0 && Data < 255))
  {

    if(SysLock_GetLockState(&SysLockData) > 0)
    {
      if((Data == E2Data.Variables.password2) || (Data == SysLock_GeneralPassword2))
      {
        CheckLockData |= 0x02;
        Databuf[1] = Data;

      }
      else
      {
        CheckLockData &= ~0x02;
        Databuf[1] = Data;
      }

    }
    else
    {
      CheckLockData |= 0x02;
    }

  }

  //jiemishi  bixuyao laingge tongshi zhengque caineng xiugai
  if((idx == 243) || (idx == 244))
  {
    if((SysLock_GetLockState(&SysLockData) > 0) && (CheckLockData != 3))
      return 0;
    else if(Data == 0 || Data == 255)
      return 0;
    else if(CheckLockData == 3)
    {
      if(Databuf[0] == SysLock_GeneralPassword1 && Databuf[1] == SysLock_GeneralPassword2)
      {
        SaveE2DataFlg = 1;
        return 0;
      }
    }
  }

  //suo ji shengxiao shi buyunxu baocun tianshu
  if((SysLock_GetLockState(&SysLockData) > 0) && idx == 245)
  {
    return 0;
  }

  return 1;
}

