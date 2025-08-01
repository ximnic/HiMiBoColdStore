/******************** (C) COPYRIGHT ********************************************
* File Name          : IndoorProxy.c
* Author             : Henry.feng
* Version            : V1.0.0
* Date               : 2011-08-17
* Description        :  
* Record             : 
********************************************************************************/
#define INDOORPROXY_GLOBAL

#include "mytypedefine.h"
#include "IndoorProxy.h"
#include "OutdoorProxy.h"
#include "ErrorManager.h"
#include "MacroDefine.h"
#include "PCCom.h"
//#include "SV.h"
//#include "BitIO.h"
//#include "VarDefine.h"
#include "Sensors.h"
#include "string.h"
#include "RunStsMK.h"
//#include "Style.h"
#include "MDMake.h"
#include "CHINVCompDriver.h"
//#include "EEV_Driver.h"
//#include "WallMountedCode.h"
#include "RS_Normal.h"
//#include "EeValue.h"
#include "SysTimer.h"

#define IDCOM_ERRCNT  (50)  

u16 GetKc(void);
u16 GetKh(void);

TIUConfig IUConfig;


void IDModes_Run(TIDS * const pID)
{
  {
    ModeType Md_tmp; //enum
    
    if(RESET != pID->_IsThermoOn || RESET != pID->_TurnOnCmd) 
    { 
      switch(pID->_ModeCmd) 
      {
      case MDCMD_COOL     : 
      case MDCMD_DRY      :
      case MDCMD_HEALTHDRY: Md_tmp = MD_COOL; break;  
      case MDCMD_HEAT     :
      case MDCMD_DRYCLOTH : Md_tmp = MD_HEAT; break;
      case MDCMD_BLOW     : 
      case MDCMD_UND7     : Md_tmp = MD_IDLE; 
      case MDCMD_AUTO     : Md_tmp = MD_IDLE; break;

      default:              Md_tmp = MD_IDLE;
      }
      if (pID->_IsThermoOn != RESET && Md_tmp != OpMode && OpMode != MD_IDLE)
      {
        Md_tmp = OpMode;
      }
    }
    else
    {
      Md_tmp = MD_IDLE;
    }
    
    if (pID->_ModeCmd != MDCMD_AUTO)
      pID->_DVMode = Md_tmp;  //
  }
  
  {
    ModeType DrvMode_temp;
    
    DrvMode_temp = pID->_OpMode;

    switch(pID->_OpMode)
    {
    case MD_IDLE:
       switch(GetOpMode()) //
       {
       case MD_COOL: if(MD_COOL == pID->_DVMode) DrvMode_temp = MD_COOL; break;
       case MD_HEAT: if(MD_HEAT == pID->_DVMode) DrvMode_temp = MD_HEAT; break;
       default:      DrvMode_temp = pID->_DVMode;
       }
       break;
    case MD_COOL: if(MD_COOL != pID->_DVMode || OpModeIs(MD_HEAT)) DrvMode_temp = MD_IDLE; break;
    case MD_HEAT: if(MD_HEAT != pID->_DVMode || OpModeIs(MD_COOL)) DrvMode_temp = MD_IDLE; break;
    default:      DrvMode_temp =  MD_IDLE;
    }
    
    pID->_OpMode = DrvMode_temp;
  }
}



void IDInfoUpdate(void)
{
  //TIDS *pID;
#define UpdateID(iu_id) {pID = IU.IDs + iu_id; pID->_Tei = MyTei##iu_id; pID->_Teo = MyTeo##iu_id; pID->_PMV = XCT_GetCurVal(&LEV##iu_id);}
#undef UpdateID
}

#if SimulationIU
static void Simulation_SetIU(void) 
{
  //TIDS *pID;
  u16 i;
  
  for (i = 1; i <= 2; i++)
  { 
    IU.IDs[i]._IsThermoOn = SET;
    IU.IDs[i]._TurnOnCmd = SET;
    IU.IDs[i]._ModeCmd = MDCMD_HEAT;
    IU.IDs[i]._FanCodeCmd = FNCMD_HIGH;
    IU.IDs[i]._FanCode = 5;
    IU.IDs[i]._TaiCmd = 300;
    IU.IDs[i]._ComCnt = IDCOM_ERRCNT;
    IU.IDs[i]._Exist = SET;
    IU.IDs[i]._HP = 10;
    IU.IDs[i]._Scode = 5;
    if (0 degree == IU.IDs[i]._TaiCmd) IU.IDs[i]._TaiCmd = 24 degree;
    
    IU.IDs[i]._Tai = 20 degree;
    IU.IDs[i]._Tei = 10 degree;            //细管温度0
    IU.IDs[i]._Tem = 40 degree;            //中部温度0
    IU.IDs[i]._Teo = 12 degree;            //粗管温度0
  }
}
#endif

void IndoorProxy_Run(void)
{
  TIDS *pID;
  u8 tmpCnt          = 0;
  u8 tmpModeCoolCnt  = 0;
  u8 tmpModeHeatCnt  = 0;
  u8 tmpThonCoolCnt  = 0;
  u8 tmpThonHeatCnt  = 0;
  u8 tmpForceDefrCnt = 0;
  
  u16 tmpInstallHP   = 0;
  u16 tmpPureTherOnHP= 0;
  s16 myTemMax = 0;
  s16 myTe2Min = 50 degree;
  s32 tmpOfstTherOnHP= 0;
  
  s32 tmpTe1ave = 0, tmpTe2ave = 0, tmpTemave = 0;
  #if SimulationIU
    Simulation_SetIU();
  #endif

  //获取各个内机蒸发器入口温度、蒸发器出口温度、电子膨胀阀当前开度0
  IDInfoUpdate();
  
  for(pID = (IU.IDs + 1); pID < (IU.IDs + IDMAXCNT); pID++) 
  {   
    if (pID->_ComCnt == 0)
    {
      pID->_Exist = RESET;
    }
    
    if(pID->_Exist)
    {
      if (pID->_Tem > myTemMax)
        myTemMax = pID->_Tem;
      
      if (pID->_Tei < myTe2Min && pID->_IsThermoOn && pID->_OpMode == MD_COOL)
        myTe2Min = pID->_Tei;
      
      IDModes_Run(pID);
      
      if (pID-IU.IDs)
        tmpCnt++;
      tmpInstallHP += pID->_HP;  //安装匹数0
      
      //为什么在这里要用_DVMode??为什么不用pID->_OpMode？？0
      switch(pID->_DVMode)
      {
        case MD_IDLE:
          //在驱动模式为IDLE，如果还有能力需求，则ThonCoolCnt/ThonHeatCnt继续存在0
          if (OpMode == MD_COOL)
          {
            if (pID->_IsThermoOn) tmpThonCoolCnt++;
          }
          else if (OpMode == MD_HEAT)
          {
            if (pID->_IsThermoOn) tmpThonHeatCnt++;
          }
          break;
        case MD_COOL:
          tmpModeCoolCnt++;
          if(0 != pID->_IsThermoOn)
          {
            tmpThonCoolCnt++;
            tmpPureTherOnHP += pID->_HP;  //纯匹数0
            
            //计算修正的能力需求匹（数）-----------------
            {
            s32 tmpTai = pID->_Tai;
            if(tmpTai < 16 degree) tmpTai = 16 degree;
            tmpOfstTherOnHP += (s32)pID->_HP * 100;
            tmpOfstTherOnHP += (s32)pID->_HP * 100 * ((s32)tmpTai - (s32)27 degree) / (s32)((s32)tmpTai - (s32)GetTes()); //放大了100倍0
            }
          }
          break;
        case MD_HEAT:
        case 3:       //强制除霜，内机强制除霜标志0
          if (MD_HEAT == pID->_DVMode) 
          {
            if (pID->_TurnOnCmd)
              tmpModeHeatCnt++;
          }
          else
          {
            tmpForceDefrCnt++;  //这里是什么意思？0
          }

          if(0 != pID->_IsThermoOn)
          { 
            tmpThonHeatCnt++;
            tmpPureTherOnHP += pID->_HP;
            
            //计算修正的能力需求匹（数）-----------------
            {
            s32 tmpTai = pID->_Tai;
            if(tmpTai > 31 degree) tmpTai = 31 degree;
            tmpOfstTherOnHP += (s32)pID->_HP * 100;
            tmpOfstTherOnHP += (s32)pID->_HP * 100 * (s32)((s16)20 degree - (s16)tmpTai) / (s32)((s32)GetTes() - tmpTai); //放大了100倍0
            }
          }
          break;
        default:; //none
      }
      
      if(0 != Tick_1sec_Flg) 
      {
        pID->_OnOffTime++;
        
        {
          if (pID->_IsThermoOn == 0 && OpMode == MD_HEAT && pID->_DVMode == MD_HEAT && pID->_TurnOnCmd)
            pID->_TurnOnTime++;
          else
            pID->_TurnOnTime = 0;
        }
      }
      
      if(pID->_IsThermoOn && (pID->_DVMode == OpMode || OpMode == MD_IDLE)) {
        tmpTe1ave += (s32)pID->_Teo * pID->_HP;
        tmpTe2ave += (s32)pID->_Tei * pID->_HP;
        tmpTemave += (s32)pID->_Tem * pID->_HP;
      }
    }
  }

  IU.Cnt            = tmpCnt        ;                  // 通讯正确的内机台数0
  IU.ModeCoolCnt    = tmpModeCoolCnt;                  // 模式为制冷的内机台数0
  IU.ModeHeatCnt    = tmpModeHeatCnt;                  // 模式为制热的内机台数0
  IU.ThonCoolCnt    = tmpThonCoolCnt;                  // 模式为制冷的ThermoOn的内机台数0
  IU.ThonHeatCnt    = tmpThonHeatCnt;                  // 模式为制热的ThermoOn的内机台数0
  IU.ThermoOnCnt    = IU.ThonCoolCnt + IU.ThonHeatCnt; // 感温器ON的内机台数0
           
  IU.InstallHP      = tmpInstallHP  ;                  // 内机总匹数，单位0.1HP，包括开机和不开机的，发能力和不发能力的0
  IU.PureTherOnHP   = tmpPureTherOnHP;                 // 纯净的ThermoOn的内机总匹数，单位0.1HP，只包括发能力的0
  IU.MyTemMax       = myTemMax;
  IU.MyTe2Min       = myTe2Min;
  
  if(0 != IU.PureTherOnHP && 0 != IU.InstallHP)
  {
    if(OpMode == MD_HEAT) tmpOfstTherOnHP += ((u32)IU.InstallHP - IU.PureTherOnHP) * 12;//能力 = 开机内机总能力 + 关机内机总能力*12% 
    tmpOfstTherOnHP *= (OpModeIs(MD_COOL)) ? (u32)GetKc() : (u32)GetKh(); //*系数，已经放大100*100=10000倍0
    tmpOfstTherOnHP += 50;
    tmpOfstTherOnHP /= 100;
    IU.LoadRequireHP = (u16)(tmpOfstTherOnHP + 50) / 100;   //ThermOn能力需求匹数，总体还是10倍数0
    IU.LoadRequireRatio  = (u8)((u16)(tmpOfstTherOnHP + (u16)(IU.InstallHP >> 1)) / (u16)IU.InstallHP);  //室内机负荷率0
    
    IU.PureTherOnRatio  = (u8)((100ul * IU.PureTherOnHP + (IU.InstallHP >> 1)) / IU.InstallHP); //室内机开机率0
  }
  else
  {
    IU.LoadRequireHP = 0;
    IU.LoadRequireRatio = 0;
    IU.PureTherOnRatio = 0;
  }

  //---内机强制除霜暂时注释掉，与实际不太符合 0
  //IU.ForceDefrost = tmpForceDefrCnt ? SET : RESET; //强制除霜标志 0
  
  if(0 != IU.PureTherOnHP) {
    IU.Te1ave = (s16)tmpTe1ave / (s16)IU.PureTherOnHP;
    IU.Te2ave = (s16)tmpTe2ave / (s16)IU.PureTherOnHP;
    IU.Temave = (s16)tmpTemave / (s16)IU.PureTherOnHP;
  }
  else {
    IU.Te1ave = 0 degree;
    IU.Te2ave = 0 degree;
    IU.Temave = 0 degree;
  }

  //-----判断整机的MODE工作模式，徐永华添加0
  ModeMkRun();
}



void Unpack_ECHO1_01H(const u8 *pBuf)   //解包-室内机应答10
{
  TIDS * const pID = IU.IDs + pBuf[1];                    // pBuf[1]为源地址0

  if(pBuf[1] > 0x3F) return;
  
  //pID->_ComCnt = IsSeekingID ? IDSEEK_ERRCNT : IDCOM_ERRCNT;  //通讯计数0
  pID->_ComCnt = IDCOM_ERRCNT;
    pID->_Exist = SET;

    pID->_TurnOnCmd  = pBuf[5] & (1 << 7) ? SET : RESET;      //开关机0
  pID->_ModeCmd    = (ModeCmdType)((pBuf[5] >> 4) & 0x07);  //设定模式0
    pID->_FanCodeCmd = (FanCmdType)((pBuf[5] >> 1) & 0x07);   //风速等级命令0
  pID->_VSwingCmd  = pBuf[5] & (1 << 0) ? SET : RESET;      //竖直摆风0

  //pID->_Word0_Low8 = pBuf[6];
    pID->_TaiCmd     = (s16)(((u16)pBuf[7] << 8) | pBuf[8]);  //设定温度   0  

  pID->_IsThermoOn = pBuf[10] & (1 << 2) ? SET : RESET;     //ThermoOn Flg
  pID->_DVMode     = (ModeType)(pBuf[10] & 0x03);           //驱动模式0
}


void Unpack_ECHO2_02H(const u8 *pBuf)   //解包-室内机应答2
{
  u8 i;
  const u8 *pParVal;
  TIDS * const pID = IU.IDs + pBuf[1] + 1;                    // pBuf[1]为源地址0

  if(pBuf[1] >= 0x40) return;

    //pID->_ComCnt = IsSeekingID ? IDSEEK_ERRCNT : IDCOM_ERRCNT;  //通讯计数0
  pID->_ComCnt = IDCOM_ERRCNT;
    pID->_Exist = SET;

  pParVal = pBuf + 5;  //pBuf[5]参数索引起始号；pBuf[6]参数个数0

  for(i = 0; i < pBuf[6]; i++)
  {
    pParVal += 2;

    switch(pBuf[5] + i)
    {
    case 0: 
      pID->_TurnOnCmd   = *pParVal & (1 << 7) ? SET : RESET;      //开关机0
      pID->_ModeCmd     = (ModeCmdType)((*pParVal >> 4) & 0x07);  //设定模式0
      //pID->_VSwingCmd   = *pParVal & (1 << 0) ? SET : RESET;      //竖直摆风0
      
      pID->_FanCodeCmd = (FanCmdType)((*(pParVal + 1) >> 5) & 0x07); //风速等级命令0
      //pID->_SleepCmd = ((*(pParVal + 1) >> 4) & 0xFE)  ? SET : RESET;
      //pID->_StrongCmd = ((*(pParVal + 1) >> 3) & 0xFE)  ? SET : RESET;
      //pID->_QuietCmd =  ((*(pParVal + 1) >> 2) & 0xFE)  ? SET : RESET;
      pID->_HaveWiFi =  ((*(pParVal + 1) >> 1) & 0xFE)  ? SET : RESET;
      pID->_IsTestCmd = ((*(pParVal + 1) >> 0) & 0xFE)  ? SET : RESET;
      break;
    case 1:
      //pID->_IsWifiReset = *pParVal & (1 << 7) ? SET : RESET;
      //pID->_IsDisplay =  *pParVal & (1 << 6) ? SET : RESET;
      //pID->_HeaterCmd =  *pParVal & (1 << 5) ? SET : RESET;
      //pID->_TemprCmdType =  *pParVal & (1 << 4) ? SET : RESET;
      pID->_IsOilorDefrost = *pParVal & (1 << 3) ? SET : RESET;
      //pID->_FilterCmd = *pParVal & (1 << 2) ? SET : RESET;
      //pID->_IsHeaterEnable = *pParVal & (1 << 1) ? SET : RESET;
      //pID->_HealthCmd = *pParVal & (1 << 0) ? SET : RESET;
      
      //pID->_VSwingCmd = (*(pParVal+1) >> 5);
      //pID->_HSwingCmd = (*(pParVal+1) >> 2) & 0x07;
      //pID->_EcoType =   *(pParVal+1) & 0x03;
      break;
    case 2:
      pID->_AntiMeiCmd = *pParVal & (1 << 7) ? SET : RESET;
      pID->_CleanCmd = *pParVal & (1 << 6) ? SET : RESET;
      
      pID->_HumiCmd = (*pParVal & 0x3F) + 29;
      pID->_Humi = (*pParVal + 1) + 29;
      break;
    case 3:
      pID->_TaiCmd      = (s16)(((u16)*pParVal << 8) | *(pParVal+1));//设定温度     
      break;
    case 4:
      pID->_IsThermoOn  = *(pParVal+1) & (1 << 2) ? SET : RESET;     //ThermoOn Flg
      pID->_DVMode      = (ModeType)(*(pParVal+1) & 0x03);         //驱动模式0
      break;
    case 5:
      pID->_CopCode     = *pParVal;
      pID->_SoftVer     = *(pParVal+1);
      break;
    case 6: //pID->_Word6   = ((u16)*pParVal << 8) | *(pParVal+1); break;
      pID->_IUType      = *pParVal;               //机型0
      pID->_HP          = *(pParVal+1);             //匹数，精度0.1匹0
      break;
    case 7: 
      pID->_WCAddr      = *pParVal;               //线控地址0
      pID->_CCAddr      = *(pParVal+1);               //集中地址0
      break;//pID->_Word7   = ((u16)*pParVal << 8) | *(pParVal+1); break;
    case 8:
      break;//pID->_Word7   = ((u16)*pParVal << 8) | *(pParVal+1); break;
    case 9:
      pID->_ErrCode     = *pParVal; 
      pID->_Scode  = *(pParVal+1);
      break;
    case 10:  pID->_PMV    =       ((u16)*pParVal << 8) | *(pParVal+1) ; break; //膨胀阀当前开度0
    case 11:  break;
    case 12: pID->_Tai    = (s16)(((u16)*pParVal << 8) | *(pParVal+1)); break; //内机环境温度 0
    
    case 13: pID->_Tei    = (s16)(((u16)*pParVal << 8) | *(pParVal+1)); break; //细管温度0
    case 14: pID->_Teo    = (s16)(((u16)*pParVal << 8) | *(pParVal+1)); break; //粗管温度0
  
    case 15: pID->_Tem    = (s16)(((u16)*pParVal << 8) | *(pParVal+1)); break; //中部温度0
    case 16: pID->_SHS    = (s16)(*pParVal);                            break; //EXV目标过热度0
    case 17: pID->_SCS    = (s16)(*(pParVal+1));                        break; //EXV目标过冷度0
    case 18: break;//pID->_Word16 =       ((u16)*pParVal << 8) | *(pParVal+1) ; break;
    case 19: break;//pID->_Word17 =       ((u16)*pParVal << 8) | *(pParVal+1) ; break;
    case 20: break;//pID->_Word18 =       ((u16)*pParVal << 8) | *(pParVal+1) ; break;
    case 21: break;
    }
  }
}




static u16 GetKc(void)   //返回制冷时不同环境温度下负荷修正系数：放大100倍0
{
  #define DOT5DEGREE ((s16)(0.5 degree))
  s16 tmpTao = MyTao;
  static s16 Tao0;

  if(tmpTao >= (Tao0 + DOT5DEGREE) || tmpTao <= (Tao0 - DOT5DEGREE)) Tao0 = tmpTao; 
  
  if     (Tao0 > 43 degree) return E2Data.Variables.coolKc[0];
  else if(Tao0 > 30 degree) return E2Data.Variables.coolKc[1];
  else if(Tao0 > 24 degree) return E2Data.Variables.coolKc[2];
  else if(Tao0 > 18 degree) return E2Data.Variables.coolKc[3];
  else                      return E2Data.Variables.coolKc[4];
  #undef DOT5DEGREE
}


static u16 GetKh(void)   //返回制热时不同环境温度下负荷修正系数：放大100倍0
{
  #define DOT5DEGREE ((s16)(0.5 degree))
  s16 tmpTao = MyTao;
  static s16 Tao0;

  if(tmpTao >= (Tao0 + DOT5DEGREE) || tmpTao <= (Tao0 - DOT5DEGREE)) Tao0 = tmpTao;  
  
  if     (Tao0 >= 17 degree) return E2Data.Variables.heatKh[0];
  else if(Tao0 >= 12 degree) return E2Data.Variables.heatKh[1];
  else if(Tao0 >=  7 degree) return E2Data.Variables.heatKh[2];
  else if(Tao0 >=  0 degree) return E2Data.Variables.heatKh[3];
  else if(Tao0 >= -10 degree) return E2Data.Variables.heatKh[4];
  else                       return  E2Data.Variables.heatKh[5];
  #undef DOT5DEGREE
}



void MI_DeInitPara(TIDS * const pID)    //初始化室内机的参数为默认值0
{
  u32 tmpOffTime = 0;
  u8 tempHP = 0;
  FlagStatus turnOn = RESET;
    /* void* memset(void* dst, int ch, unsigned int size); //把dst内存中的size大小用使用ch来初始化,并返回dest指向的内存地址 */
  tmpOffTime = pID->_OnOffTime;
  tempHP = pID->_HP;
  turnOn = pID->_TurnOnCmd;
  memset(pID, 0, sizeof(TIDS));
  if (RunSts.Val >= RS_STARTUP)
  {
    pID->_OnOffTime = tmpOffTime;
  }
  pID->_TurnOnCmd = turnOn;
  pID->_HP = tempHP;
  pID->_PCCTL_ACFan_Tar = NoManualWord;
  
  pID->_DCFanSpeedCfg[0] = 92;  //高风：920 rpm
  pID->_DCFanSpeedCfg[1] = 82;  //中风：820 rpm
  pID->_DCFanSpeedCfg[2] = 62;  //低风：620 rpm
}


void RS_OnIUCtl_PMVpls(u16 ForcePls)  //运转过程对ThermoOn的室内机PMV强制控制到xx pls
{
//  if (ForcePls != 0x8000)
    IUConfig.ThermoOn_EXVForcePls = ForcePls;
}

void RS_OffIUCtl_PMVpls(u16 ForcePls) //运转过程对ThermoOff的室内机PMV强制控制到xx pls
{
//  if (ForcePls != 0x8000)
    IUConfig.ThermoOff_EXVForcePls = ForcePls;
}

void RS_CancelAllIUPMVCTL(void)        //运转过程取消所有室内机PMV控制0
{
  IUConfig.ThermoOn_EXVForcePls = 0x8000;
  IUConfig.ThermoOff_EXVForcePls = 0x8000;
}


u8 IsAllIndoorErrorAndOff(void)
{
  if (IU.ThermoOnCnt == 0)
  {
    return 1;
  }
  else
  {
    return 0;
  }
}

u8 IsIndoorOn(void)
{
  u8 i;
  u8 j = 0;
  for (i = 1; i < IDMAXCNT; i++)
  {
    if (IU.IDs[i]._IsThermoOn != 0 && IU.IDs[i]._Exist && IU.IDs[i]._Scode != 0)
    {
      j++;
    }
  }
  
  if (OpMode == MD_IDLE)
  {
    j = 0;
  }
  return j;
}



u8 IsAllPmvOff(void)
{
  u8 ret = 1;
  u8 i;
  for (i = 1; i <= 2; i++)
    if (IU.IDs[i]._PMV != 200)
    {
      ret = 0;
      break;
    }
  return ret;
}

s16 GetTe2Ave(void)
{
  s16 sum = 0;
  u8 i, cnt = 0;
  
  for (i = 0; i < IDMAXCNT; i++)
  {
    if (IU.IDs[i]._Exist && IU.IDs[i]._IsThermoOn)
    {
      if (IU.IDs[i]._Tei - IU.Te2ave < 5 degree && IU.IDs[i]._Tei - IU.Te2ave > -5 degree)
      {
        cnt++;
        sum += IU.IDs[i]._Tei;
      }
    }
  }
  
  if (cnt > 0)
  {
    sum = (s16) sum / cnt;
  }
  else
  {
    sum = 0;
  }
  
  return sum;
}


u16 GetThermoOnPmvPls(void)
{
  u8 i;
  u16 ave = 0;
  /*
  for (i = 0; i < IDMAXCNT; i++)
  {
    if (IU.IDs[i]._Exist && IU.IDs[i]._IsThermoOn)
    {
      ave += IU.IDs[i].tPmv->Current;
    }
  }
  
  if (IU.ThonHeatCnt > 0)
    return ave/IU.ThonHeatCnt;
  else
  */
    return 0;
}



DefineError(IUNumOverErr,"52-0",           //
     ERR_Owner_System,                 //
     ERR_Valid_Always,                 //
     ERR_TimerClear,                   //
     LockCount(0),LockTime(0),         //
     CheckPointCount(1)){ 90 }    //
EndErrorDefine

CheckErrorFor(IUNumOverErr)
    if (IU.Cnt == 0)
      return CheckPoint(1);
    else
      return NoCheckPoint;
EndCheckError





