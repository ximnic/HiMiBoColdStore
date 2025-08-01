#include "r_cg_macrodriver.h"
#include "RS_Normal.h"
#include "mytypedefine.h"
#include "executor.h"
#include "indoorProxy.h"
#include "ErrorManager.h"
#include "outdoorProxy.h"
#include "IndoorProxy.h"
#include "ChInvCompDriver.h"
#include "Sensors.h"
#include "mdmake.h"
#include "systimer.h"
#include "RunStsMk.h"
#include "invcomplmtmanager.h"
#include "ErrorManager.h"
#include "EEV_Control.h"
#include "DIO.h"
#include "FuzzyProtect.h"
//#include "FanDriver.h"
#include "BitIO.h"
#include "macrodefine.h"
//#include "QuietCtrl.h"
#include "BitIO.h"
#include "EeValue1.h"
#include "ControlAlg.h"
#include "OutdoorProxy.h"
#include "CopTest.h"
//#include "RS_Defrost.h"  
#include "RS_HeatDefrost.h"  
#include "OtherLoadControl.h"
#include "CopTest.h"
#include "RS_Startup.h"
#include "RS_CoolDefrost.h"
#include "IdrFanCtrl.h"

#define  SHUTOFFRPS  (INVComp.MinRPS)

u8 DefrostRatio;
u32 DefrostTimer = 0;

u8 CapacityRatio;

static u8 needOilReturn(void);
u16 NewEnergyRps = 0x0fff;
static TTMR *TimrDefrost = TMR_NULL;

static u8 HeatDefrostCheck(void);
u8 ColdStart = 0;
u8 FirstPower_ColdCheck = 0;

void FirstPowerColdStateCheck(void)
{
  if(E2Data.Variables.UseColdStart == 0)
  {
    ColdStart = 0;
    return ;
  }
  
  if(FirstPower_ColdCheck == 0)
  {
    if(MyTao <= 5 degree)
    {
      ColdStart = 1;
    }
    else
    {
      ColdStart = 0;
    }

    FirstPower_ColdCheck = 1;
  }
}

u8 GetLimitedState(void)
{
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

  return 0;

}
void NormalColdStateCheck(void)
{
  static u16 Time1, Time2;
  static u32 ColdcheckTime = 0;
  static u8 LastColdStart = 0;

  if(E2Data.Variables.UseColdStart == 0)
  {
    ColdStart = 0;
    return ;
  }

  if(FirstPower_ColdCheck == 0)
  {
    return ;
  }

  if(ColdStart && ((IU.IDs[0]._ErrCode) || (Errors.WorstCode)))
  {
    LastColdStart = 1;
  }

  if(XCT_GetCurVal(&INVComp) == 0)
  {
    if(MyTao <= 0 degree)
    {
      if(Time1 <= 2400)
        Time1++;
      if(Time1 == 2400)
      {
        Time1 = 2401;
        Time2 = 0;
        ColdcheckTime = 1;
      }
    }
    else if(MyTao > 1 degree)
    {
      if(Time2 <= 2400)
        Time2++;

      if(Time2 == 2400)
      {
        Time2 = 2401;
        Time1 = 0;
        ColdcheckTime = 0;
        ColdStart = 0;
      }
    }
    else
    {
      Time1 = 0;
      Time2 = 0;
    }

    if((ColdcheckTime <= 144000UL) && ColdcheckTime)
      ColdcheckTime++;

    if(ColdcheckTime >= 144000UL)
      ColdStart = 1;
  }
  else
  {
    Time1 = 0;
    Time2 = 0;
    ColdcheckTime = 0;

    if(LastColdStart)
    {
      LastColdStart = 0;
      ColdStart = 1;
    }

    if(ColdStart)
    {
      if((INVOnOffTime >= 720) && XCT_GetCurVal(&INVComp))
      {
        ColdStart = 0;
        LastColdStart = 0;
      }
    }
  }
}

void RS_NormalRun(void)
{
  s16 temp = 0;
  
  if (TMR_NULL == TimrDefrost) TimrDefrost  = TMR_Get(TMR_1SEC, TMR_DIR_INC, TMR_STATE_RUNNING, 0); //获取定时器0

  //遇到故障停压缩机0
  if (Errors.Affected.System || (IsAllIndoorErrorAndOff()))
  {
    if (XCT_GetCurVal(&INVComp) != 0)
    {
      TMR_Stop(RunSts.TMR);
      TMR_SetVal(RunSts.TMR, 0);
      TMR_Stop(RunSts.TMR2);
      TMR_SetVal(RunSts.TMR2, 0);
      SetCompIncSpeed(INV_HIGH);
      XCT_SetAutoVal(&INVComp, 0);
      return;
    }
    else
    {
      XCT_SetAutoVal(&INVComp, 0);
      TMR_Stop(RunSts.TMR);
      TMR_SetVal(RunSts.TMR, 0);
      RunSts.Step = 0;
      RunSts.Val = RS_ERROROFF;
      return;
    }
  }

  //Step0: 计算内机能力需求HP0
  if (RunSts.Step == 0)
  {
    TMR_Stop(TimrDefrost);
    TMR_SetVal(TimrDefrost, 0);
    TMR_Stop(RunSts.TMR);
    TMR_Stop(RunSts.TMR2);
    TMR_SetVal(RunSts.TMR, 0);
    TMR_SetVal(RunSts.TMR2, 0);
    TMR_Start(RunSts.TMR);
    RunSts.Step = 1;
  }
  //Step1: 压机跑到所需的能力需求上0
  else if (RunSts.Step == 1)
  {
    if (MostSeriousLmt == COMP_RPS_NORMAL && !IsInvCompHoldOrFallProtect())
    {
      SetCompIncSpeed(INV_NORMAL);

      if (E2Param.IndoorParamValue.COPTestIdx)
      {
        if (IsIndoorOn() == 0)
        {
          TMR_Stop(RunSts.TMR);
          TMR_SetVal(RunSts.TMR, 0);
          TMR_Stop(RunSts.TMR2);
          TMR_SetVal(RunSts.TMR2, 0);
          RunSts.Step = 2;
        }
        else
        {
          RunCopTest();
          //if (DefrostCheck()) 
          if ( HeatDefrostCheck() ) 
          {
            RunSts.Step = 0;
            RunSts.Val = RS_HEAT_DEFROST;
            TMR_Stop(RunSts.TMR);
            TMR_SetVal(RunSts.TMR, 0);
            TMR_Stop(RunSts.TMR2);
            TMR_SetVal(RunSts.TMR2, 0);
          }
        }
      }
      else
      {
        //XCT_SetAutoVal(&INVComp, NewEnergyRps);

        //遇见关机的情况0
        if (IsIndoorOn() == 0 || TMR_GetVal(RunSts.TMR) > 5)
        {
          TMR_Stop(RunSts.TMR);
          TMR_SetVal(RunSts.TMR, 0);
          TMR_Stop(RunSts.TMR2);
          TMR_SetVal(RunSts.TMR2, 0);
          RunSts.Step = 2;
        }
      }
    }
    //出现限频保护0
    else
    {
      if (XCT_GetCurVal(&INVComp) < NewEnergyRps)
      {
        XCT_SetAutoVal(&INVComp, XCT_GetCurVal(&INVComp));
      }
      TMR_Stop(RunSts.TMR);
      TMR_SetVal(RunSts.TMR, 0);
      if (E2Param.IndoorParamValue.COPTestIdx == 0)
        RunSts.Step++;
      else if (IsIndoorOn() == 0)
      {
        TMR_Stop(RunSts.TMR);
        TMR_SetVal(RunSts.TMR, 0);
        TMR_Stop(RunSts.TMR2);
        TMR_SetVal(RunSts.TMR2, 0);
        RunSts.Step++;
      }
      else
      {
        if (OpMode == MD_HEAT || OpMode == MD_COOL)
        {
          RunCopTest();
          //if (DefrostCheck()) 
          if ( HeatDefrostCheck() ) 
          {
            RunSts.Step = 0;
            RunSts.Val = RS_HEAT_DEFROST;
            TMR_Stop(RunSts.TMR);
            TMR_SetVal(RunSts.TMR, 0);
            TMR_Stop(RunSts.TMR2);
            TMR_SetVal(RunSts.TMR2, 0);
          }
        }
        else
        {
          TMR_Stop(RunSts.TMR);
          TMR_SetVal(RunSts.TMR, 0);
          TMR_Stop(RunSts.TMR2);
          TMR_SetVal(RunSts.TMR2, 0);
          RunSts.Step++;
        }
      }
      TMR_Start(RunSts.TMR);
      SetCompIncSpeed(INV_NORMAL);
      SetCompDecSpeed(INV_NORMAL);
    }
  }
  //Step2: 压缩机正常调节,包括微调和程序切换0
  else if (RunSts.Step == 2)
  {
    /*
    * 判断是否有四通阀故障,10
    */
    /*
    if (OpMode == MD_HEAT && INVOnOffTime > 10*60)
    {
      if ( (IU.Temave < (s16)(E2Data.Variables.WV4ErrorTemave[1] - 50) degree && MyTd < 35 degree)
        || (IU.Temave < (s16)(E2Data.Variables.WV4ErrorTemave[2] - 50) degree))
        WV4ErrFlg = 1;
      else
        WV4ErrFlg = 0;
    }
    else
    {
      WV4ErrFlg = 0;
    }
    */

    /*
    *  该部分属于按照过热度调节
    *  首先判断是否满足卸载停机条件(到温停机),满足则跳到Step3
    *  再判断当前运行时间是否满足调频时机,不满足则继续等待
    *  再判断当前压缩机是否限频率,满足限频则不调节
    *  开始调频计算
    */
    if (IsIndoorOn())
    {
      if(ColdStart && EEVNeedWaitAuto && XCT_GetCurVal(&INVComp) && MostSeriousLmt == COMP_RPS_NORMAL)
      {
        TMR_SetVal(RunSts.TMR, 60);
        ColdStartINVRun();
        return ;
      }

      TMR_Start(RunSts.TMR);

      if (MostSeriousLmt == COMP_RPS_NORMAL)
      {
        if (TempSetTCB.EnablePrct && \
            ((((TMR_GetVal(RunSts.TMR) >= 60) && (ColdStart == 1)) || ((TMR_GetVal(RunSts.TMR) >= 29) && (ColdStart == 0)))))
        {
          //到温检测0
          SetCompIncSpeed(INV_NORMAL);
          SetCompDecSpeed(INV_NORMAL);
          temp = (s16)(TempSetTCB.LimitedVal + 2) / 4;

          if(temp <= 0)
            LimitedFlg.TempDiffHigh = 1;
          else
            LimitedFlg.TempDiffHigh = 0;

          ActiveOne = ACTIVE_NONE;

          //限频判断0
          if (TdHighLimitTCB.EnablePrct == 0 && (u16)TdHighLimitTCB.LimitedVal != CA_INVALID_VALUE && TdHighLimitTCB.LimitedVal >= 0)
          {
            if (temp > TdHighLimitTCB.LimitedVal)
            {
              temp = (TdHighLimitTCB.LimitedVal + 2) / 4;
              ActiveOne = CAP_TdHigh;
            }
          }
          else if (TdHighLimitTCB.EnablePrct == 1)
          {
            temp = 0;
          }

          if (PdHighLimitTCB.EnablePrct == 0 && (u16)PdHighLimitTCB.LimitedVal != CA_INVALID_VALUE && PdHighLimitTCB.LimitedVal >= 0)
          {
            if (temp > PdHighLimitTCB.LimitedVal)
            {
              temp = (PdHighLimitTCB.LimitedVal + 2) / 4;
              ActiveOne = CAP_PdHigh;
            }
          }
          else if (PdHighLimitTCB.EnablePrct)
          {
            temp = 0;
          }

          if (InvTemprLimitTCB.EnablePrct == 0 && (u16)InvTemprLimitTCB.LimitedVal != CA_INVALID_VALUE && InvTemprLimitTCB.LimitedVal >= 0)
          {
            if (temp > InvTemprLimitTCB.LimitedVal)
            {
              temp = InvTemprLimitTCB.LimitedVal;
              ActiveOne = CAP_IPMHigh;
            }
          }
          else if (InvTemprLimitTCB.EnablePrct)
          {
            temp = 0;
          }

          if (PsLowLimitTCB.EnablePrct == 0 && (u16)PsLowLimitTCB.EnablePrct != CA_INVALID_VALUE && PsLowLimitTCB.LimitedVal >= 0)
          {
            if (temp > PsLowLimitTCB.LimitedVal)
            {
              temp = (PsLowLimitTCB.LimitedVal + 2) / 4;
              ActiveOne = CAP_PsLow;
            }
          }
          else if (PsLowLimitTCB.EnablePrct)
          {
            temp = 0;
          }

          if (IptCrntHighTCB.EnablePrct == 0 && (u16)IptCrntHighTCB.LimitedVal != CA_INVALID_VALUE && IptCrntHighTCB.LimitedVal >= 0)
          {
            if (temp > IptCrntHighTCB.LimitedVal)
            {
              temp = (IptCrntHighTCB.LimitedVal + 1) / 2;
              ActiveOne = CAP_IptCrntHigh;
            }
          }

          if (InvCrntHighTCB.EnablePrct == 0 && (u16)InvCrntHighTCB.LimitedVal != CA_INVALID_VALUE && InvCrntHighTCB.LimitedVal >= 0)
          {
            if (temp > InvCrntHighTCB.LimitedVal)
            {
              temp = (InvCrntHighTCB.LimitedVal + 1) / 2;
              ActiveOne = CAP_InvCrntHigh;
            }
          }

          {
            if (temp > 6 rps) temp = 6 rps;  //每分钟最多升6HZ
          }

          //压缩机调节0
          if (IsInvCompHoldOrFallProtect())
          {
            temp += XCT_GetCurVal(&INVComp);
          }
          else
          {
            temp += INVComp.Cmd_Auto;
          }

          if (temp > INVComp.MaxRPS) temp = INVComp.MaxRPS;
          else if (temp < INVComp.MinRPS) temp = INVComp.MinRPS;

          TempSetTCB.EnablePrct = 0;
          XCT_SetAutoVal(&INVComp, temp);
          //if (ColdStart==0)
          // TMR_SetVal(RunSts.TMR, 60);
          //else
          TMR_SetVal(RunSts.TMR, 0);
        }
        //else
        //  TempSetTCB.LimitedVal = 0;
      }
      else
      {
        //TempSetTCB.LimitedVal = 0;
        TempSetTCB.EnablePrct = 0;
        TMR_SetVal(RunSts.TMR, 0);  //在限频率结束后一分钟不进行调频0
      }
    }
    else
    {
      RunSts.Step = 4;
      TMR_SetVal(RunSts.TMR, 0); //重新计时0
      TMR_Stop(RunSts.TMR);
      return;
    }

    /*
    *  判断机组是否需要进行回油运行
    *  分一类回油条件和二类回油条件
    */
    if (needOilReturn())
    {
      RunSts.Step = 0;
      RunSts.Val = RS_OILRETURN;
      TMR_Stop(RunSts.TMR);
      TMR_SetVal(RunSts.TMR, 0);
      TMR_Stop(RunSts.TMR2);
      TMR_SetVal(RunSts.TMR2, 0);
    }

    /*
    *  判断机组是否需要除霜运行
    */
    //if (DefrostCheck()) 
    if ( HeatDefrostCheck() )  
    { 
      RunSts.Step = 0;
      RunSts.Val = RS_HEAT_DEFROST;
      TMR_Stop(RunSts.TMR);
      TMR_SetVal(RunSts.TMR, 0);
      TMR_Stop(RunSts.TMR2);
      TMR_SetVal(RunSts.TMR2, 0);
    }

    if ( CoolDefrostCheck() ) /* 制冷化霜 */
    {
      RunSts.Step = 0;
      RunSts.Val = RS_COOL_DEFROST;
      TMR_Stop(RunSts.TMR);
      TMR_SetVal(RunSts.TMR, 0);
      TMR_Stop(RunSts.TMR2);
      TMR_SetVal(RunSts.TMR2, 0);
    }
    
    /*
    *  另外一个独立运作的程序：判断是否需要对排气温度进行修正,也在这里完成
    */
  }
  else if (RunSts.Step == 4)
  {
    TMR_Stop(RunSts.TMR);
    TMR_SetVal(RunSts.TMR, 0);

    if (XCT_GetCurVal(&INVComp) > 0 rps)
    {
      XCT_SetAutoVal(&INVComp, 0 rps);  //压缩机要降低至30 rps
      SetCompDecSpeed(INV_HIGH);
    }
    else
    {
      //TMR_Start(RunSts.TMR);
      //TMR_SetVal(RunSts.TMR, 8);
    }

    RunSts.Step = 5;
  }
  else if (RunSts.Step == 5)
  {
    if (INVComp.Current > 0 && GetFanLevel() == 0)
    {
      SetFanCmd(4);
      SetDCFan1Level(4);
      SetDCFan2Level(4);
    }

    //压缩机降频0
    if (    (XCT_GetCurVal(&INVComp) >  0 rps)
            &&  INVOnOffTime > 3 * 60)
    {
      TMR_Start(RunSts.TMR);
    }
    else if (XCT_GetCurVal(&INVComp) > (SHUTOFFRPS + 4 rps))
    {
      XCT_SetAutoVal(&INVComp, 0);
      SetCompDecSpeed(INV_HIGH);
    }
    else if (XCT_GetCurVal(&INVComp) == 0 rps)
    {
      TMR_Start(RunSts.TMR);
    }
    else if (XCT_GetCurVal(&INVComp) > 0 rps && INVOnOffTime > (3 * 60 + 10))
    {
      TMR_Start(RunSts.TMR);
    }

    if (TMR_GetVal(RunSts.TMR) == 10)
    {
      XCT_SetAutoVal(&INVComp, 0);
      ResetEEVToOffStep();
    }
    //else if (TMR_GetVal(RunSts.TMR) >= 35) //orig,Leo
    else if (TMR_GetVal(RunSts.TMR) >= 10+50+30) //append,Leo
    {
      SetFanCmd(0);
      SetIdrFanCmd(0); 
      SetDCFan1Level(0);
      SetDCFan2Level(0);

      XCT_SetAutoVal(&INVComp, 0);
      SetCompDecSpeed(INV_HIGH);
      TMR_Stop(RunSts.TMR);
      TMR_SetVal(RunSts.TMR, 0);
      TMR_SetVal(RunSts.TMR, 0);
      TMR_SetVal(RunSts.TMR2, 0);
      RunSts.Step = 0;
      RunSts.Val = RS_THERMOFF;
    }
  }
}

//判断回油进入条件0
static u8 needOilReturn(void)
{
  u8 ret = 0;

  //如果压缩机小于(A)Hz运行累计超过4Hour,
#if SoftTest
  if (TMR_GetVal(TMR_INVLessThanAHourTmr) >= (u16)E2Data.Variables.OilReturnEntryMinute * 60)  //4*60*60
#else
  if (TMR_GetVal(TMR_INVLessThanAHourTmr) >= (u16)E2Data.Variables.OilReturnEntryMinute * 60)  //4*60*60
#endif
  {
    if (  OpMode == MD_COOL
          && ( MyTcm > ((s16)E2Data.Variables.CoolTcmLmtTar degree - 2 degree) 
               || INVComp.Tempture > ((s16)E2Data.Variables.InvTemprLmtTar degree - 2 degree)))
    {
      ret = 0;
    }
    else
    {
      ret = 1;
    }
  }
  else
  {
    ret = 0;
  }

  if (OILRET_REQ_MS || ret == 1)
  {
    OILRET_REQ_MS = 0;
    ret = 1;
  }
  else
  {
    ret = 0;
  }

  if (E2Param.IndoorParamValue.COPTestIdx)  //制热能力测试不进入回油0
    ret = 0;
  if(ColdStart)
    ret = 0;

  return ret;
}

static u8 HeatDefrostCheck(void)
{
  static u8 PowerFlg = 0;
  static u8 CdtAFlg = 0;
  static u8 CdtBFlg = 0;
  static u8 CdtCFlg = 0;
  static u8 CdtDFlg = 0;
  static u16 CdtAKeepSec = 0;
  static u16 CdtBKeepSec = 0;
  static u16 CdtCKeepSec = 0;
  static u16 CdtDKeepSec = 0;
  static u16 TcmLowCnt = 0;
  s16 c = 0;
  s16 alf = 0;
  u8 ret = 0;
  s16 tmpTdef = 0;

  if ( OpModeIsNot(MD_HEAT) ) return 0; 

  //新增加,如果Tcm小于Tdef持续5秒,0
  //其余主要是防止Tdef传感器进水产生温飘导致进入不了除霜,多一重保障0
  //if (MyTcm < MyTdef) 
  if (MyTcm < MyToutDef )  
  {
    if (TcmLowCnt >= 5 * 40)
    {
      TcmLowCnt = 5 * 40;
      tmpTdef = MyTcm;
    }
    else
    {
      //tmpTdef = MyTdef; 
      tmpTdef = MyToutDef; 
      TcmLowCnt++;
    }
  }
  else
  {
    TcmLowCnt = 0;
    //tmpTdef = MyTdef; 
    tmpTdef = MyToutDef; 
  }

  if ( SNS_ToutDef.isRev ) 
  {
    TcmLowCnt = 0;
    tmpTdef = MyTcm; 
  }

  if (MyTao >= 0 degree)
  {
    c = 6;
    alf = 8;
  }
  else
  {
    c = 8;
    alf = 8;
  }

  if (E2Param.IndoorParamValue.COPTestIdx)
  {
    PowerFlg = 1;
  }

  if (MyTao <= 21 degree && OpMode == MD_HEAT)
  {
    if (PowerFlg == 0)
      DefrostTimer += 300;

    if (MyTao * 24 > (((s16)(alf - 6) degree * 10 * 24) / c)
        && MyTao <= 15 degree)
    {
      if (PowerFlg == 1)
      {
        //if (E2Data.Variables.DefrostCdt0SumaryMin)  
        if (E2Data.Variables.HeatDefrostCdt0SumaryMin) 
          //DefrostTimer += 9000 / E2Data.Variables.DefrostCdt0SumaryMin;  
          DefrostTimer += 9000 / E2Data.Variables.HeatDefrostCdt0SumaryMin;  
        else
          DefrostTimer += 200;
      }

      //if ((s16)tmpTdef <= ((s16) - 6 degree + (s16)((s16)E2Data.Variables.DefrostEnterTdef * 10 - (s16)300))  
      if ((s16)tmpTdef <= ((s16) - 6 degree + (s16)((s16)E2Data.Variables.HeatDefrostEnterTdef * 10 - (s16)300))  
          && DefrostTimer >= (u32)(21600000UL))
      {
        CdtAKeepSec++;
        if (CdtAKeepSec >= 3 * 60 * 40)
        {
          CdtAKeepSec = 3 * 60 * 40;
          CdtAFlg = 1;
        }
      }
      else
      {
        CdtAFlg = 0;
        CdtAKeepSec = 0;
      }
    }
    else if ( MyTao * 24 > (((s16)(alf - 14) degree * 10 * 24) / c)
              && MyTao * 24 <= (((s16)(alf - 6) degree * 10 * 24) / c))
    {
      if (PowerFlg == 1)
      {
        //if (E2Data.Variables.DefrostCdt0SumaryMin) 
        if (E2Data.Variables.HeatDefrostCdt0SumaryMin) 
          //DefrostTimer += 9000 / E2Data.Variables.DefrostCdt0SumaryMin;  
          DefrostTimer += 9000 / E2Data.Variables.HeatDefrostCdt0SumaryMin; 
        else
          DefrostTimer += 200;
      }

      //if ((s16)tmpTdef * 10 <= ((s16)c * MyTao - (s16)alf * 10 degree + (s16)((s16)E2Data.Variables.DefrostEnterTdef * 10 - (s16)300) degree)  
      if ((s16)tmpTdef * 10 <= ((s16)c * MyTao - (s16)alf * 10 degree + (s16)((s16)E2Data.Variables.HeatDefrostEnterTdef * 10 - (s16)300) degree)  
           && DefrostTimer >= (u32)(21600000UL))
      {
        DefrostTimer = (u32)(21600000UL);
        CdtBKeepSec++;
        if (CdtBKeepSec >= 3 * 60 * 40)
        {
          CdtBKeepSec = 3 * 60 * 40;
          CdtBFlg = 1;
        }
      }
      else
      {
        CdtBFlg = 0;
        CdtBKeepSec = 0;
      }
    }
    else if (  (MyTao * 24 <= ((s16)(alf - 14) degree * 10 * 24) / c)
               && (MyTao > -12 degree))
    {
      if (PowerFlg == 1)
      {
        //if (E2Data.Variables.DefrostCdt1SumaryMin) 
        if (E2Data.Variables.HeatDefrostCdt1SumaryMin) 
          //DefrostTimer += (u32)(9000 / E2Data.Variables.DefrostCdt1SumaryMin); //90分钟0
          DefrostTimer += (u32)(9000 / E2Data.Variables.HeatDefrostCdt1SumaryMin); //90分钟0
        else
          DefrostTimer += 100;
      }

      //if ((s16)tmpTdef * 10 <= ((s16)c * MyTao - (s16)alf * 10 degree + (s16)((s16)E2Data.Variables.DefrostEnterTdef * 10 - (s16)300) degree) 
      if ((s16)tmpTdef * 10 <= ((s16)c * MyTao - (s16)alf * 10 degree + (s16)((s16)E2Data.Variables.HeatDefrostEnterTdef * 10 - (s16)300) degree) 
          && DefrostTimer >= (u32)(21600000UL))
      {
        CdtCKeepSec++;
        if (CdtCKeepSec >= 3 * 60 * 40)
        {
          CdtCKeepSec = 3 * 60 * 40;
          CdtCFlg = 1;
        }
      }
      else
      {
        CdtCFlg = 0;
        CdtCKeepSec = 0;
      }
    }
    else
    {
      if (PowerFlg == 1)
      {
        //if (E2Data.Variables.DefrostCdt2SumaryMin) 
        if (E2Data.Variables.HeatDefrostCdt2SumaryMin) 
          DefrostTimer += (u32)(9000 / E2Data.Variables.HeatDefrostCdt2SumaryMin); //120分钟0 
        else
          DefrostTimer += 75;
      }

      if ((s16)tmpTdef <= ((s16) - 176 + (s16)((s16)E2Data.Variables.HeatDefrostEnterTdef degree - (s16)300)) 
          && DefrostTimer >= (u32)(21600000UL))
      {
        CdtDKeepSec++;
        if (CdtDKeepSec >= 3 * 60 * 40)
        {
          CdtDKeepSec = 3 * 60 * 40;
          CdtDFlg = 1;
        }
      }
      else
      {
        CdtDKeepSec = 0;
        CdtDFlg = 0;
      }
    }
  }
  else
  {
    DefrostTimer = 0;
    CdtAFlg = 0;
    CdtBFlg = 0;
    CdtCFlg = 0;
    CdtDFlg = 0;
    CdtAKeepSec = 0;
    CdtBKeepSec = 0;
    CdtCKeepSec = 0;
    CdtDKeepSec = 0;
  }

  //if (DEF_REQ_MS && OpMode == MD_HEAT && (ColdStart == 0))  
  if (HEAT_DEF_REQ_MS && OpMode == MD_HEAT && (ColdStart == 0))  
  {
    //DEF_REQ_MS = 0; 
    HEAT_DEF_REQ_MS = 0; 
    PowerFlg = 1;
    ret = 1;
  }
  else
  {
    //DEF_REQ_MS = 0;  
    HEAT_DEF_REQ_MS = 0; 
  }

  if (DefrostTimer >= (u32)(21600000UL)) DefrostTimer = (u32)(21600000UL);

  if (DefrostTimer >= (u32)(21600000UL) && (CdtCFlg || CdtAFlg || CdtBFlg || CdtDFlg) && (ColdStart == 0))
  {
    ret = 1;
    if (PowerFlg == 0)
      PowerFlg = 1;
    CdtAFlg = 0;
    CdtBFlg = 0;
    CdtCFlg = 0;
    CdtDFlg = 0;
    CdtAKeepSec = 0;
    CdtBKeepSec = 0;
    CdtCKeepSec = 0;
    CdtDKeepSec = 0;
  }

  if (CdtAKeepSec > 0 || CdtBKeepSec > 0 || CdtCKeepSec > 0 || CdtDKeepSec > 0)
  {
    DefrostRatio = (u8)((u32)(DefrostTimer + 1080000) / (u32)(216000));
  }
  else
  {
    DefrostRatio = (u8)((u32)DefrostTimer / (u32)(216000));
  }
  
  return ret;
}


