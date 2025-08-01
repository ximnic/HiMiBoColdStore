#include "r_cg_macrodriver.h"
#include "mytypedefine.h"
#include "executor.h"
#include "systimer.h"
#include "PmvDriver.h"
#include "sensors.h"
#include "indoorproxy.h"
#include "errormanager.h"
#include "runstsmk.h"
#include "mdmake.h"
#include "outdoorproxy.h"
#include "DIO.h"
#include "InvCompLmtManager.h"
#include "ChINVCompdriver.h"
//#include "RS_Defrost.h"  
#include "RS_HeatDefrost.h"  
#include "RS_STARTUP.h"
#include "RunStsMk.h"
#include "EEV_Control.h"
#include "QuietRun.h"
#include "macrodefine.h"
#include "RS_Normal.h"
#include "WaterFlow.h"
#include "OtherLoadControl.h"
#include "BitIO.h"

//u8 DefrostErrCnt = 0; 
u8 HeatDefrostErrCnt = 0; 

//void RS_DefrostRun(void)
void RS_HeatDefrostRun(void)
{
  static u16 quitTempCdtTime1 = 0;
  static u16 qiutTempCdtTime2 = 0;
  static u8 LimitFlg = 0;
  static s16 FormalTao;
  s16 s16ToutdefApp = 0;

  if ( SNS_ToutDef.isRev )
    s16ToutdefApp = MyTcm;
  else
    s16ToutdefApp = MyToutDef;
  
  /***********************************
  *首先判断是否有故障,如果由故障则立马进入停机状态 0
  ************************************/
  if ( Errors.Affected.System
       || (IsAllIndoorErrorAndOff())
       || (DisableOffForDfrst == 1 && WaterFlowState != WATERFLOWNORMAL))
  {
    DisableOffForDfrst = 0;
    LimitFlg = 0;
    if (XCT_GetCurVal(&INVComp) != 0)
    {
      TMR_Stop(RunSts.TMR);
      TMR_SetVal(RunSts.TMR, 0);
      SetCompIncSpeed(INV_HIGH);
      SetCompDecSpeed(INV_HIGH);
      XCT_SetAutoVal(&INVComp, 0);
      TMR_Stop(RunSts.TMR2);
      return;
    }
    else
    {
      quitTempCdtTime1 = 0;
      qiutTempCdtTime2 = 0;
      TMR_Stop(RunSts.TMR);
      TMR_SetVal(RunSts.TMR, 0);
      TMR_Stop(RunSts.TMR2);
      SetCompDecSpeed(INV_HIGH);
      XCT_SetAutoVal(&INVComp, 0);

      if (INVComp.ErrorRecord && RunSts.Step <= 2)  //除霜过程驱动故障,增加三次直接进入除霜判断 0
      {
        if (RunSts.Step <= 1)
          //DefrostErrCnt++; 
          HeatDefrostErrCnt++;
        else if (RunSts.Step == 2 && TMR_GetVal(RunSts.TMR2) <= 30 && DefrostTimer > 0)  //20s内报故障且没满足除霜退出条件 0
          //DefrostErrCnt++; 
          HeatDefrostErrCnt++; 

        //if (DefrostErrCnt >= 2) 
        if (HeatDefrostErrCnt >= 2) 
        {
          //DefrostErrCnt = 0;  
          HeatDefrostErrCnt = 0;
        }
      }
      else
      {
        //DefrostErrCnt = 0;  
        HeatDefrostErrCnt = 0; 
      }
      RunSts.Step = 0;
      RunSts.Val = RS_ERROROFF;
      TMR_SetVal(RunSts.TMR2, 0);
      return;
    }
  }

  /***********************************
  *如果遇到停机,立马转到关机流程
  ***********************************/
  if (IsIndoorOn() == 0)
  {
    if (DisableOffForDfrst == 0)
    {
      LimitFlg = 0;
      //DefrostErrCnt = 0; 
      HeatDefrostErrCnt = 0; 
      SetCompDecSpeed(INV_HIGH);
      TMR_Stop(RunSts.TMR);
      TMR_SetVal(RunSts.TMR, 0);
      TMR_Stop(RunSts.TMR2);
      TMR_SetVal(RunSts.TMR2, 0);
      RunSts.Step = 5;  //双关流程 0
      RunSts.Val = RS_NORMAL;
      if (GetCurVal(&PMV1) > 250)
        SetAutoVal(&PMV1, 250);
      quitTempCdtTime1 = 0;
      qiutTempCdtTime2 = 0;
      return;
    }
  }

  /**********************************************
  * 压缩机进入正常运行条件
  ***********************************************/
  if (RunSts.Step == 0)  //压缩机降低频率阶段 0
  {
    FormalTao = MyTao;
    LimitFlg = 0;
    //如果压缩机频率>MinRPS,则快速降低频率 0
    SetAutoVal(&PMV2, 0);

    if (GetCurVal(&PMV2) <= 120)
      TMR_Start(RunSts.TMR2);

    if (TMR_GetVal(RunSts.TMR2) == 1)
    {
      //if (XCT_GetCurVal(&INVComp) > (u16)E2Data.Variables.DefrostReadyRps rps) 
      if (XCT_GetCurVal(&INVComp) > (u16)E2Data.Variables.HeatDefrostReadyRps rps) 
      {
        //XCT_SetAutoVal(&INVComp, (u16)E2Data.Variables.DefrostReadyRps rps); 
        XCT_SetAutoVal(&INVComp, (u16)E2Data.Variables.HeatDefrostReadyRps rps); 
      }
      SetCompDecSpeed(INV_FAST);
    }

    //if (   XCT_GetCurVal(&INVComp) <= ((u16)E2Data.Variables.DefrostReadyRps rps + 2 rps)
    if (   XCT_GetCurVal(&INVComp) <= ((u16)E2Data.Variables.HeatDefrostReadyRps rps + 2 rps)
           || TMR_GetVal(RunSts.TMR2) > 25)
    {
      RunSts.Step++;
      TMR_Start(RunSts.TMR);
      TMR_SetVal(RunSts.TMR, 0);
      TMR_Stop(RunSts.TMR2);
      TMR_SetVal(RunSts.TMR2, 0);
    }
  }
  else if (RunSts.Step == 1)
  {
    if (E2Data.Variables.HeatDefrostMode)
    {
      //压缩机在最低频率保持5秒,0
      //则关闭风机、四通阀,电子膨胀阀开到指定开度,并且向内机发送除霜标志 0
      if (TMR_GetVal(RunSts.TMR) == 1)
      {
        //XCT_SetAutoVal(&LEV2, 100);
      }
      else if (TMR_GetVal(RunSts.TMR) == 10)
      {
        XCT_SetAutoVal(&INVComp, 0);
        //SetAutoVal(&PMV1, (u16)E2Data.Variables.DefrostEevPls * 2); 
        SetAutoVal(&PMV1, (u16)E2Data.Variables.HeatDefrostEevPls * 2); 
      }
      else if (TMR_GetVal(RunSts.TMR) == 25)
      {
        if (OutdoorAttribute.WV4Type == WV4_ON_HEAT)
        {
          XCT_SetAutoVal(&WV4, 0);
        }
        else
        {
          XCT_SetAutoVal(&WV4, 1);
        }
      }
      else if (TMR_GetVal(RunSts.TMR) == 60)
      {
        SetFanCmd(0);
        SetDCFan1Level(0);
        SetDCFan2Level(0);
        //SetAutoVal(&PMV1, (u16)E2Data.Variables.DefrostEevPls * 2); 
        SetAutoVal(&PMV1, (u16)E2Data.Variables.HeatDefrostEevPls * 2); 
      }
      else if (TMR_GetVal(RunSts.TMR) >= 70)
      {
        SetCompIncSpeed(INV_NORMAL);
        SetCompDecSpeed(INV_FAST);
        TMR_Stop(RunSts.TMR);
        TMR_SetVal(RunSts.TMR, 0);
        TMR_Stop(RunSts.TMR2);
        TMR_SetVal(RunSts.TMR2, 0);
        //XCT_SetAutoVal(&INVComp, (u16)E2Data.Variables.DefrostRps rps); //压缩机目标频率是除霜频率 0
        XCT_SetAutoVal(&INVComp, (u16)E2Data.Variables.HeatDefrostRps rps); //压缩机目标频率是除霜频率 0
        
        SetCompIncSpeed(INV_FAST);
        SetCompDecSpeed(INV_FAST);
        RunSts.Step++;

        if (MostSeriousLmt != COMP_RPS_NORMAL)
        {
          if (INVComp.Current > INVComp.MinRPS)
          {
            XCT_SetAutoVal(&INVComp, INVComp.Current);
          }
          else
          {
            XCT_SetAutoVal(&INVComp, INVComp.MinRPS);
          }
        }
      }
    }
    else
    {
      if (TMR_GetVal(RunSts.TMR) == 35)
      {
        SetFanCmd(0);
        SetDCFan1Level(0);
        SetDCFan2Level(0);
        //SetAutoVal(&PMV1, (u16)E2Data.Variables.DefrostEevPls * 2); 
        SetAutoVal(&PMV1, (u16)E2Data.Variables.HeatDefrostEevPls * 2);
      }
      else if (TMR_GetVal(RunSts.TMR) == 39)
      {
        if (OutdoorAttribute.WV4Type == WV4_ON_HEAT)
        {
          XCT_SetAutoVal(&WV4, 0);
        }
        else
        {
          XCT_SetAutoVal(&WV4, 1);
        }
      }
      else if (TMR_GetVal(RunSts.TMR) >= 42)
      {
        TMR_Stop(RunSts.TMR);
        TMR_SetVal(RunSts.TMR, 0);
        TMR_Stop(RunSts.TMR2);
        TMR_SetVal(RunSts.TMR2, 0);

        //XCT_SetAutoVal(&INVComp, (u16)E2Data.Variables.DefrostRps rps); //压缩机目标频率是除霜频率 0
        XCT_SetAutoVal(&INVComp, (u16)E2Data.Variables.HeatDefrostRps rps); //压缩机目标频率是除霜频率 0
        
        SetCompIncSpeed(INV_FAST);
        SetCompDecSpeed(INV_FAST);
        RunSts.Step++;

        if (MostSeriousLmt != COMP_RPS_NORMAL)
        {
          if (INVComp.Current > INVComp.MinRPS)
          {
            XCT_SetAutoVal(&INVComp, INVComp.Current);
          }
          else
          {
            XCT_SetAutoVal(&INVComp, INVComp.MinRPS);
          }
        }
      }
    }
  }
  else if (RunSts.Step == 2)  //压缩机除霜过程 0
  {
    //启动除霜计时  0
    TMR_Start(RunSts.TMR2);

    //首先考虑压缩机限制频率问题  0
    if (MostSeriousLmt == COMP_RPS_NORMAL)
    {
      LimitFlg = 0;
      //如果频率没有升到除霜频率,则继续升频 0
      //if (XCT_GetCurVal(&INVComp) < (u16)E2Data.Variables.DefrostRps rps) 
      if (XCT_GetCurVal(&INVComp) < (u16)E2Data.Variables.HeatDefrostRps rps) 
      {
        //XCT_SetAutoVal(&INVComp, (u16)E2Data.Variables.DefrostRps rps); //压缩机目标频率是除霜频率 0 
        XCT_SetAutoVal(&INVComp, (u16)E2Data.Variables.HeatDefrostRps rps); //压缩机目标频率是除霜频率 0 
        SetCompIncSpeed(INV_FAST);
      }
    }
    else
    {
      if (LimitFlg == 0)
      {
        if (INVComp.Current > INVComp.MinRPS)
        {
          XCT_SetAutoVal(&INVComp, INVComp.Current);
        }
        else
        {
          XCT_SetAutoVal(&INVComp, INVComp.MinRPS);
        }
        LimitFlg = 1;
      }
    }
    //判断除霜结束的条件1,连续监测,非累积 0
    //if (MyTdef > (s16) ((s16)E2Data.Variables.DefrostQutTdef[0] degree)) 
    //if (MyToutDef > (s16) ((s16)E2Data.Variables.HeatDefrostQutTdef[0] degree)) 
    if (s16ToutdefApp > (s16) ((s16)E2Data.Variables.HeatDefrostQutTdef[0] degree)) 
      quitTempCdtTime1++;
    else
      quitTempCdtTime1 = 0;

    //if (MyTdef > (s16) ((s16)E2Data.Variables.DefrostQutTdef[1] degree)) 
    //if (MyToutDef > (s16) ((s16)E2Data.Variables.HeatDefrostQutTdef[1] degree)) 
    if (s16ToutdefApp > (s16) ((s16)E2Data.Variables.HeatDefrostQutTdef[1] degree)) 
      qiutTempCdtTime2++;
    else
      qiutTempCdtTime2 = 0;

    //if (   INVComp.ACCurrent > (u16)E2Data.Variables.DefrostIcmFanOn * 10 
    if (   INVComp.ACCurrent > (u16)E2Data.Variables.HeatDefrostIcmFanOn * 10 
           //|| MyTcm > (s16)E2Data.Variables.DefrostTcmFanOn degree) 
           || MyTcm > (s16)E2Data.Variables.HeatDefrostTcmFanOn degree)
    {
      SetFanCmd(1);
      SetDCFan1Level(7);
      SetDCFan2Level(7);
    }
    //else if (INVComp.ACCurrent < (u16)E2Data.Variables.DefrostIcmFanOff * 10  
    else if (INVComp.ACCurrent < (u16)E2Data.Variables.HeatDefrostIcmFanOff * 10  
             //&& MyTcm < (s16)E2Data.Variables.DefrostTcmFanOff degree) 
             && MyTcm < (s16)E2Data.Variables.HeatDefrostTcmFanOff degree) 
    {
      SetFanCmd(0);
      SetDCFan1Level(0);
      SetDCFan2Level(0);
    }

    if (INVComp.Tempture >= 80 degree)
    {
      SetFanCmd(1);
      SetDCFan1Level(7);
      SetDCFan2Level(7);

    }
    //判断除霜的结束条件 0
    //if (  ((TMR_GetVal(RunSts.TMR2) >= (u16)E2Data.Variables.DefrostMinMax * 60  
    if (  ((TMR_GetVal(RunSts.TMR2) >= (u16)E2Data.Variables.HeatDefrostMinMax * 60  
            || quitTempCdtTime1 > (u16)60 * 40
            || qiutTempCdtTime2 > (u16)5 * 40
            /*|| IU.IDs[0]._Teo < 5 degree*/ ) ) 
            //|| SwType.SwHp == 1 
            || (SwType.SwHp == 1 && E2Data.Variables.SwHpChkEn ) 
         ) 
    {
      //XCT_SetAutoVal(&INVComp, (u16)E2Data.Variables.DefrostReadyRps rps);  
      XCT_SetAutoVal(&INVComp, (u16)E2Data.Variables.HeatDefrostReadyRps rps);  
      SetCompDecSpeed(INV_FAST);
      TMR_Stop(RunSts.TMR2);
      TMR_SetVal(RunSts.TMR2, 0);
      TMR_Start(RunSts.TMR2);
      TMR_Stop(RunSts.TMR);
      TMR_SetVal(RunSts.TMR, 0);
      quitTempCdtTime1 = 0;
      qiutTempCdtTime2 = 0;
      RunSts.Step++;
      TMR_SetVal(TMR_INVLessThanAHourTmr, 0);
      TMR_SetVal(TMR_INVTotalOn, 0);
      DefrostTimer = 0;
      //DefrostErrCnt = 0; 
      HeatDefrostErrCnt = 0; 
      //DEF_REQ_MS = 0; 
      HEAT_DEF_REQ_MS = 0; 
    }
  }
  else if (RunSts.Step == 3) //结束除霜过程 0
  {
    SetDCFan1Level(6);
    SetDCFan2Level(6);
    SetFanCmd(6);
    //DEF_REQ_MS = 0; 
    HEAT_DEF_REQ_MS = 0; 
    
    //if (  XCT_GetCurVal(&INVComp) <= (u16)((u16)E2Data.Variables.DefrostReadyRps + 10) rps 
    if (  XCT_GetCurVal(&INVComp) <= (u16)((u16)E2Data.Variables.HeatDefrostReadyRps + 10) rps 
          || TMR_GetVal(RunSts.TMR2) >= 20)
    {
      TMR_Stop(RunSts.TMR2);
      TMR_SetVal(RunSts.TMR2, 0);
      TMR_Start(RunSts.TMR);
    }
    //压缩机到达最低频率并且延时20S后, 0
    //开启室外风机、四通阀,解除内机除霜标志,恢复电子膨胀阀 0
    if (TMR_GetVal(RunSts.TMR) == 5)
    {
      if (E2Data.Variables.HeatDefrostMode)
      {
        XCT_SetAutoVal(&INVComp, 0);
      }

      SetCompDecSpeed(INV_FAST);
    }
    else if (TMR_GetVal(RunSts.TMR) == 12)
    {
      if (OutdoorAttribute.WV4Type == WV4_OFF_HEAT)
      {
        XCT_SetAutoVal(&WV4, 0);
      }
      else
      {
        XCT_SetAutoVal(&WV4, 1);
      }
      DisableOffForDfrst = 0;
    }
    else if (TMR_GetVal(RunSts.TMR) == 20)
    {
      if (OutdoorAttribute.WV4Type == WV4_OFF_HEAT)
      {
        XCT_SetAutoVal(&WV4, 0);
      }
      else
      {
        XCT_SetAutoVal(&WV4, 1);
      }
      DisableOffForDfrst = 0;
    }
    else if (TMR_GetVal(RunSts.TMR) == 30)
    {
      if (E2Data.Variables.HeatMaxRps == 255)
        SetAutoVal(&PMV1, (u16)GetStartupEevPls(FormalTao));
      else
      {
        if (FormalTao >= (s16)15 degree)
        {
          SetAutoVal(&PMV1, (u16)E2Data.Variables.HeatSoftPls2 * 2);
        }
        else if (FormalTao < (s16)15 degree && FormalTao >= (s16)5 degree)
        {
          SetAutoVal(&PMV1, (u16)E2Data.Variables.HeatSoftPls1 * 2);
        }
        else if (FormalTao < 5 degree && FormalTao >= -5 degree)
        {
          SetAutoVal(&PMV1, (u16)E2Data.Variables.HeatSoftPls * 2);
        }
        else if (FormalTao < (s16) - 5 degree && FormalTao >= (s16) - 10 degree)
        {
          SetAutoVal(&PMV1, (u16)E2Data.Variables.HeatSoftPls3 * 2);
        }
        else if (FormalTao < (s16) - 10 degree)
        {
          SetAutoVal(&PMV1, (u16)E2Data.Variables.StartupMinPls * 2);
        }
      }

      if ((u16)E2Data.Variables.HeatSoftRps rps <= INVComp.MaxRPS)
      {
        XCT_SetAutoVal(&INVComp, (u16)E2Data.Variables.HeatSoftRps rps); //压缩机目标频率是除霜频率0
      }
      else
      {
        XCT_SetAutoVal(&INVComp, INVComp.MaxRPS); //压缩机目标频率是除霜频率00
      }
      SetCompIncSpeed(INV_FAST);
    }
    else if (TMR_GetVal(RunSts.TMR) > 50 && TMR_GetVal(RunSts.TMR) < (35 + E2Data.Variables.CoolSoftRunSec))
    {
      if (MostSeriousLmt == COMP_RPS_NORMAL)
      {
        XCT_SetAutoVal(&INVComp, (u16)E2Data.Variables.HeatSoftRps rps); //压缩机目标频率是除霜频率0
      }
    }
    else if (TMR_GetVal(RunSts.TMR) >= 35 + E2Data.Variables.CoolSoftRunSec)
    {
      TMR_Stop(RunSts.TMR);
      TMR_SetVal(RunSts.TMR, 0);
      TMR_Stop(RunSts.TMR2);
      TMR_SetVal(RunSts.TMR2, 0);
      RunSts.Step = 0;
      RunSts.Val = RS_NORMAL;
      quitTempCdtTime1 = 0;
      qiutTempCdtTime2 = 0;
    }
  }
}

