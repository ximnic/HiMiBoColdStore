#include "r_cg_macrodriver.h"
#include "mytypedefine.h"
#include "Sensors.h"
#include "ErrorManager.h"
#include "OutdoorProxy.h"
#include "SysTimer.h"
#include "RunStsmk.h"
#include "INVCompLmtManager.h"
#include "PmvDriver.h"
#include "DIO.h"
#include "OtherLoadControl.h"
#include "IdrFanCtrl.h"
#include "RS_CoolDefrost.h"

u8 CoolDefrostErrCnt = 0;
u32 CoolDefrostTimer = 0;
u8 CoolDefrostManual = 0; 
//static u32 u32CoolDefForceTime = 0;
TTMR *CoolDefForce_TMR = TMR_NULL; 

void RS_CoolDefrostRun(void)
{
  static u8 LimitFlg = 0;
  static u16 quitTempCdtTime1 = 0;
  static u16 quitTempCdtTime2 = 0;
  static u16 quitTempCdtTime3 = 0;
  static s16 FormalTao = 0;
  static u16 u16IdrFanOnOffTapTime = 0;
  static u16 InvRpsSave = 0;
  static u16 MEEVPlsSave = 0;
  s16 s16DefExitTempr = 0;
  u16 temp = 0;

  if( E2Data.Variables.UsePressureLow )
  {
    s16DefExitTempr = MyPs_t;
  }
  else
  {
    s16DefExitTempr = MyTidrEm;
  }

  /***********************************
  *首先判断是否有故障,如果由故障则立马进入停机状态 
  ************************************/
  if ( Errors.Affected.System 
    || (IsAllIndoorErrorAndOff())
    || (DisableOffForDfrst == 1 /* && WaterFlowState != WATERFLOWNORMAL */ ))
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
      quitTempCdtTime2 = 0;
      TMR_Stop(RunSts.TMR);
      TMR_SetVal(RunSts.TMR, 0);
      TMR_Stop(RunSts.TMR2);
      SetCompDecSpeed(INV_HIGH);
      XCT_SetAutoVal(&INVComp, 0);
      
      if (INVComp.ErrorRecord && RunSts.Step <= 2)  //除霜过程驱动故障,增加三次直接进入除霜判断 0
      {
        if (RunSts.Step <= 1)
          CoolDefrostErrCnt++;
        else if (RunSts.Step == 2 && TMR_GetVal(RunSts.TMR2) <= 30 && CoolDefrostTimer > 0)  //20s内报故障且没满足除霜退出条件 0
          CoolDefrostErrCnt++;
        
        if (CoolDefrostErrCnt >= 2)
        {
          CoolDefrostErrCnt = 0;
        }
      }
      else
      {
        CoolDefrostErrCnt = 0;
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
      CoolDefrostErrCnt = 0;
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
      quitTempCdtTime2 = 0;
      return;
    }
  }

  /**********************************************
  * 压缩机进入正常运行条件
  ***********************************************/
  if (RunSts.Step == 0)  //压缩机降低频率阶段 //化霜准备,0
  {   
    FormalTao = MyTao;
    LimitFlg = 0;

    //如果压缩机频率>MinRPS,则快速降低频率 0
    SetAutoVal(&PMV2, 0);
    
    if (GetCurVal(&PMV2) <= 120)
      TMR_Start(RunSts.TMR2);

    if ( TMR_GetVal(RunSts.TMR2) == 1 ) 
    {
      InvRpsSave = XCT_GetCurVal(&INVComp);
      MEEVPlsSave = GetCurVal(&PMV1);
    }
    
    if (TMR_GetVal(RunSts.TMR2) == 2)
    {
      /* 
      if (XCT_GetCurVal(&INVComp) > (u16)E2Data.Variables.DefrostReadyRps rps)
      {
        XCT_SetAutoVal(&INVComp, (u16)E2Data.Variables.DefrostReadyRps rps);
      }
      */

      if (XCT_GetCurVal(&INVComp) > (u16)E2Data.Variables.CoolDefReadyRps rps)
      {
        XCT_SetAutoVal(&INVComp, (u16)E2Data.Variables.CoolDefReadyRps rps);
      }

      SetCompDecSpeed(INV_FAST);
      SetAutoVal(&PMV1, 480);
    }
    
    //if (   XCT_GetCurVal(&INVComp) <= ((u16)E2Data.Variables.DefrostReadyRps rps + 2 rps) 
    if (   XCT_GetCurVal(&INVComp) <= ((u16)E2Data.Variables.CoolDefReadyRps rps + 2 rps) 
        //|| TMR_GetVal(RunSts.TMR2) > 25 )  
         ) 
    {
      RunSts.Step++;
      TMR_Start(RunSts.TMR);
      TMR_SetVal(RunSts.TMR, 0);
      //TMR_Stop(RunSts.TMR2); 
      TMR_SetVal(RunSts.TMR2, 0);
      //SetDrainWaterHeat(1); //打开滴水,0
    }
    SetFanCmd(9); 
    SetDCFan1Level(9); 
    SetDCFan2Level(9); 
  }
  else if (RunSts.Step == 1) //化霜进入,0
  {
    //if (E2Data.Variables.DefrostMode)
    if(1)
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
        //SetAutoVal(&PMV1, (u16)E2Data.Variables.DefrostEevPls*2); 
        SetAutoVal(&PMV1, (u16)E2Data.Variables.HeatDefrostEevPls*2); 
        
        //XCT_SetAutoVal(&WV4, 1); 
        SetIdrFanCmd(0); 
      }
      else if (TMR_GetVal(RunSts.TMR) == 25)
      {
        if (OutdoorAttribute.WV4Type == WV4_ON_HEAT)
        {
          XCT_SetAutoVal(&WV4, 1);
        }
        else
        {
          XCT_SetAutoVal(&WV4, 0);
        }

        SetDrainWaterHeat(1); //打开滴水 0
      }
      else if (TMR_GetVal(RunSts.TMR) == 40 ) 
      {
        XCT_SetAutoVal(&INVComp, (u16)E2Data.Variables.CoolDefRps rps); 
        SetAutoVal(&PMV1, (u16)E2Data.Variables.CoolDefMEEVPls*2); 

        TMR_SetVal(RunSts.TMR, 0);
        RunSts.Step++;
      }
      /*
      else if (TMR_GetVal(RunSts.TMR) == 60)
      {
        SetFanCmd(9);//SetFanCmd(0);
        SetDCFan1Level(9);//SetDCFan1Level(0);
        SetDCFan2Level(9);//SetDCFan2Level(0);

        TMR_Start(RunSts.TMR2); 
      }
      else if (TMR_GetVal(RunSts.TMR) >= 70)
      {
        SetCompIncSpeed(INV_NORMAL);
        SetCompDecSpeed(INV_FAST);
        TMR_Stop(RunSts.TMR);
        TMR_SetVal(RunSts.TMR, 0);
        TMR_Stop(RunSts.TMR2);
        TMR_SetVal(RunSts.TMR2, 0);
        XCT_SetAutoVal(&INVComp, (u16)E2Data.Variables.DefrostRps rps); //压缩机目标频率是除霜频率 0
        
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
      */
    }  
  }
  else if ( RunSts.Step == 2 ) //化霜中,0
  { 
    TMR_Start(RunSts.TMR2); 
    SetIdrFanCmd(0);
#if 0
    //内风机停2分钟,开1秒,
    u16IdrFanOnOffTapTime++;
    if ( u16IdrFanOnOffTapTime < 2*60*40 )
    {
      SetIdrFanCmd(0);
    }
    else 
    {
      SetIdrFanCmd(1);
      if ( u16IdrFanOnOffTapTime > 2*60*40+40 ) u16IdrFanOnOffTapTime = 0;
    }
#endif

    //判断除霜结束的条件 00
    //if ( MyTdef > (s16)E2Param.IndoorParamValue.CoolDefrostExitTdef degree )
    if ( s16DefExitTempr > (s16)E2Data.Variables.CoolDefExitTempr degree )
    {
      quitTempCdtTime1++;
    }
    else
    {
      quitTempCdtTime1 = 0;
    }

    //高压温度退出;
    if ( MyPd_t > (s16)41 degree )
    {
      quitTempCdtTime3++;
    }
    else
    {
      quitTempCdtTime3 = 0;
    }
    
    if ( quitTempCdtTime1 > 5*40 
         || quitTempCdtTime3 > 5*40 
         || TMR_GetVal(RunSts.TMR2) >= (u16)E2Data.Variables.CoolDefrostTimeMax * 60 ) 
    {
      XCT_SetAutoVal(&INVComp, 0);
      ///SetAutoVal(&PMV1, 480);
      SetCompDecSpeed(INV_FAST);
      TMR_Stop(RunSts.TMR2);
      TMR_SetVal(RunSts.TMR2, 0);
      TMR_Stop(RunSts.TMR);
      TMR_SetVal(RunSts.TMR, 0);
      quitTempCdtTime1 = 0;
      quitTempCdtTime2 = 0;
      quitTempCdtTime3 = 0;
      RunSts.Step++;
      CoolDefrostManual = 0;
      //u32CoolDefForceTime = 0; 

      SetFanCmd(0); 
      SetDCFan1Level(0); 
      SetDCFan2Level(0); 
    }
  }
  else if ( RunSts.Step == 3 ) //结束除霜过程 0
  {
    ///TMR_Start(RunSts.TMR);

    //SetFanCmd(9); 
    //SetDCFan1Level(9); 
    //SetDCFan2Level(9); 
    //SetIdrFanCmd(1);

    if ( XCT_GetCurVal(&INVComp) == 0 && TMR_GetVal(RunSts.TMR) < 3 )
    {
      TMR_Start(RunSts.TMR);
    }
    else if ( TMR_GetVal(RunSts.TMR) == 5 ) 
    {
      SetAutoVal(&PMV1, 480);
    }
    else if ( TMR_GetVal(RunSts.TMR) == 25 ) 
    ///if ( TMR_GetVal(RunSts.TMR) == 20 )
    {
      //SetFanCmd(0); 
      
      //SetAutoVal(&PMV1,MEEVPlsSave+50);
      temp = GetStartupEevPls(MyTao);
      if ( temp > 300 ) temp = 300;
      SetAutoVal(&PMV1, 300);  //根据环境温度,计算出开度;
    }
    //else if ( TMR_GetVal(RunSts.TMR) == 40 ) 
    //else if ( TMR_GetVal(RunSts.TMR) == 30 && TMR_GetVal(RunSts.TMR) > 20 ) 
    else if ( TMR_GetVal(RunSts.TMR) == 40 && TMR_GetVal(RunSts.TMR) > 25 ) 
    {
      if (OutdoorAttribute.WV4Type == WV4_ON_HEAT)
      {
        XCT_SetAutoVal(&WV4, 0);
      }
      else
      {
        XCT_SetAutoVal(&WV4, 1);
      }

#if 0
      /* 加入制冷软启动, */
      if ((u16)E2Data.Variables.CoolSoftRps rps <= INVComp.MaxRPS)
      {
        XCT_SetAutoVal(&INVComp, (u16)E2Data.Variables.CoolSoftRps rps); //压缩机目标频率是除霜频率0
      }
      else
      {
        XCT_SetAutoVal(&INVComp, INVComp.MaxRPS); //压缩机目标频率是除霜频率00
      }
      SetCompIncSpeed(INV_FAST);
      SetIdrFanCmd(1);
#endif
    }
    else if ( TMR_GetVal(RunSts.TMR) < (u32)E2Data.Variables.DrainWaterTime *60 
             ///&& TMR_GetVal(RunSts.TMR) > 30 ) //滴水 0
             && TMR_GetVal(RunSts.TMR) > 40 ) //滴水 0
    {
      ;
    }
    else if ( TMR_GetVal(RunSts.TMR) < ( (u32)E2Data.Variables.DrainWaterTime *60 + 20 )
             //&& TMR_GetVal(RunSts.TMR) > 30 ) //先开内外风机 0
             && TMR_GetVal(RunSts.TMR) > 40 ) //先开内外风机 0
    {
      SetDrainWaterHeat(0); //关闭滴水 0
      
      //SetIdrFanCmd(1); //orig,Leo
      SetIdrFanCmd(0); //append,Leo

      SetFanCmd(9);
      SetDCFan1Level(9); 
      SetDCFan2Level(9); 

      //判断高低压力差;
      if ( MyPd - MyPs >= 250 )
      {
        TMR_SetVal(RunSts.TMR, (u32)E2Data.Variables.DrainWaterTime *60+10); //延时;
        TMR_Start(RunSts.TMR2);
        if ( TMR_GetVal(RunSts.TMR2) > 180 )
        {
          TMR_SetVal(RunSts.TMR, (u32)E2Data.Variables.DrainWaterTime *60+30);
          TMR_Stop(RunSts.TMR2);
          TMR_SetVal(RunSts.TMR2, 0);
        }
      }
      else
      {
        TMR_Stop(RunSts.TMR2);
        TMR_SetVal(RunSts.TMR2, 0);
      }
    }
    else if ( TMR_GetVal(RunSts.TMR) > ((u32)E2Data.Variables.DrainWaterTime *60 + 30)
             && TMR_GetVal(RunSts.TMR) < (u32)(E2Data.Variables.DrainWaterTime+E2Data.Variables.CoolDefEndTime) *60)
    {
      //SetDrainWaterHeat(0); //关闭滴水 0
      
      /* 加入制冷软启动 */
      if ((u16)E2Data.Variables.CoolSoftRps rps <= INVComp.MaxRPS)
      {
        XCT_SetAutoVal(&INVComp, (u16)E2Data.Variables.CoolSoftRps rps); //压缩机目标频率是除霜频率0
      }
      else
      {
        XCT_SetAutoVal(&INVComp, INVComp.MaxRPS); //压缩机目标频率是除霜频率0
      }
      SetCompIncSpeed(INV_FAST);

/*
      SetIdrFanCmd(1);

      SetFanCmd(9);
      SetDCFan1Level(9); 
      SetDCFan2Level(9); 
*/
      TMR_Start(RunSts.TMR2); //append,Leo
      if ( TMR_GetVal(RunSts.TMR2) > 30 ) SetIdrFanCmd(1); //append,Leo
    }
    else if ( TMR_GetVal(RunSts.TMR) > (u32)(E2Data.Variables.DrainWaterTime+E2Data.Variables.CoolDefEndTime) * 60 + 40 ) 
    {
      //SetFanCmd(9);       
      //SetDCFan1Level(9); 
      //SetDCFan2Level(9);  

      //SetIdrFanCmd(1);    

      //XCT_SetAutoVal(&INVComp,InvRpsSave);
      //SetAutoVal(&PMV1,MEEVPlsSave);

      TMR_Stop(RunSts.TMR);
      TMR_SetVal(RunSts.TMR, 0);
      TMR_Stop(RunSts.TMR2);
      TMR_SetVal(RunSts.TMR2, 0);
      RunSts.Step = 0;
      RunSts.Val = RS_NORMAL;
      //SetDrainWaterHeat(0); //关闭滴水0
    }
  }
}

u8 CoolDefrostCheck(void)
{
  u8 CdtA_1 = 0;
  u8 CdtA_2 = 0;
  static u16 CdtA_2_HoldTime = 0;
  u8 CdtA = 0;
  u8 CdtB = 0;
  s16 Tempr = 0;

  if ( OpModeIsNot(MD_COOL) ) return 0; 

  if( E2Data.Variables.UsePressureLow )
  {
    Tempr = MyPs_t;
  }
  else
  {
    Tempr = MyTidrEm;
  }

#if 0
  if ( XCT_GetCurVal(&INVComp) )
  {
    if ( u32CoolDefForceTime < 0xFFFFFFFF ) u32CoolDefForceTime++;
  }
#endif

#if 0
  /* B、库温传感器故障,压缩机运行累计超过45分钟(可调),当次运行超过12分钟 */
  if ( SNS_Tindoor.FailureFlg )
  {
    if ( (TMR_GetVal(TMR_INVTotalOn) > (u16)E2Param.IndoorParamValue.TmrINVTotalOnDefSet*60 ) 
          && INVOnOffTime > (u16)12*60 )
    {
      if ( Tempr <= (s16)-5 degree )
      {
        CdtB = 1;
      }
    }
  }
#endif

  /* A、CdtA_1 && CdtA_2 */
#if 0 
  if (     (TMR_GetVal(TMR_INVTotalOn) > (u16)45*60 ) 
        && INVOnOffTime > (u16)12*60 )
#endif

 /* 
 if (   (TMR_GetVal(TMR_INVTotalOn) > (u16)E2Data.Variables.CoolDefCompTotalOn*60 ) 
      && INVOnOffTime > (u16)12*60 )
 */
 if ((TMR_GetVal(TMR_INVTotalOn) > (u16)E2Data.Variables.CoolDefCompTotalOn*60 ) 
      && INVOnOffTime > (u16)E2Data.Variables.CoolDefCompOnTime*60 ) 
 {
    //if ( Tempr <= (s16)((s16)E2Data.Variables.CoolDefA_1_TSet-10) degree )
    if ( Tempr <= (s16)((s16)E2Data.Variables.CoolDefA_1_TSet-50) degree ) 
    {
      CdtA_1 = 1;
    }

    //if ( Tempr <= MyTindoor -(s16)14 degree )
    if ( Tempr <= MyTindoor -(s16)E2Data.Variables.CoolDefPs_tTindoorDiff degree ) 
    {
      if ( CdtA_2_HoldTime < 0xFFFF ) CdtA_2_HoldTime++;
    }
    else
    {
      CdtA_2_HoldTime = 0;
    }
    
    if ( CdtA_2_HoldTime > (u16)3*60*40 )
    {
      CdtA_2 = 1;
    }
  }
  else
  {
    CdtA_2_HoldTime = 0;
  }
  
  CdtA = (CdtA_1&&CdtA_2)?1:0;

#if 0
  if ( u32CoolDefForceTime > (u32)E2Data.Variables.CoolDefForceTimHr *3600 * 40 ) 
  {
    u32CoolDefForceTime = 0;
    CoolDefrostManual = 0;
    return 1;
  }
#endif

  //if ( CdtA || CdtB || CoolDefrostManual )
  if ( CdtA || CdtB || CoolDefrostManual || TMR_GetVal(CoolDefForce_TMR)>(u32)E2Data.Variables.CoolDefForceTimHr*3600 )
  {
    CoolDefrostManual = 0;
    CdtA_2_HoldTime = 0;
    TMR_SetVal(CoolDefForce_TMR,0);
    return 1;
  }
  
  return 0;
}

void SetDrainWaterHeat(u8 state)
{
  XCT_SetAutoVal(&DrainWaterHeat, state);
  TMR_Start(TMR_DrainWater);
  TMR_SetVal(TMR_DrainWater,0);
}

void CoolDefForceTimer_Run(void)
{
  if( TMR_NULL == CoolDefForce_TMR ) CoolDefForce_TMR = TMR_Get(TMR_1SEC, TMR_DIR_INC, TMR_STATE_RUNNING, 0); 

  if ( CoolDefForce_TMR )
  {
    if ( XCT_GetCurVal(&INVComp) && OpModeIs(MD_COOL) ) 
      TMR_Start(CoolDefForce_TMR);
    else                                                
      TMR_Stop(CoolDefForce_TMR);
  }
}

