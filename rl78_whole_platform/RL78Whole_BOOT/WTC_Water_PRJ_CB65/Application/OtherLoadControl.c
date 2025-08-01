/**************************************************************************
File Name：OtherLoadControl.c
Author: Kevin. Xu
Histroy: 1. Chi Control     2016.4.5   Kevin.Xu
***************************************************************************/
#include "r_cg_macrodriver.h"
#include "OtherLoadControl.h"
#include "executor.h"
#include "mytypedefine.h"
#include "outdoorProxy.h"
#include "ChInvCompDriver.h"
#include "sensors.h"
#include "DIO.h"
#include "SysTimer.h"
#include "indoorProxy.h"
#include "RunStsMk.h"
#include "ErrorManager.h"
#include "BitIO.h"
#include "RS_ThermOff.h"
#include "ErrorManager.h"
#include "EeValue1.h"
#include "PmvDriver.h"
#include "PortDefine.h"
#include "OutdoorProxy.h"
#include "CoilSwControl.h"
#include "SysTimer.h"
#include "RS_CoolDefrost.h"

PreHeatData SysPreHeat;
static led_t led4; 
led_t *pDgLed4;

TTMR *TMR_DrainWater = TMR_NULL;

void EVI_Control(void);
void CHi_ControlSL(void);
void CH2_ControlSL(void);

void SetFanCmd(u8 level)
{
  if (OutdoorAttribute.FanType == ACFAN)
  {
    if (RunSts.Val == RS_HEAT_DEFROST && RunSts.Step == 2)
    {
      XCT_SetAutoVal(&OutAcFan1, level ? 1 : 0);
      XCT_SetAutoVal(&OutAcFan2, 0);
    }
    else if (OutdoorAttribute.IsAcDblFan == 0)
    {
      XCT_SetAutoVal(&OutAcFan1, level ? 1 : 0);
      XCT_SetAutoVal(&OutAcFan2, level ? 1 : 0);
    }
    else
    {
      if (level == 0)
      {
        XCT_SetAutoVal(&OutAcFan1, 0);
        XCT_SetAutoVal(&OutAcFan2, 0);
      }
      else if (level <= 4)
      {
        XCT_SetAutoVal(&OutAcFan1, 0);
        XCT_SetAutoVal(&OutAcFan2, 1);
      }
      else
      {
        XCT_SetAutoVal(&OutAcFan1, 1);
        XCT_SetAutoVal(&OutAcFan2, 0);
      }
    }
  }
  else
  {
    XCT_SetAutoVal(&OutAcFan1, 0);
    XCT_SetAutoVal(&OutAcFan2, 0);
  }
}


u8 GetFanLevel(void)
{
  if (OutdoorAttribute.FanType == ACFAN)
  {
    return (XCT_GetCurVal(&OutAcFan1) || XCT_GetCurVal(&OutAcFan2));
  }
  else
  {
    return XCT_GetAutoVal(&DCFan1);
  }
}

void PowerRelayControl(void)
{
  static u8 PowerRelayDelay = 0;

  if (!POWER_RY1)
  {
    if (PowerRelayDelay >= (u16)5 * 40)
    {
      PowerRelayDelay = (u16)5 * 40;
      POWER_RY1 = 1;
    }
    else
      PowerRelayDelay++;
  }
}


void CH2_ControlSL(void)
{
  s16 s16ToutdefApp = 0;
  
  if ( SNS_ToutDef.isRev )
    s16ToutdefApp = MyTcm;
  else
    s16ToutdefApp = MyToutDef;
   
  if (!E2Param.IndoorParamValue.COPTestIdx)
  {
    if (OpModeIs(MD_HEAT) && XCT_GetCurVal(&INVComp))
    {
      if (RunSts.Val != RS_HEAT_DEFROST)
      {
        if (XCT_GetCurVal(&BtmHeater))
        {
          //if (MyTdef > 2 degree) 
          //if ( MyToutDef > 2 degree )  
          if ( s16ToutdefApp > 2 degree )  
          {
            XCT_SetAutoVal(&BtmHeater, 0);
          }
        }
        else
        {
          //if (MyTdef <= 0 degree)
          //if (MyToutDef <= 0 degree)  
          if (s16ToutdefApp <= 0 degree)  
          {
            XCT_SetAutoVal(&BtmHeater, 1);
          }
        }
      }
      else
      {
        XCT_SetAutoVal(&BtmHeater, 1);
      }
    }
    else
    {
      if (RunSts.Val == RS_HEAT_DEFROST)
      {
        XCT_SetAutoVal(&BtmHeater, 1);
      }
      else
      {
        XCT_SetAutoVal(&BtmHeater, 0);
      }
    }
  }
  else
  {
    XCT_SetAutoVal(&BtmHeater, 0);
  }
}

void EVI_Control(void) 
{
  static u8 state = 0;
  static u16 timerCnt = 0;
  
/*
  if (GetCurVal(&PMV2) > 0 && RunSts.Val > RS_THERMOFF)
  {
    XCT_SetAutoVal(&EVI, 1);
  }
  else
  {
    XCT_SetAutoVal(&EVI, 0);
  }
*/

  if ( 0 == XCT_GetCurVal(&INVComp) )
  {
    XCT_SetAutoVal(&EVI, 0);
    state = 0;
    timerCnt = 0;
    return;
  }

  //制热关喷气,0
  if ( OpMode == MD_HEAT )
  {
    XCT_SetAutoVal(&EVI, 0);
    state = 0;
    timerCnt = 0;
    return;
  }
  
  timerCnt++;
  
  switch(state)
  {
    case 0:
      XCT_SetAutoVal(&EVI,0);
      timerCnt = 0;
      if ( INVOnOffTime > 30 ) state = 1;
      break;
    case 1:
      if ( MyTd > (s16)E2Data.Variables.HeatSeevStartTd degree ) 
      {
        XCT_SetAutoVal(&EVI,1);
      }
      else if ( MyTd < (s16)E2Data.Variables.HeatSeevStopTd degree ) 
      {
        XCT_SetAutoVal(&EVI,0);
      }
      
      if ( timerCnt > 15 * 40 ) 
        state = 2;
      break;
    case 2:
      timerCnt = 0;
      state = 1;
      break;
    default:
      break;
  }
  
}

void DrainWater_Control(void) 
{
#if 0
  if ( TMR_NULL == TMR_DrainWater ) 
    TMR_DrainWater = TMR_Get(TMR_1SEC, TMR_DIR_INC, TMR_STATE_RUNNING, 0); //获取定时器 0

  if ( RunStsIs(RS_COOL_DEFROST) )
  {
    SetDrainWaterHeat(1); //打开滴水 0
    TMR_Start(TMR_DrainWater);
    TMR_SetVal(TMR_DrainWater,0);
  }
  else
  {
    if ( TMR_GetVal(TMR_DrainWater) > (u32)E2Data.Variables.DrainWaterTime *60 )
    {
      TMR_Stop(TMR_DrainWater);
      TMR_SetVal(TMR_DrainWater,0);
      SetDrainWaterHeat(0); //关闭滴水 0
    }
  }
#endif

  if ( RunStsIsNot(RS_COOL_DEFROST) )
  {
    SetDrainWaterHeat(0); //关闭滴水 0
  }
}

void CHi_ControlSL(void)
{
  static u32 ChiOnKeepSec = 0;
  static u32 ChiOffKeepSec = 0;
  
  if(SysPreHeat.PreHeatState)
  {
    if(SysPreHeat.PreHeatState < 10)
    {
      XCT_SetAutoVal(&CrankHeater, 0);
    }
    else
    {
      XCT_SetAutoVal(&CrankHeater, 1);
    }

    return ;
  }

  if ((XCT_GetCurVal(&INVComp) != 0 rps))
  {
    XCT_SetAutoVal(&CrankHeater, 0);
  }
  else if ( MyTao < 5 degree )
  {
    XCT_SetAutoVal(&CrankHeater, 1);
  }
  else if ( MyTao > 6 degree )
  {
    XCT_SetAutoVal(&CrankHeater, 0);
  }
  else
  {;}

#if 0
  if (MyTd != (s16) - 50 degree && !E2Param.IndoorParamValue.COPTestIdx) 
  {
    if ((XCT_GetCurVal(&INVComp) == 0 rps))
    {
      if (XCT_GetCurVal(&CrankHeater))
      {
        ChiOffKeepSec = 0;
        ChiOnKeepSec++;

        if (MyTao >= 30 degree)
        {
          if (ChiOnKeepSec >= (u32)2 * 3600 * 40) //2小时 0
          {
            XCT_SetAutoVal(&CrankHeater, 0);
          }
        }
        else if (MyTao >= 15 degree && MyTao < 30 degree)
        {
          if (ChiOnKeepSec >= (u32)(2 * 3600 * 40 + 1800 * 40)) //两个半小时 0
          {
            XCT_SetAutoVal(&CrankHeater, 0);
          }
        }
        else
        {
          if (ChiOnKeepSec >= (u32)(3 * 3600 * 40)) //2小时 0
          {
            XCT_SetAutoVal(&CrankHeater, 0);
          }
        }
      }
      else
      {
        ChiOnKeepSec = 0;
        ChiOffKeepSec++;
        if (ChiOffKeepSec >= (u32)(1800 * 40))
        {
          XCT_SetAutoVal(&CrankHeater, 1);
        }
      }
    }
    else
    {
      ChiOffKeepSec = 0;
      ChiOnKeepSec = 0;

      if (XCT_GetCurVal(&CrankHeater))
      {
        if (MyTd > 75 degree)
        {
          XCT_SetAutoVal(&CrankHeater, 0);
        }
      }
      else
      {
        if (MyTd < 70 degree)
        {
          XCT_SetAutoVal(&CrankHeater, 1);
        }
      }
    }
  }
  else
  {
    XCT_SetAutoVal(&CrankHeater, 0);
    ChiOnKeepSec = 0;
    ChiOffKeepSec = 0;
  }
#endif
}

#if 1
const u8 month_days_table[13] = {0, 31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};


uint16_t fml_leap_year(u16 year)
{
  return (((year % 4 == 0) && (year % 100 != 0)) || (year % 400 == 0));
}

uint32_t fml_time_to_stamp(u8 Getyear, u8 month, u8 day, u8 hour)
{
  static  u32 Hour = 0;
  static  u32 day_count = 0;
  u16 leap_year_count = 0;
  u16 i;
  u16 year;

  year = Getyear + 2000;

  for (i = 2000; i < year; i++)
  {
    if (fml_leap_year(i))
    {
      leap_year_count++;
    }
  }

  day_count = leap_year_count * 366 + (year - 2000 - leap_year_count) * 365;

  for (i = 1; i < month; i++)
  {
    if ((2 == i) && (fml_leap_year(year)))
    {
      day_count += 29;
    }
    else
    {
      day_count += month_days_table[i];
    }
  }

  day_count += (day - 1);

  // = (uint32_t)(day_count * 86400) + (uint32_t)((uint32_t)date.hour * 3600) + (uint32_t)((uint32_t)date.min * 60) + (uint32_t)date.sec;

  Hour = (uint32_t)(day_count * 24) + hour;

  // dax = dax - 8*60*60;

  return Hour;
}

u8 PreHeat_Check(void)
{
  if(SysPreHeat.Line_Year < E2Data_PreHeatTimeData.E2_Date.Year)
  {
    return 0;
  }
  else
  {
    SysPreHeat.Now_Hour = fml_time_to_stamp(SysPreHeat.Line_Year, SysPreHeat.Line_Month, SysPreHeat.Line_Day, SysPreHeat.Line_Hour);

    SysPreHeat.E2_Hour = fml_time_to_stamp(E2Data_PreHeatTimeData.E2_Date.Year, E2Data_PreHeatTimeData.E2_Date.Month, \
                                           E2Data_PreHeatTimeData.E2_Date.Day, E2Data_PreHeatTimeData.E2_Date.Hour);

    if(SysPreHeat.Now_Hour > SysPreHeat.E2_Hour)
    {
      if(SysPreHeat.Now_Hour >= SysPreHeat.E2_Hour + E2Data.Variables.Use_PreHeatTime)
        return 1;
      else
        return 0;
    }
    else
      return 0;
  }


}

void PreHeat_TaoRun(void)
{
  if (MyTao > 10 degree)
  {
    SysPreHeat.PreHeatState = 5 * 60;
  }
  else if((MyTao > 0 degree) && (MyTao <= 10 degree))
  {
    SysPreHeat.PreHeatState = 20 * 60;
  }
  else if((MyTao > -10 degree) && (MyTao <= 0 degree))
  {
    SysPreHeat.PreHeatState = 30 * 60;
  }
  else if((MyTao > -20 degree) && (MyTao <= -10 degree))
  {
    SysPreHeat.PreHeatState = 40 * 60;
  }
  else
    SysPreHeat.PreHeatState = 60 * 60;
}

//25ms
void PreHeat_Run(void)
{
  SysPreHeat.Time1++;

  if(SysPreHeat.Time1 >= 40)
  {
    SysPreHeat.TimeCount++;
    SysPreHeat.Time1 = 0;
  }
  else
    return ;

  if(E2Data.Variables.Use_PreHeatFun == 0)
  {
    SysPreHeat.PreHeatState = 0;
    SysPreHeat.FirstPower = 1;
  }

  if(SysPreHeat.PreHeatState)
  {
    SysPreHeat.PreHeatState--;

    CoilSwState = ALLOW_OFF;

  }

  if(SysPreHeat.FirstPower == 0)
  {
    if(SysPreHeat.TimeCount >= 6)
    {

      if(SysPreHeat.TimeCount >= 25)
      {
        SysPreHeat.FirstPower = 1;
      }


      if(SysPreHeat.LineStateOk == 0)
      {
        SysPreHeat.PreHeatState = 0;
        return ;
      }
      else
        SysPreHeat.FirstPower = 1;

      //检查是否需要进入预热 0
      SysPreHeat.PreHeatState = PreHeat_Check();
      if(SysPreHeat.PreHeatState == 0)
      {
        SysPreHeat.TimeCount = 0;
        SysPreHeat.TimeSaveFlag = 1;
        E2Data_PreHeatTimeData.E2_Date.Year = SysPreHeat.Line_Year;
        E2Data_PreHeatTimeData.E2_Date.Month = SysPreHeat.Line_Month;
        E2Data_PreHeatTimeData.E2_Date.Day = SysPreHeat.Line_Day;
        E2Data_PreHeatTimeData.E2_Date.Hour = SysPreHeat.Line_Hour;
      }
      else
      {
        PreHeat_TaoRun();

      }
    }
  }


  if(SysPreHeat.TimeCount == 3600 || SysPreHeat.PreHeatState == 1)
  {
    SysPreHeat.TimeCount = 0;

    if(SysPreHeat.LineStateOk == 0)
      return ;

    SysPreHeat.TimeSaveFlag = 1;
    E2Data_PreHeatTimeData.E2_Date.Year = SysPreHeat.Line_Year;
    E2Data_PreHeatTimeData.E2_Date.Month = SysPreHeat.Line_Month;
    E2Data_PreHeatTimeData.E2_Date.Day = SysPreHeat.Line_Day;
    E2Data_PreHeatTimeData.E2_Date.Hour = SysPreHeat.Line_Hour;
  }
}
#endif

//Led4
void led4On(void)
{
  //PORT5.PODR.BYTE &= (u8)(~0x20);  //P55
  P0.0 = 0;
  pDgLed4->u8Sts = 1;
}

void led4Off(void)
{
  //PORT5.PODR.BYTE |= 0x20;         //P55
  P0.0 = 1;
  pDgLed4->u8Sts = 0;
}

void led4Reverse(void)
{
  if ( pDgLed4->u8Sts )
  {
    pDgLed4->off();
  }
  else
  {
    pDgLed4->on();
  }
}

void led4SetBlink(u8 u8BlinkNum )
{
  pDgLed4->u8BlinkNum = u8BlinkNum+u8BlinkNum;
  pDgLed4->u16BlinkPeriodMS = (u16)((pDgLed4->u8BlinkNum+4))*400;
}

//25ms is called
void led4BlinkSrv(void)
{
  static u8 u8BlinkCnt = 0;
  static u16 u16BlinkTime = 0;

  if ( pDgLed4->u8BlinkNum == 0 || pDgLed4->u16BlinkPeriodMS == 0)
  {
    u16BlinkTime = 0;
    u8BlinkCnt = 0;
    return;
  }

  u16BlinkTime++;            //25ms++
  if ( 0 == u16BlinkTime%16) //400ms
  {
    if ( u8BlinkCnt < pDgLed4->u8BlinkNum )
    {
      u8BlinkCnt++;
      pDgLed4->reverse();
    }
    else
    {
      pDgLed4->off();
    }
  }

  if ( u16BlinkTime >= (pDgLed4->u16BlinkPeriodMS/25 ))
  {
    u8BlinkCnt = 0;
    u16BlinkTime = 0;
  }
}

void dgLed4Init(void)
{
  pDgLed4 = &led4;
  pDgLed4->on = led4On;
  pDgLed4->off = led4Off;
  pDgLed4->reverse = led4Reverse;
  pDgLed4->setBlink = led4SetBlink;
  pDgLed4->blinkSrv = led4BlinkSrv;

  pDgLed4->setBlink(0);
  pDgLed4->off();
}

u16 getPercent(u16 src, u8 per)
{
  u16 ret = 0;
  u32 u32Temp = 0;

  u32Temp = src;
  u32Temp *= per;
  u32Temp /= 100;
  
  ret = (u16)u32Temp;
  
  return ret;
}

