/**************************************************************************
File Name：OtherLoadControl.c
Author: Kevin. Xu
Histroy: 1. Chi Control     2016.4.5   Kevin.Xu
***************************************************************************/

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

PreHeatData SysPreHeat;

void SV2_ControlSL(void);
void CHi_ControlSL(void);
void CH2_ControlSL(void);


void SetFanCmd(u8 level)
{
  if (OutdoorAttribute.FanType == ACFAN)
  {
        if (RunSts.Val == RS_DEFROST && RunSts.Step == 2)
        {
            XCT_SetAutoVal(&Fan1, level ? 1:0);
            XCT_SetAutoVal(&Fan2, 0);
        }
    else if (OutdoorAttribute.IsAcDblFan == 0)
    {
      XCT_SetAutoVal(&Fan1, level ? 1:0);
      XCT_SetAutoVal(&Fan2, level ? 1:0);
    }
    else
    {
      if (level == 0)
      {
        XCT_SetAutoVal(&Fan1, 0);
        XCT_SetAutoVal(&Fan2, 0);
      }
      else if (level <= 4)
      {
        XCT_SetAutoVal(&Fan1, 0);
        XCT_SetAutoVal(&Fan2, 1);
      }
      else
      {
        XCT_SetAutoVal(&Fan1, 1);
        XCT_SetAutoVal(&Fan2, 0);
      }
    }
  }
  else
  {
    XCT_SetAutoVal(&Fan1, 0);
    XCT_SetAutoVal(&Fan2, 0);
  }
}


u8 GetFanLevel(void)
{
  if (OutdoorAttribute.FanType == ACFAN)
  {
    return (XCT_GetCurVal(&Fan1) || XCT_GetCurVal(&Fan2));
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
  if (!E2Param.IndoorParamValue.COPTestIdx)
  {
    if (OpModeIs(MD_HEAT) && XCT_GetCurVal(&INVComp))
    {
      if (RunSts.Val != RS_DEFROST)
      {
        if (XCT_GetCurVal(&CH2))
        {
          if (MyTdef > 2 degree)
          {
            XCT_SetAutoVal(&CH2, 0);
          }
        }
        else
        {
          if (MyTdef <= 0 degree)
          {
            XCT_SetAutoVal(&CH2, 1);
          }
        }
      }
      else
      {
        XCT_SetAutoVal(&CH2, 1);
      }
    }
    else
    {
      if (RunSts.Val == RS_DEFROST)
      {
        XCT_SetAutoVal(&CH2, 1);
      }
      else
      {
        XCT_SetAutoVal(&CH2, 0);
      }
    }
  }
  else
  {
    XCT_SetAutoVal(&CH2, 0);
  }
}

void SV2_ControlSL(void)
{
  if (GetCurVal(&PMV2) > 0 && RunSts.Val > RS_THERMOFF)
  {
    XCT_SetAutoVal(&SV2, 1);
  }
  else
  {
    XCT_SetAutoVal(&SV2, 0);
  }
}

void CHi_ControlSL(void)
{
  static u32 ChiOnKeepSec;
  static u32 ChiOffKeepSec;
   if(SysPreHeat.PreHeatState)
    {
        if(SysPreHeat.PreHeatState < 10)
        {
            XCT_SetAutoVal(&CHi, 0);
        }
        else
        {
            XCT_SetAutoVal(&CHi, 1);
        }

        return ;
    }
  if (MyTd != (s16)-50 degree && !E2Param.IndoorParamValue.COPTestIdx)
  {
    if ((XCT_GetCurVal(&INVComp) == 0 rps))
    {
      if (XCT_GetCurVal(&CHi))
      {
        ChiOffKeepSec = 0;
        ChiOnKeepSec++;
        
        if (MyTao >= 30 degree)
        {
          if (ChiOnKeepSec >= (u32)2*3600*40)
          {
            XCT_SetAutoVal(&CHi, 0);
          }
        }
        else if (MyTao >= 15 degree && MyTao < 30 degree)
        {
          if (ChiOnKeepSec >= (u32)(2*3600*40 + 1800*40))
          {
            XCT_SetAutoVal(&CHi, 0);
          }
        }
        else
        {
          if (ChiOnKeepSec >= (u32)(3*3600*40))
          {
            XCT_SetAutoVal(&CHi, 0);
          }
        }
      }
      else
      {
        ChiOnKeepSec = 0;
        ChiOffKeepSec++;
        if (ChiOffKeepSec >= (u32)(1800*40))
        {
          XCT_SetAutoVal(&CHi, 1);
        }
      }
    }
    else
    {
      ChiOffKeepSec = 0;
      ChiOnKeepSec = 0;
      
      if (XCT_GetCurVal(&CHi))
      {
        if (MyTd > 75 degree)
        {
          XCT_SetAutoVal(&CHi, 0);
        }
      }
      else
      {
        if (MyTd < 70 degree)
        {
          XCT_SetAutoVal(&CHi, 1);
        }
      }     
    }
  }
  else
  {
    XCT_SetAutoVal(&CHi, 0);
    ChiOnKeepSec = 0;
    ChiOffKeepSec = 0;
  }
}

#if 1
const u8 month_days_table[13] = {0, 31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
 

uint16_t fml_leap_year(u16 year)
{
    return (((year % 4 == 0)&&(year % 100 != 0)) || (year % 400 == 0));
}

uint32_t fml_time_to_stamp(u8 Getyear,u8 month,u8 day,u8 hour)
{
    static  u32 Hour = 0;
    static  u32 day_count = 0;
    u16 leap_year_count = 0;
    u16 i;
    u16 year;

    year=Getyear+2000;
    
    for (i = 2000; i < year; i++)
    {
        if (fml_leap_year(i))
        {
            leap_year_count++;
        }
    }
 
    day_count = leap_year_count * 366 + (year -2000 - leap_year_count) * 365;
 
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
   if(SysPreHeat.Line_Year<E2Data_PreHeatTimeData.E2_Date.Year)
   {
        return 0;
   }
   else 
   {
        SysPreHeat.Now_Hour=fml_time_to_stamp(SysPreHeat.Line_Year,SysPreHeat.Line_Month,SysPreHeat.Line_Day,SysPreHeat.Line_Hour);
        
        SysPreHeat.E2_Hour=fml_time_to_stamp(E2Data_PreHeatTimeData.E2_Date.Year,E2Data_PreHeatTimeData.E2_Date.Month,\
                                                E2Data_PreHeatTimeData.E2_Date.Day,E2Data_PreHeatTimeData.E2_Date.Hour);

        if(SysPreHeat.Now_Hour>SysPreHeat.E2_Hour)
        {
            if(SysPreHeat.Now_Hour>=SysPreHeat.E2_Hour+E2Data.Variables.Use_PreHeatTime)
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
    if (MyTao >10 degree)
    {
        SysPreHeat.PreHeatState=5*60;
    }
    else if((MyTao > 0 degree)&&(MyTao <=10 degree))
    {
        SysPreHeat.PreHeatState=20*60;
    }
    else if((MyTao > -10 degree)&&(MyTao <=0 degree))
    {
        SysPreHeat.PreHeatState=30*60;
    }
    else if((MyTao > -20 degree)&&(MyTao <=-10 degree))
    {
        SysPreHeat.PreHeatState=40*60;
    }
    else
        SysPreHeat.PreHeatState=60*60;
}

//25ms 
void PreHeat_Run(void)
{
    SysPreHeat.Time1++;

    if(SysPreHeat.Time1>=40)
    {
        SysPreHeat.TimeCount++;
        SysPreHeat.Time1=0;
    }
    else
        return ;

    if(E2Data.Variables.Use_PreHeatFun==0)
    {
         SysPreHeat.PreHeatState=0;
         SysPreHeat.FirstPower=1;
    }

    if(SysPreHeat.PreHeatState)
    {
        SysPreHeat.PreHeatState--;
        
        CoilSwState =ALLOW_OFF;
        
    }
    
    if(SysPreHeat.FirstPower==0)
    {
        if(SysPreHeat.TimeCount>=6)
        {

            if(SysPreHeat.TimeCount>=25)
            {
                SysPreHeat.FirstPower=1;
            }

             
            if(SysPreHeat.LineStateOk==0)
            {
                 SysPreHeat.PreHeatState=0;
                    return ;
            }
            else
                 SysPreHeat.FirstPower=1;
            
            //检查是否需要进入预热 0
            SysPreHeat.PreHeatState=PreHeat_Check();
            if(SysPreHeat.PreHeatState==0)
            {
                SysPreHeat.TimeCount=0;
                SysPreHeat.TimeSaveFlag=1;  
                E2Data_PreHeatTimeData.E2_Date.Year=SysPreHeat.Line_Year;
                E2Data_PreHeatTimeData.E2_Date.Month=SysPreHeat.Line_Month;
                E2Data_PreHeatTimeData.E2_Date.Day=SysPreHeat.Line_Day;
                E2Data_PreHeatTimeData.E2_Date.Hour=SysPreHeat.Line_Hour;
            }
            else
            {
                PreHeat_TaoRun();
               
            }
        }
    }

    
    if(SysPreHeat.TimeCount==3600||SysPreHeat.PreHeatState==1)
    {
        SysPreHeat.TimeCount=0;
        
        if(SysPreHeat.LineStateOk==0)
             return ;
        
        SysPreHeat.TimeSaveFlag=1; 
        E2Data_PreHeatTimeData.E2_Date.Year=SysPreHeat.Line_Year;
        E2Data_PreHeatTimeData.E2_Date.Month=SysPreHeat.Line_Month;
        E2Data_PreHeatTimeData.E2_Date.Day=SysPreHeat.Line_Day;
        E2Data_PreHeatTimeData.E2_Date.Hour=SysPreHeat.Line_Hour;
    }
}
#endif

