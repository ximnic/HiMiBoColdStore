#include "RS_Startup.h"
#include "mytypedefine.h"
#include "indoorProxy.h"
#include "runstsmk.h"
#include "executor.h"
#include "DIO.h"
#include "ChInvCompDriver.h"
#include "errorManager.h"
#include "SysTimer.h"
#include "MDMake.h"
#include "Sensors.h"
#include "OutdoorProxy.h"
#include "ErrorManager.h"
#include "PmvDriver.h"
#include "INVCompLmtManager.h"
#include "BitIO.h"
#include "macrodefine.h"
#include "EeValue1.h"
#include "Eev_Control.h"
#include "OtherLoadControl.h"
#include "RunStsMk.H"
#include "RS_Normal.h"

static u8 CoolStartupFan = 0;

u8 ColdStartINV[7]     = {38,24,32,40,46,53,60};
u16 ColdStartINVTime[7]= {1800,3600,3600,2400,3600,2400,2400};
u8 EEVNeedWaitAuto=0; 

void ColdStartINVRun(void);

void RS_StartupRun(void)
{
  static u16 HeatWV4KeepSec = 0;
  static u16 HeatInvOnKeepSec = 0;
    static u16 EEVRunTime;
  
    static u16 EEVNeedopen;

    //static u16 INVRunTime;
    //static u8 INVRunStep;

    
  //遇到故障停压缩机 0
  if (  Errors.Affected.System
    ||  IsAllIndoorErrorAndOff())
  {
    if (XCT_GetCurVal(&INVComp) != 0)
    {
      DisableIUThermoOff = RESET;
      TMR_Stop(RunSts.TMR);
      TMR_SetVal(RunSts.TMR, 0);
      SetCompIncSpeed(INV_HIGH);
      XCT_SetAutoVal(&INVComp, 0);
      HeatWV4KeepSec = 0;
      HeatInvOnKeepSec = 0;
      CoolStartupFan = 0;
      return;
    }
    else
    {
      DisableIUThermoOff = RESET;
      XCT_SetAutoVal(&INVComp, 0 rps);
      TMR_Stop(RunSts.TMR);
      TMR_SetVal(RunSts.TMR, 0);
      ResetEEVToOffStep();
      RunSts.Step = 0;
      RunSts.Val = RS_ERROROFF;
      HeatWV4KeepSec = 0;
      HeatInvOnKeepSec = 0;
      CoolStartupFan = 0;
      return;
    }
  }
     /*冷启动阀调节*/
  if(OpModeIs(MD_HEAT)&& (ColdStart==1))
  {
        if(RunSts.Step==0 && (XCT_GetCurVal(&INVComp)==0))
        {
            EEVNeedopen=GetStartupEevPls(MyTao);
             EEVRunTime=0;
             EEVNeedWaitAuto=0;
        }
        if(RunSts.Step>=0&&XCT_GetCurVal(&INVComp))
        {
            
             if( EEVRunTime<=600)
                 EEVRunTime++;
             
            if(EEVRunTime>=600)
            {
                EEVRunTime=0;
                if(GetCurVal(&PMV1)>EEVNeedopen+30)
                {
                     SetAutoVal(&PMV1, GetCurVal(&PMV1)-25);    
                }
                else
                {
                     if(EEVNeedWaitAuto<=2)
                     {
                        EEVNeedWaitAuto++;
                          SetAutoVal(&PMV1, EEVNeedopen);
                      }
                }
         }
               
        }
       
    } 
    //STEP=0: 启动过程进入 0
  if (RunSts.Step== 0)
  {
    HeatWV4KeepSec = 0;
    HeatInvOnKeepSec = 0;
    CoolStartupFan = 0;  //初始化  0 
    //TMR_SetVal(RunSts.TMR, 0);
    TMR_Start(RunSts.TMR);
    TMR_SetVal(RunSts.TMR2, 0);
    TMR_Stop(RunSts.TMR2);
    DisableIUThermoOff = SET;
    //制冷负载启动,压缩机,风机,EEV 

       
    if(OpModeIs(MD_COOL))
    {
             // FirstPowerColdStateCheck();
             ColdStart=0;
      if (TMR_GetVal(RunSts.TMR) <= 30)
      {
        SetFanCmd(1);
          SetDCFan1Level(3);
          SetDCFan2Level(3);
                
                 if (E2Data.Variables.CoolMaxRps == 255)
                     SetAutoVal(&PMV1, GetStartupEevPls(MyTao));
                 else
                    SetAutoVal(&PMV1, (u16)E2Data.Variables.CoolSoftPls*2);
      }
      else
      {
              
        XCT_SetAutoVal(&INVComp, (u16)E2Data.Variables.CoolSoftRps rps);
        RunSts.Step++;
        TMR_Start(RunSts.TMR);
        TMR_SetVal(RunSts.TMR, 0);
      }
    }
    //制热负载启动,压缩机,风机,EEV
    else 
    {
                FirstPowerColdStateCheck();
                
          if (TMR_GetVal(RunSts.TMR) <= 30)
          {
                    if(ColdStart==0)
                    {
                if (E2Data.Variables.HeatMaxRps == 255)
                        SetAutoVal(&PMV1, (u16)GetStartupEevPls(MyTao));
                      else
                      {
                        if (MyTao >= (s16)15 degree)
                        {
                          SetAutoVal(&PMV1, (u16)E2Data.Variables.HeatSoftPls2*2);
                        }
                        else if (MyTao < (s16)15 degree && MyTao >= (s16)5 degree)
                        {
                          SetAutoVal(&PMV1, (u16)E2Data.Variables.HeatSoftPls1*2);
                        }
                        else if (MyTao < 5 degree && MyTao >= -5 degree)
                        {
                          SetAutoVal(&PMV1, (u16)E2Data.Variables.HeatSoftPls*2);
                        }
                        else if (MyTao < (s16)-5 degree && MyTao >= (s16)-10 degree)
                        {
                          SetAutoVal(&PMV1, (u16)E2Data.Variables.HeatSoftPls3*2);
                        }
                        else if (MyTao < (s16)-10 degree)
                        {
                          SetAutoVal(&PMV1, (u16)E2Data.Variables.StartupMinPls*2);
                        }
                      }
                  
                  }
        SetFanCmd(1);
          SetDCFan1Level(3);
          SetDCFan2Level(3);
 
      }
      else
      {
               if(ColdStart==1)
               {
                    if (  (XCT_GetCurVal(&WV4) && OutdoorAttribute.WV4Type == WV4_OFF_HEAT)
                || (!XCT_GetCurVal(&WV4) && OutdoorAttribute.WV4Type == WV4_ON_HEAT))
              {
                if ( (XCT_GetCurVal(&INVComp) >= (u16)((u16)E2Data.Variables.HeatSoftRps - 2) rps))
                {
                  HeatWV4KeepSec++;
                }
                
                if (XCT_GetCurVal(&INVComp) > 0)
                {
                  HeatInvOnKeepSec++;
                }
                else
                {
                  HeatInvOnKeepSec = 0;
                }
                //40Hz保持10s 或者压缩机运行时间超过50s,四通阀切换 00
                if (  HeatWV4KeepSec >= 10 * 40 
                  || HeatInvOnKeepSec >= 50 * 40)
                {
                  HeatInvOnKeepSec = 0;
                  HeatWV4KeepSec = 0;
                  if (OutdoorAttribute.WV4Type == WV4_OFF_HEAT)
                  {
                    XCT_SetAutoVal(&WV4, 0);
                  }
                  else
                  {
                    XCT_SetAutoVal(&WV4, 1);
                  }
                }
              }

                        
                    ColdStartINVRun();
                    if(EEVNeedWaitAuto>=2)
                    {
                        SetRunSts(RS_NORMAL);
                        TMR_SetVal(RunSts.TMR, 0);
                        TMR_Stop(RunSts.TMR);
                        TMR_SetVal(RunSts.TMR2, 0);
                        TMR_Stop(RunSts.TMR2);
                        DisableIUThermoOff = RESET;
                        RunSts.Step = 0;
                        CoolStartupFan = 0;
                        HeatWV4KeepSec = 0;
                        HeatInvOnKeepSec = 0;
                    }
               }
               else
               {
            XCT_SetAutoVal(&INVComp, (u16)E2Data.Variables.HeatSoftRps rps);
            RunSts.Step++;
            TMR_Start(RunSts.TMR);
            TMR_SetVal(RunSts.TMR, 0);
                }
      }
    }
  }
  else if (RunSts.Step == 1)  //软启动过程 0
  {
    if (OpModeIs(MD_HEAT)) //制热且电子膨胀阀未开 0
    {
      if (  (XCT_GetCurVal(&WV4) && OutdoorAttribute.WV4Type == WV4_OFF_HEAT)
         || (!XCT_GetCurVal(&WV4) && OutdoorAttribute.WV4Type == WV4_ON_HEAT))
      {
        if ( (XCT_GetCurVal(&INVComp) >= (u16)((u16)E2Data.Variables.HeatSoftRps - 2) rps))
        {
          HeatWV4KeepSec++;
        }
        
        if (XCT_GetCurVal(&INVComp) > 0)
        {
          HeatInvOnKeepSec++;
        }
        else
        {
          HeatInvOnKeepSec = 0;
        }
        //40Hz保持10s 或者压缩机运行时间超过45s,四通阀切换 0
        if (  HeatWV4KeepSec >= 10 * 40 
          || HeatInvOnKeepSec >= 45 * 40)
        {
          HeatInvOnKeepSec = 0;
          HeatWV4KeepSec = 0;
          if (OutdoorAttribute.WV4Type == WV4_OFF_HEAT)
          {
            XCT_SetAutoVal(&WV4, 0);
          }
          else
          {
            XCT_SetAutoVal(&WV4, 1);
          }
          RunSts.Step++;
        }
      }
      else
      {
        HeatInvOnKeepSec = 0;
        HeatWV4KeepSec = 0;
        RunSts.Step++;
      }
    }
    else if (OpModeIs(MD_COOL))
    {
      if (  (!XCT_GetCurVal(&WV4) && OutdoorAttribute.WV4Type == WV4_OFF_HEAT)
         || (XCT_GetCurVal(&WV4) && OutdoorAttribute.WV4Type == WV4_ON_HEAT))
      {
        if ( (XCT_GetCurVal(&INVComp) >= ((u16)E2Data.Variables.HeatSoftRps - 2) rps))
        {
          HeatWV4KeepSec++;
        }
        
        if (XCT_GetCurVal(&INVComp) > 0)
        {
          HeatInvOnKeepSec++;
        }
        else
        {
          HeatInvOnKeepSec = 0;
        }
        //40Hz保持10s 或者压缩机运行时间超过45s,四通阀切换 0
        if (  HeatWV4KeepSec >= 10 * 40 
          || HeatInvOnKeepSec >= 45 * 40)
        {
          HeatInvOnKeepSec = 0;
          HeatWV4KeepSec = 0;
          if (OutdoorAttribute.WV4Type == WV4_OFF_HEAT)
          {
            XCT_SetAutoVal(&WV4, 1);
          }
          else
          {
            XCT_SetAutoVal(&WV4, 0);
          }
          RunSts.Step++;
        }
      }
      else
      {
        HeatInvOnKeepSec = 0;
        HeatWV4KeepSec = 0;
        RunSts.Step++;
      }
    }
  }
  else if (RunSts.Step == 2) //
  { 
    if (MostSeriousLmt == COMP_RPS_NORMAL)
    {
      if (OpModeIs(MD_COOL))
      {
        XCT_SetAutoVal(&INVComp, (u16)E2Data.Variables.CoolSoftRps rps);
      }
      else
      {
        XCT_SetAutoVal(&INVComp, (u16)E2Data.Variables.HeatSoftRps rps);
      }
      
      SetCompIncSpeed(INV_NORMAL);
    }
    TMR_Start(RunSts.TMR);
    //?onCmd == 0,电子膨胀阀也要判断 0
    //*****
    
    /********************
    * 判断退出软启动条件
    ********************/
    if ((TMR_GetVal(RunSts.TMR) >= E2Data.Variables.CoolSoftRunSec)) //180S
    {
      //制冷退出软启动  0
      SetRunSts(RS_NORMAL);
      TMR_SetVal(RunSts.TMR, 0);
      TMR_Stop(RunSts.TMR);
      TMR_SetVal(RunSts.TMR2, 0);
      TMR_Stop(RunSts.TMR2);
      DisableIUThermoOff = RESET;
      RunSts.Step = 0;
      CoolStartupFan = 0;
      HeatWV4KeepSec = 0;
      HeatInvOnKeepSec = 0;
      /*
      if (FormalPs > MyPs && MyPs != 0 && PsState == 0)
      {
        PsState = 1;
        OutdoorAttribute.PsType = USE_PS;
      }
      else if (PsState == 0)
      {
        OutdoorAttribute.PsType = USE_TCM;
      }
      */
    }
  }
}

void ColdStartINVRun(void)
{
    
    static u16 INVRunTime=0;
    static u8 INVRunStep=0;


    if(RunSts.Step==0 && (XCT_GetCurVal(&INVComp)==0)&&RunSts.Val==RS_STARTUP)
    {
       INVRunStep=0;
       INVRunTime=0;
       XCT_SetAutoVal(&INVComp, (u16)ColdStartINV[INVRunStep] rps);
    }
    else if(RunSts.Step>=0&&XCT_GetCurVal(&INVComp)&&RunSts.Val>=RS_STARTUP)
    {

      if(((XCT_GetCurVal(&INVComp) >= (u16)((u16)ColdStartINV[INVRunStep] - 2) rps)&&INVRunStep!=1)||
        ((XCT_GetCurVal(&INVComp) <= (u16)((u16)ColdStartINV[INVRunStep] + 2) rps)&&INVRunStep==1))
            INVRunTime++;
        
       if(INVRunTime>=ColdStartINVTime[INVRunStep])
       {
           INVRunTime=0;
           INVRunStep++;
       }
      

       if(INVRunStep>=7)
       {
           INVRunStep=0;
           INVRunTime=0;
           EEVNeedWaitAuto=0;

           return ;

       }
       XCT_SetAutoVal(&INVComp, (u16)ColdStartINV[INVRunStep] rps);
   }

    
}



