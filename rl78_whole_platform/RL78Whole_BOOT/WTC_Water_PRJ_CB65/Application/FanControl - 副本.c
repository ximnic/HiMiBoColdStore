#include "FanControl.h"
#include "mytypedefine.h"
#include "executor.h"
#include "systimer.h"
#include "runstsmk.h"
#include "sensors.h"
#include "indoorproxy.h"
#include "outdoorproxy.h"
#include "mdmake.h"
#include "ChInvCompDriver.h"
#include "QuietRun.h"
#include "Dio.h"
#include "ErrorManager.h"
#include "EeValue1.h"
#include "OtherLoadControl.h"

typedef enum
{
  FAN_INIT,
  FAN_OFF,
  FAN_RUN,
  FAN_RUN2,
  FAN_DEFROST,
  FAN_OILRETURN,
} FanSts;

void FanControlSL(void);

static FanSts FAN_STS = FAN_INIT;
static u8 maxFanLevel = 9;
static u8 FanLevelRun = 6;
static u8 LastFanLevel = 3;

TTMR * TMR_Fan;
//风机自动运转 0
void FanControlSL_AC(void)
{
  s16 tempT = 0;
  static u16 tempTdefCnt = 0;
  static u16 tempTcmCnt = 0;
  static u16 DefrostCnt;
  switch (FAN_STS)
  {
    case FAN_INIT:
      if (TMR_Fan == 0)
        TMR_Fan = TMR_Get(TMR_1SEC, TMR_DIR_INC, TMR_STATE_RUNNING, 0); //获取定时器 0
      TMR_Stop(TMR_Fan);
      TMR_SetVal(TMR_Fan, 0);
      if (RunSts.Val == RS_DEFROST && RunSts.Step == 1)
        FAN_STS = FAN_DEFROST;
      else if (RunSts.Val == RS_OILRETURN && OpMode == MD_HEAT && RunSts.Step <= 2)
        FAN_STS = FAN_OILRETURN;
      else
        FAN_STS = FAN_RUN;
      break;
    case FAN_OFF:
    case FAN_RUN:
      if (   XCT_GetCurVal(&INVComp) == 0 rps
        && (RunSts.Val != RS_NORMAL || RunSts.Val != RS_STARTUP))
      {
        FAN_STS = FAN_INIT; 
      }
      if (RunSts.Val == RS_NORMAL)
      {
        FAN_STS = FAN_RUN2;
        TMR_SetVal(TMR_Fan, E2Data.Variables.FanSpeedKeepSec);
      }
      else if (RunSts.Val == RS_DEFROST && RunSts.Step == 1)
        FAN_STS = FAN_DEFROST;
      else if (RunSts.Val == RS_OILRETURN && OpMode == MD_HEAT && RunSts.Step <= 2)
        FAN_STS = FAN_OILRETURN;
      break;
      
    case FAN_RUN2:
      if (XCT_GetCurVal(&INVComp) == 0 rps
        && (RunSts.Val != RS_NORMAL && RunSts.Val != RS_STARTUP && RunSts.Val != RS_OILRETURN && RunSts.Val != RS_PUMPDOWN))
      {
        FAN_STS = FAN_INIT;
        return;
      }
      else if (RunSts.Val == RS_NORMAL && (RunSts.Step == 5 || RunSts.Step == 6))
      {
        FAN_STS = FAN_INIT;
        return;
      }
      
      if (RunSts.Val == RS_NORMAL || RunSts.Val == RS_OILRETURN)
      {
        if (E2Param.IndoorParamValue.COPTestIdx)
          return;
        
        TMR_Start(TMR_Fan);
         
        //制冷  0
        if (   OpMode == MD_COOL)
        {
          if (   MyTao > 39 degree
            || INVComp.Tempture >= 75 degree
            || MyTcm > 52 degree)
          {
            maxFanLevel = 9;
            TMR_SetVal(TMR_Fan, 0);
            SetFanCmd(maxFanLevel);
            SetDCFan1Level(maxFanLevel);
            SetDCFan2Level(maxFanLevel);
            return;
          }
          else
          {
            if (E2Param.IndoorParamValue.RunMode == 1)
              maxFanLevel = 7;
            else
              maxFanLevel = 9;
          }
          tempT = MyTcm;
          
          switch (GetDCFan1Level())
          {
            case 0:
              if (tempT > (s16)E2Data.Variables.CoolFanUpTcm[2] degree)
              {
                SetFanCmd(8);
                SetDCFan1Level(8);
                SetDCFan2Level(8);
                TMR_SetVal(TMR_Fan, 0);
              }
              else if ((tempT > (s16)E2Data.Variables.CoolFanUpTcm[0] degree))
              {
                SetFanCmd(1);
                SetDCFan1Level(1);
                SetDCFan2Level(1);
                TMR_SetVal(TMR_Fan, 0);
              }
              break;
            case 1:
              if (tempT > (s16)E2Data.Variables.CoolFanUpTcm[2] degree && TMR_GetVal(TMR_Fan) > E2Data.Variables.FanSpeedKeepSec)
              { 
                SetFanCmd(8);
                SetDCFan1Level(8);
                SetDCFan2Level(8);
                TMR_SetVal(TMR_Fan, 0);
              } 
              else if (tempT > (s16)E2Data.Variables.CoolFanUpTcm[1] degree && TMR_GetVal(TMR_Fan) > E2Data.Variables.FanSpeedKeepSec)
              { 
                SetFanCmd(2);
                SetDCFan1Level(2);
                SetDCFan2Level(2);
                TMR_SetVal(TMR_Fan, 0);
              } 
              else if (tempT < (s16)E2Data.Variables.CoolFanDownTcm[2] degree && TMR_GetVal(TMR_Fan) > E2Data.Variables.FanSpeedKeepSec)
              {
                SetFanCmd(1);
                SetDCFan1Level(1);
                SetDCFan2Level(1);
                TMR_SetVal(TMR_Fan, 0);
              }
              break;
            case 2:
            case 3:
            case 4:
            case 5:
            case 6:
            case 7:
              if (tempT > (s16)E2Data.Variables.CoolFanUpTcm[2] degree && TMR_GetVal(TMR_Fan) > E2Data.Variables.FanSpeedKeepSec)
              {
                SetFanCmd(8);
                SetDCFan1Level(8);
                SetDCFan2Level(8);
                TMR_SetVal(TMR_Fan, 0);
              }
              else if (tempT > (s16)E2Data.Variables.CoolFanUpTcm[1] degree && TMR_GetVal(TMR_Fan) > E2Data.Variables.FanSpeedKeepSec) 
              {
                if (maxFanLevel >= (1+GetDCFan1Level()))
                {
                  SetDCFan1Level(1+GetDCFan1Level());
                  SetDCFan2Level(GetDCFan1Level());
                  SetFanCmd(GetDCFan1Level());
                }
                TMR_SetVal(TMR_Fan, 0);
              }
              else if (tempT < (s16)E2Data.Variables.CoolFanDownTcm[1] degree && TMR_GetVal(TMR_Fan) > E2Data.Variables.FanSpeedKeepSec)
              {
                SetDCFan1Level(GetDCFan1Level()-1);
                SetDCFan2Level(GetDCFan1Level());
                SetFanCmd(GetDCFan1Level());
                TMR_SetVal(TMR_Fan, 0);
              }
              break;
            case 8:
              if (tempT > (s16)E2Data.Variables.CoolFanUpTcm[3] degree && TMR_GetVal(TMR_Fan) > E2Data.Variables.FanSpeedKeepSec)
              {
                SetDCFan1Level(maxFanLevel);
                SetDCFan2Level(maxFanLevel);
                SetFanCmd(maxFanLevel);
                TMR_SetVal(TMR_Fan, 0);
              }
              else if (tempT < (s16)E2Data.Variables.CoolFanDownTcm[1] degree && TMR_GetVal(TMR_Fan) > E2Data.Variables.FanSpeedKeepSec)
              {
                SetDCFan1Level(7);
                SetDCFan2Level(7);
                SetFanCmd(7);
                TMR_SetVal(TMR_Fan, 0);
              }
              break;
            case 9:
              if ((tempT < (s16)E2Data.Variables.CoolFanDownTcm[0] degree && TMR_GetVal(TMR_Fan) > E2Data.Variables.FanSpeedKeepSec))
              {
                SetDCFan1Level(8);
                SetDCFan2Level(8);
                SetFanCmd(8);
                TMR_SetVal(TMR_Fan, 0);
              }
              break;
          default: 
              {
                SetDCFan2Level(5);
                SetDCFan1Level(5);
                SetFanCmd(5);
                TMR_SetVal(TMR_Fan, 0);
              } break;
          }
        }
        //制热  0
        //else if (OpMode == MD_HEAT && XCT_GetCurVal(&WV4)) 
        else if (OpMode == MD_HEAT) //暂时先把对WV4的条件去掉 10.10  
        {
          TMR_Start(TMR_Fan);
          if (INVComp.Tempture >= 75 degree)
          {
            maxFanLevel = 9;
            TMR_SetVal(TMR_Fan, 0);
          }
          else
          {
            if (TMR_GetVal(TMR_Fan) > 45)
            {
              TMR_SetVal(TMR_Fan, 0);
              if (MyTdef >= 20 degree)
                maxFanLevel = 1;
              else if (MyTdef >= 16 degree)
                maxFanLevel = 3;
              else if (MyTdef >= 10 degree)
                maxFanLevel = 5;
              else
              {
                if (E2Param.IndoorParamValue.RunMode == 1)
                  maxFanLevel = 7;
                else
                  maxFanLevel = 9;
              }
            }
          }
          
          if (   MyTao >= 25 degree 
            && OutdoorAttribute.HeatWaterType == USE_HEATWATER
            && INVComp.Tempture < 74 degree) 
          {
            if (maxFanLevel > 4)
            {
              maxFanLevel = 4;  
            }
          }
          
          SetDCFan1Level(maxFanLevel);
          SetDCFan2Level(maxFanLevel);
          SetFanCmd(maxFanLevel);
        }
      }
      else if (RunSts.Val == RS_DEFROST)
      {
        FAN_STS = FAN_DEFROST;
      }
      break;
    case FAN_DEFROST:
      if ((RunSts.Val == RS_DEFROST && RunSts.Step <= 1))
      {
        //进入除霜准备阶段,不对风机进行处理 0
        //由RS_Defrost进行处理  0
        TMR_Stop(TMR_Fan);
        TMR_SetVal(TMR_Fan, 0);
      }
      if (RunSts.Val == RS_DEFROST && RunSts.Step == 2)
      {
        //进入除霜阶段,接管 0
        TMR_Start(TMR_Fan);
        /*
        if (INVComp.Tempture >= 80 degree)
        {
          if (GetDCFan1Level() < 1)
          {
            SetFanCmd(1);
            SetDCFan1Level(1);
            SetDCFan2Level(1);
            TMR_SetVal(TMR_Fan, 0);
          }
        }
        else
        {
          if (MyTcm <= ((s16)E2Data.Variables.DefrostTcmFanOff) degree)
          //  && INVComp.ACCurrent <= (u16)((u16)E2Data.Variables.DefrostIcmFanOff * 10))
          {
            SetDCFan1Level(0);
            SetDCFan2Level(0);
            SetFanCmd(0);
            TMR_SetVal(TMR_Fan, E2Data.Variables.FanSpeedKeepSec);
          }
          else if ((MyTcm > (s16)((s16)E2Data.Variables.DefrostTcmFanOn degree))) 
          //    || INVComp.ACCurrent > (u16)((u16)E2Data.Variables.DefrostIcmFanOn * 10)))
          {
            if (GetDCFan1Level() < 9)
            {
              SetDCFan1Level(GetDCFan1Level() + 1);
              SetDCFan2Level(GetDCFan1Level());
              SetFanCmd(1);
              TMR_SetVal(TMR_Fan, 0);
            }
          }
        }
        */
      }
      
      if (RunSts.Val == RS_DEFROST && RunSts.Step > 2)  //如果不在除霜过程,归位 0
      {
        //如果是退出除霜过程,归位 0
        FAN_STS = FAN_INIT;
        TMR_Stop(TMR_Fan);
        TMR_SetVal(TMR_Fan, 0);
      }
      else if (RunSts.Val == RS_NORMAL)
      {
        TMR_Stop(TMR_Fan);
        TMR_SetVal(TMR_Fan, 0);
        FAN_STS = FAN_RUN;
      }
      break;
    default: 
      break;
  }
}



//风机自动运转 0
void FanControlSL_DC(void)
{
  s16 tempT = 0;
  static u16 tempTdefCnt = 0;
  static u16 tempTcmCnt = 0;
  static u16 DefrostCnt;
    static u8 FirstRun=1;
     static u16 TimeRunCount=0;
  switch (FAN_STS)
  {
    case FAN_INIT:
      if (TMR_Fan == 0)
        TMR_Fan = TMR_Get(TMR_1SEC, TMR_DIR_INC, TMR_STATE_RUNNING, 0); //获取定时器 0
      TMR_Stop(TMR_Fan);
      TMR_SetVal(TMR_Fan, 0);
      if (RunSts.Val == RS_DEFROST && RunSts.Step == 1)
        FAN_STS = FAN_DEFROST;
      else if (RunSts.Val == RS_OILRETURN && OpMode == MD_HEAT && RunSts.Step <= 2)
        FAN_STS = FAN_OILRETURN;
      else
        FAN_STS = FAN_RUN;
            
            FirstRun=1;
      break;
    case FAN_OFF:
    case FAN_RUN:
      if (   XCT_GetCurVal(&INVComp) == 0 rps
        && (RunSts.Val != RS_NORMAL || RunSts.Val != RS_STARTUP))
      {
                 TimeRunCount=0;
        FAN_STS = FAN_INIT; 
      }
      if (RunSts.Val == RS_NORMAL)
      {
        FAN_STS = FAN_RUN2;
        TMR_SetVal(TMR_Fan, E2Data.Variables.FanSpeedKeepSec);
      }
      else if (RunSts.Val == RS_DEFROST && RunSts.Step == 1)
        FAN_STS = FAN_DEFROST;
      else if (RunSts.Val == RS_OILRETURN && OpMode == MD_HEAT && RunSts.Step <= 2)
        FAN_STS = FAN_OILRETURN;
      break;
      
    case FAN_RUN2:
      if (XCT_GetCurVal(&INVComp) == 0 rps
        && (RunSts.Val != RS_NORMAL && RunSts.Val != RS_STARTUP && RunSts.Val != RS_OILRETURN && RunSts.Val != RS_PUMPDOWN))
      {
        FAN_STS = FAN_INIT;
        return;
      }
      else if (RunSts.Val == RS_NORMAL && (RunSts.Step == 5 || RunSts.Step == 6))
      {
        FAN_STS = FAN_INIT;
        return;
      }
      
      if (RunSts.Val == RS_NORMAL || RunSts.Val == RS_OILRETURN)
      {
        if (E2Param.IndoorParamValue.COPTestIdx)
          return;
        
        TMR_Start(TMR_Fan);
             
                //初始进入60s之内保持3档运行,等待频率稳定之后再调整转速 0
                if((TMR_GetVal(TMR_Fan)<(u16)(E2Data.Variables.FanSpeedKeepSec+60))&&(FirstRun==1))
                {
                    SetFanCmd(3);
                    SetDCFan1Level(3);
                    SetDCFan2Level(3);
                     LastFanLevel=3;
                    return ;
                }

                if(TMR_GetVal(TMR_Fan)<E2Data.Variables.FanSpeedKeepSec)
                {
                    return ;
                }

        //制冷  0
        if (OpMode == MD_COOL)
        {
                    if(XCT_GetCurVal(&INVComp)<=50 rps)
                    {
                        if (MyTao <= (s16)30 degree)
                        {
                            if(MyTcm<=(s16)30 degree)
                            {
                                FanLevelRun=3;
                
                            }
                            else
                            {
                                FanLevelRun=5;
                            }
                        }
                        else
                        {
                            if(MyTcm<=(s16)30 degree)
                            {
                                FanLevelRun=5;
                            }
                            else
                            {
                                FanLevelRun=6;
                            }
                        }
                    }
                    else if(XCT_GetCurVal(&INVComp)<=55 rps)
                    {
                        if (MyTao <= (s16)30 degree)
                        {
                            if(MyTcm<=(s16)30 degree)
                            {
                                FanLevelRun=4;
                
                            }
                            else
                            {
                                FanLevelRun=5;
                            }
                        }
                        else
                        {
                            if(MyTcm<=(s16)30 degree)
                            {
                                FanLevelRun=5;
                            }
                            else
                            {
                                FanLevelRun=6;
                            }
                        }
                    }
                   else if(XCT_GetCurVal(&INVComp)<=60 rps)
                   {
                       if (MyTao <= (s16)30 degree)
                       {
                           if(MyTcm<=(s16)30 degree)
                           {
                               FanLevelRun=4;
                               
                           }
                           else
                           {
                               FanLevelRun=6;
                           }
                       }
                       else
                       {
                           if(MyTcm<=(s16)30 degree)
                           {
                               FanLevelRun=5;
                           }
                           else
                           {
                               FanLevelRun=6;
                           }
                       }
                   }
                  else
                  {
                      if (MyTao <= (s16)30 degree)
                      {
                          if(MyTcm<=(s16)32 degree)
                          {
                              FanLevelRun=4;
                              
                          }
                          else
                          {
                              FanLevelRun=6;
                          }
                      }
                      else
                      {
                          if(MyTcm<=(s16)32 degree)
                          {
                              FanLevelRun=5;
                          }
                          else
                          {
                              FanLevelRun=6;
                          }
                      }
                  }

                   if (INVComp.Tempture >= 80 degree)
                  {
                    FanLevelRun=6;
                  }
                 
                  if(LastFanLevel!=FanLevelRun)
                  {
                         TimeRunCount++;
                         if(TimeRunCount>=400)
                         {
                            TimeRunCount=0;
                            LastFanLevel=FanLevelRun;
                            FirstRun=0;
                            SetFanCmd(FanLevelRun);
                            SetDCFan1Level(FanLevelRun);
                            SetDCFan2Level(FanLevelRun);
                            
                            TMR_SetVal(TMR_Fan, 0);
                         }
                            
                 }
                  else
                    TimeRunCount=0;
                    
        }
        //制热  0
        //else if (OpMode == MD_HEAT && XCT_GetCurVal(&WV4)) 
        else if (OpMode == MD_HEAT) //暂时先把对WV4的条件去掉 10.10  
        {
          TMR_Start(TMR_Fan);
                    if(XCT_GetCurVal(&INVComp)<=50 rps)
                    {
                        if (MyTao <= 5 degree)
                        {
                            if(MyTcm < 3 degree)
                            {
                                FanLevelRun=3;
                                
                            }
                            else
                            {
                                FanLevelRun=2;
                            }
                        }
                        else
                        {
                            if(MyTcm < 3 degree)
                            {
                                FanLevelRun=3;
                                
                            }
                            else
                            {
                                FanLevelRun=2;
                            }
                        }
                    }
                    else if(XCT_GetCurVal(&INVComp)<=60 rps)
                    {
                        if (MyTao <= 5 degree)
                        {
                            if(MyTcm < 3 degree)
                            {
                                FanLevelRun=4;
                                
                            }
                            else
                            {
                                FanLevelRun=3;
                            }
                        }
                        else
                        {
                            if(MyTcm < 3 degree)
                            {
                                FanLevelRun=4;
                                
                            }
                            else
                            {
                                FanLevelRun=3;
                            }
                        }
                    }
                   else if(XCT_GetCurVal(&INVComp)<=70 rps)
                   {
                        if (MyTao <= 5 degree)
                        {
                            if(MyTcm < 3 degree)
                            {
                                FanLevelRun=5;
                                
                            }
                            else
                            {
                                FanLevelRun=4;
                            }
                        }
                        else
                        {
                            if(MyTcm < 3 degree)
                            {
                                FanLevelRun=4;
                                
                            }
                            else
                            {
                                FanLevelRun=3;
                            }
                        }
                    }
                  else
                  {
                        if (MyTao <= 5 degree)
                        {
                            if(MyTcm < 3 degree)
                            {
                                FanLevelRun=6;
                                
                            }
                            else
                            {
                                FanLevelRun=4;
                            }
                        }
                        else
                        {
                            if(MyTcm < 3 degree)
                            {
                                FanLevelRun=5;
                                
                            }
                            else
                            {
                                FanLevelRun=4;
                            }
                        }
                    }

                  if (INVComp.Tempture >= 80 degree)
                  {
                    FanLevelRun=6;
                  }
                  
                 if(LastFanLevel!=FanLevelRun)
                 {
                        TimeRunCount++;
                        if(TimeRunCount>=400)
                        {
                           TimeRunCount=0;
                           LastFanLevel=FanLevelRun;
                           FirstRun=0;
                           SetFanCmd(FanLevelRun);
                           SetDCFan1Level(FanLevelRun);
                           SetDCFan2Level(FanLevelRun);
                           
                           TMR_SetVal(TMR_Fan, 0);
                        }
                       
                 }
                 else
                   TimeRunCount=0;


        }
      }
      else if (RunSts.Val == RS_DEFROST)
      {
        FAN_STS = FAN_DEFROST;
      }
      break;
    case FAN_DEFROST:
      if ((RunSts.Val == RS_DEFROST && RunSts.Step <= 1))
      {
        //进入除霜准备阶段,不对风机进行处理 0
        //由RS_Defrost进行处理  0
        TMR_Stop(TMR_Fan);
        TMR_SetVal(TMR_Fan, 0);
      }
      if (RunSts.Val == RS_DEFROST && RunSts.Step == 2)
      {
        //进入除霜阶段,接管 0
        TMR_Start(TMR_Fan);
        /*
        if (INVComp.Tempture >= 80 degree)
        {
          if (GetDCFan1Level() < 1)
          {
            SetFanCmd(1);
            SetDCFan1Level(1);
            SetDCFan2Level(1);
            TMR_SetVal(TMR_Fan, 0);
          }
        }
        else
        {
          if (MyTcm <= ((s16)E2Data.Variables.DefrostTcmFanOff) degree)
          //  && INVComp.ACCurrent <= (u16)((u16)E2Data.Variables.DefrostIcmFanOff * 10))
          {
            SetDCFan1Level(0);
            SetDCFan2Level(0);
            SetFanCmd(0);
            TMR_SetVal(TMR_Fan, E2Data.Variables.FanSpeedKeepSec);
          }
          else if ((MyTcm > (s16)((s16)E2Data.Variables.DefrostTcmFanOn degree))) 
          //    || INVComp.ACCurrent > (u16)((u16)E2Data.Variables.DefrostIcmFanOn * 10)))
          {
            if (GetDCFan1Level() < 6)
            {
              SetDCFan1Level(GetDCFan1Level() + 1);
              SetDCFan2Level(GetDCFan1Level());
              SetFanCmd(1);
              TMR_SetVal(TMR_Fan, 0);
            }
          }
        }
        */
      }
      
      if (RunSts.Val == RS_DEFROST && RunSts.Step > 2)  //如果不在除霜过程,归位 0
      {
        //如果是退出除霜过程,归位 0
        FAN_STS = FAN_INIT;
        TMR_Stop(TMR_Fan);
        TMR_SetVal(TMR_Fan, 0);
      }
      else if (RunSts.Val == RS_NORMAL)
      {
        TMR_Stop(TMR_Fan);
        TMR_SetVal(TMR_Fan, 0);
        FAN_STS = FAN_RUN;
      }
      break;
    default: 
      break;
  }
}
void FanControlSL(void)
{
    if(OutdoorAttribute.FanType == DCFAN)
    {
        FanControlSL_DC();
    }
    else
    {
        FanControlSL_AC();
    }
}

