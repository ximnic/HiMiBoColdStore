#include "r_cg_macrodriver.h"
#include "SEEV_Control.h"
#include "MyTypedefine.h"
#include "ChInvCompDriver.h"
#include "RunStsMk.h"
#include "Sensors.h"
#include "indoorProxy.h"
#include "MdMake.h"
#include "outdoorProxy.h"
#include "ErrorManager.h"
#include "BitIO.h"
#include "EEValue1.h"
#include "ControlAlg.h"
#include "FuzzyProtect.h"
#include "EeValue1.h"
#include "macrodefine.h"
#include "DIO.h"
#include "Pmvdriver.h"

#define SEEV_TD_CONTROL  0

typedef enum
{
  SEEV_INIT,
  SEEV_STOP,
  SEEV_RUN,
} SeevStatus_E;

CreateActuator(SEEVProtectObj, 1);

u8 EEV_OffsetEnable = 0;
static u8 SeevStatus;
static u16 SeevTimer;
static s16 SeevTdTarget;
static s16 SeevFinalTarget;

static void SEEVProtectObj_Init(void)
{
  TAlgConfig AlgConfig;
  AlgConfig.PID.Err.Range_Min      = -60;   // -800
  AlgConfig.PID.Err.Range_Max      =  60;   //  800
  AlgConfig.PID.Err.DeadRange_Min  = -5;    //  -25
  AlgConfig.PID.Err.DeadRange_Max  =  5;    //   25
  AlgConfig.PID.DErr.Range_Min     = -50;    // -150
  AlgConfig.PID.DErr.Range_Max     =  50;    //  150
  AlgConfig.PID.DErr.DeadRange_Min = -5;    //  -10
  AlgConfig.PID.DErr.DeadRange_Max =  5;    //   10
  AlgConfig.PID.Cd_Div = 1;
  AlgConfig.PID.Cd_Mul = 3;
  AlgConfig.PID.Gain_Div = 10;    //100
  AlgConfig.PID.Gain_Mul = 1;     //68
  SEEVProtectObj.AddNewObj(SEEV_TD_CONTROL, CA_SEL_DEC);
  SEEVProtectObj.ConfigObj(SEEV_TD_CONTROL, CA_TYPE_PID, &AlgConfig);
}

static void SEEVProtectObj_GetObjParam(u8 id, TObjParam *p)
{
  s16 target;
  switch (id)
  {
    case SEEV_TD_CONTROL:
      if (((RunSts.Val == RS_NORMAL && (RunSts.Step == 2 || RunSts.Step == 1))
           || RunSts.Val == RS_OILRETURN))
      {
        //更改 2019年3月17日,新增一个区段,在出水温度高的情况下降低开阀的步数  0
        //if (IU.IDs[0]._Teo <= 48 degree) 
        if (0) 
          target = (s16)E2Data.Variables.HeatSeevTdTarget degree;
        else
          target = ((s16)E2Data.Variables.HeatSeevTdTarget - 4) degree;

        //p->Err = MyTd - IU.IDs[0]._Teo - target; 
        p->Err = MyTd - IU.IDs[0]._Tindoor - target; 
      }
      else
      {
        p->Err = CA_INVALID_VALUE;
      }
      break;
    default:
      break;
  }
}

static void SEEVProtectObj_GetActParam(TActParam *p)
{
  if (p == 0) return;
  if (p->IsReset) return;
  p->CurrentPos = 0;
  p->MaxPos = CA_INVALID_VALUE;
  p->MinPos = CA_INVALID_VALUE;
}

void SEEV_Control(void)
{
  static u16 Period = 0, SeevMinTar = 0;
  static u8 SeevState = 0;
  static u8 SeevStateCool = 0;
  static s16 SeevMaxTar = 0;
  static u16 TaoContinueTime = 0;
  u16 temp = 0;
  
  switch (SeevStatus)
  {
    case SEEV_INIT:
      if (RunSts.Val == RS_THERMOFF)
      {
        SEEVProtectObj.Init();
        SEEVProtectObj.Reset();
        SeevStatus = SEEV_STOP;
      }
      break;
      
    case SEEV_STOP:
      if (RunSts.Val >= RS_STARTUP
          && (OpMode == MD_HEAT || OpMode == MD_COOL)
          && RunSts.Val != RS_HEAT_DEFROST)
      {
        SeevStatus = SEEV_RUN;
        SeevState = 0;
        SeevStateCool = 0;
      }
      else if (RunSts.Val == RS_ERROROFF)
      {
        SeevStatus = SEEV_INIT;
      }
      break;
      
    case SEEV_RUN:
      if (E2Param.IndoorParamValue.COPTestIdx)
        return;
      if (  (RunSts.Val == RS_NORMAL && RunSts.Step != 5)
            || (RunSts.Val == RS_STARTUP)
            || (RunSts.Val == RS_OILRETURN))
      {
        if (XCT_GetCurVal(&INVComp) > 0 rps)
        {
          if (SeevState == 0)
          {
            if (MyTao < (s16)E2Data.Variables.HeatSeevCanOpenTemp degree)
            {
              TaoContinueTime++;
              if (TaoContinueTime >= 10 * 40)
                TaoContinueTime = 10 * 40;
            }
            else
              TaoContinueTime = 0;

            if (  OpMode == MD_HEAT
                  && (s16)MyTd > (s16)((s16)E2Data.Variables.HeatSeevStartTd degree)
                  /* && (s16)(MyTd - IU.IDs[0]._Teo) >= 25 degree */ 
                  && TaoContinueTime >= 10 * 40)
            {
              TaoContinueTime = 0;
              SeevState = 1;
            }
          }
          else
          {
            TaoContinueTime = 0;
            if (  /* (s16)(MyTd - IU.IDs[0]._Teo) <= (s16)((s16)E2Data.Variables.HeatSeevStopTd degree) */ 
                  0 
                  ||  MyTao > (s16)(E2Data.Variables.HeatSeevCanOpenTemp + 5) degree)
            {
              SeevState = 0;
            }
          }

          if (OpMode == MD_HEAT)
          {
            if (SeevState)
            {
              Period = E2Data.Variables.HeatSeevCtrlPeriod;

              SeevMinTar = E2Data.Variables.HeatSeevTdMin;  //最低60

              SeevState = 1;
              if (SeevTimer == 0)
              {
                SEEVProtectObj.Restart();
                SeevTdTarget = SEEVProtectObj.DoObj(SEEV_TD_CONTROL);

                if ((u16)SeevTdTarget != CA_INVALID_VALUE)
                {
                  //两者比较,应以大数作为保护值 0
                  SeevFinalTarget = SeevTdTarget;
                }
                else
                {
                  SeevFinalTarget = 0;
                }

                if (SeevFinalTarget > 30)
                  SeevFinalTarget = 30;
                else if (SeevFinalTarget < -25)
                  SeevFinalTarget = -25;

                if (GetCurVal(&PMV2) == 0) // && SeevFinalTarget > 0)
                {
                  SetAutoVal(&PMV2, E2Data.Variables.HeatSeevStardPls);  //初始100PLS
                  SeevTimer = (Period + 20) * 40;                            //时间缩短到1min
                  EEV_OffsetEnable = 0;
                }
                else if (GetCurVal(&PMV2) > 0)
                {
                  SeevTimer = Period * 40;

                  if (MyTd >= 100 degree) SeevMaxTar = (u16)E2Data.Variables.HeatSeevMaxPls3 * 2;
                  else if (MyTd >= 90 degree) SeevMaxTar = (u16)E2Data.Variables.HeatSeevMaxPls2 * 2;
                  else SeevMaxTar = (u16)E2Data.Variables.HeatSeevMaxPls1 * 2;

                  if ((s16)(GetCurVal(&PMV2) >= SeevMinTar))
                  {
                    if ((s16)(GetCurVal(&PMV2) + SeevFinalTarget) > SeevMaxTar)
                    {
                      SetAutoVal(&PMV2, SeevMaxTar);
                    }
                    else if ((s16)(GetCurVal(&PMV2) + SeevFinalTarget) < SeevMinTar)
                    {
                      SetAutoVal(&PMV2, SeevMinTar);
                    }
                    else
                    {
                      SetAutoVal(&PMV2, SeevFinalTarget + GetCurVal(&PMV2));
                    }
                  }
                  else
                  {
                    SetAutoVal(&PMV2, GetCurVal(&PMV2) + 5);
                  }
                }
                else
                {
                  SeevTimer = Period * 40;
                }
              }
              else
              {
                SeevTimer--;
              }
            }
            else
            {
              SeevState = 0;
              SetAutoVal(&PMV2, 0);
              SeevTimer = Period * 40;
              SEEVProtectObj.Reset();
            }
          }

          if (OpMode == MD_COOL)
          {
            //SetAutoVal(&PMV2, 0); 
            /*
            制冷,辅阀需要开放出来,0
            */
            //if (0) 
            if (1) 
            {
              if (SeevStateCool == 0)
              {
                SetAutoVal(&PMV2, 0);
                SeevTimer = 0;
                if (RunSts.Val == RS_NORMAL && RunSts.Step != 5 && MyTd >= 65 degree)
                {
                  SeevStateCool = 1;
                }
              }
              else if (SeevStateCool == 1)
              {
                if (SeevTimer == 0)
                {
                  SeevTimer = 30 * 40;
                  temp = GetCurVal(&PMV2);
                  if (MyTd >= 65 degree)
                  {
                    if (temp < 60)
                    {
                      SetAutoVal(&PMV2, temp + 15);
                    }
                    else
                    {
                      if ((temp + 5) < 180)
                      {
                        SetAutoVal(&PMV2, temp + 5);
                      }
                      else
                      {
                        SetAutoVal(&PMV2, 180);
                      }
                    }
                  }
                  else if (MyTd >= 60 degree && MyTd < 65 degree)
                  {

                  }
                  else if (MyTd >= 50 degree && MyTd < 60 degree)
                  {
                    if (temp > 60)
                    {
                      SetAutoVal(&PMV2, temp - 5);
                    }
                    else
                    {
                      SetAutoVal(&PMV2, 60);
                    }
                  }
                  else if (MyTd < 50 degree)
                  {
                    if (temp > 60)
                    {
                      SetAutoVal(&PMV2, 60);
                    }
                    else
                    {
                      if ((s16)(temp - 3) > 0)
                      {
                        SetAutoVal(&PMV2, temp - 3);
                      }
                      else
                      {
                        SetAutoVal(&PMV2, 0);
                        SeevStateCool = 0;
                      }
                    }
                  }
                }
                else
                {
                  SeevTimer--;
                }
              }
            }
            else
            {
              SeevTimer = 0;
              SeevStateCool = 0;

              if (RunSts.Val == RS_NORMAL && RunSts.Step != 5)
              {
                SetAutoVal(&PMV2, 0);
              }
            }
          }
        }
        else
        {
          SeevState = 0;
          SeevStateCool = 0;
          SeevTimer = Period * 40;
          SetAutoVal(&PMV2, 0);
          SEEVProtectObj.Reset();
        }
      }
      else if (RunSts.Val == RS_HEAT_DEFROST)
      {
        SeevStateCool = 0;
        SeevState = 0;
        SeevTimer = Period * 40;
        if (RunSts.Step < 3)
        {
          SetAutoVal(&PMV2, 0);
        }
        else
        {
          if (GetCurVal(&PMV2) > 0)
          {
            SeevState = 1;
          }
        }
        SEEVProtectObj.Reset();
      }
      else
      {
        SeevStateCool = 0;
        SeevState = 0;
        SeevTimer = Period * 40;
        SEEVProtectObj.Reset();
        SetAutoVal(&PMV2, 0);
        SeevStatus = SEEV_INIT;
      }
      break;
    default:
      break;
  }
}

