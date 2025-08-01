#include "r_cg_macrodriver.h"
#include "systimer.h"
#include "mytypedefine.h"
#include "IdrFanCtrl.h"
#include "DIO.h"
#include "ChInvCompDriver.h"
#include "RunStsmk.h"
#include "myEnumTypesDefine.h"
#include "mdmake.h"
#include "Sensors.h"
#include "OtherLoadControl.h"

typedef enum
{
  IDRFAN_INIT,
  IDRFAN_OFF,
  IDRFAN_RUN,
  IDRFAN_RUN2,
  IDRFAN_DEFROST,
  IDRFAN_COOLDEFROST,
  IDRFAN_HEATDEFROST,
  IDRFAN_OILRETURN,
} IdrFanSts_t;

static IdrFanSts_t IdrFanSts = IDRFAN_INIT;
u16 u16Dg0 = 0; //debug,Leo

TTMR *Tmr_IdrFan;

void IdrFanControl(void)
{
  s16 tempT = 0;
  static u16 tempTdefCnt = 0;
  static u16 tempTcmCnt = 0;
  static u16 DefrostCnt = 0;

  u16Dg0 = (u8)IdrFanSts; //debug,Leo
  
  switch (IdrFanSts)
  {
    case IDRFAN_INIT:
      if (Tmr_IdrFan == 0)
        Tmr_IdrFan = TMR_Get(TMR_1SEC, TMR_DIR_INC, TMR_STATE_RUNNING, 0); //获取定时器 0
      TMR_Stop(Tmr_IdrFan);
      TMR_SetVal(Tmr_IdrFan, 0);
      /* 
      if (RunSts.Val == RS_DEFROST && RunSts.Step == 1)
        FAN_STS = FAN_DEFROST;
      else if (RunSts.Val == RS_OILRETURN && OpMode == MD_HEAT && RunSts.Step <= 2)
        FAN_STS = FAN_OILRETURN;
      else
        FAN_STS = FAN_RUN;
      */
      IdrFanSts = IDRFAN_RUN;
      break;
    case IDRFAN_OFF:
    case IDRFAN_RUN:
      if (   XCT_GetCurVal(&INVComp) == 0 rps
          && (RunSts.Val != RS_NORMAL || RunSts.Val != RS_STARTUP))
      {
        IdrFanSts = IDRFAN_INIT;
      }
          
      //if (RunSts.Val == RS_NORMAL)  
      if ( RunSts.Val >= RS_STARTUP ) 
      {
        IdrFanSts = IDRFAN_RUN2;
        //TMR_SetVal(TMR_Fan, E2Data.Variables.FanSpeedKeepSec); 
        TMR_SetVal(Tmr_IdrFan, 10); 
      }
      /* 
      else if (RunSts.Val == RS_DEFROST && RunSts.Step == 1)
        IdrFanSts = IDRFAN_DEFROST;
      else if (RunSts.Val == RS_OILRETURN && OpMode == MD_HEAT && RunSts.Step <= 2)
        IdrFanSts = IDRFAN_OILRETURN;
      */
      break;

    case IDRFAN_RUN2:
      if (   XCT_GetCurVal(&INVComp) == 0 rps
          && (   RunSts.Val != RS_NORMAL 
              //&& RunSts.Val != RS_STARTUP    
              //&& RunSts.Val != RS_OILRETURN  
              //&& RunSts.Val != RS_PUMPDOWN   
              )) 
      {
        //IdrFanSts = IDRFAN_INIT; 
        //return;
      }
      else if (RunSts.Val == RS_NORMAL && (RunSts.Step == 5 || RunSts.Step == 6))
      {
        IdrFanSts = IDRFAN_INIT;
        return;
      }

#if 0
      //if (RunSts.Val == RS_NORMAL || RunSts.Val == RS_OILRETURN) 
      //if ( RunSts.Val == RS_NORMAL )  
      if ( RunSts.Val >= RS_STARTUP ) 
      {
        //if (E2Param.IndoorParamValue.COPTestIdx)
        //  return;

        TMR_Start(Tmr_IdrFan);

        //制冷  0
        if ( OpMode == MD_COOL )
        {
          //if ( E2Data.Variables.UsePressureLow )
          {
            if ( MyTs < MyTindoor )
            {
              SetIdrFanCmd(1); 
            }
          }
          
        }
//#if 0  //制热屏蔽,0
        //制热  0
        //else if (OpMode == MD_HEAT && XCT_GetCurVal(&WV4))
        else if (OpMode == MD_HEAT) //暂时先把对WV4的条件去掉 10.10
        {
          SetIdrFanCmd(1); 
        }
      }
      //else if ( RunSts.Val == RS_DEFROST ) 
      else if ( RunSts.Val == RS_COOL_DEFROST ) 
      {
        //FAN_STS = FAN_DEFROST; 
        IdrFanSts = IDRFAN_COOLDEFROST;
      }
      else if ( RunSts.Val == RS_HEAT_DEFROST )  
      {
        IdrFanSts = IDRFAN_HEATDEFROST;
      }
#endif

      //append,Leo
      if ( RunSts.Val == RS_COOL_DEFROST ) 
      {
        //FAN_STS = FAN_DEFROST; 
        IdrFanSts = IDRFAN_COOLDEFROST;
      }
      else if ( RunSts.Val == RS_HEAT_DEFROST )  
      {
        IdrFanSts = IDRFAN_HEATDEFROST;
      }
      else if ( RunSts.Val >= RS_STARTUP ) 
      {
        TMR_Start(Tmr_IdrFan);

        //制冷  0
        if ( OpMode == MD_COOL )
        {
          //if ( E2Data.Variables.UsePressureLow )
          {
            if ( MyTs < MyTindoor )
            {
              SetIdrFanCmd(1); 
            }
          }
        } 
        //制热  0
        //else if (OpMode == MD_HEAT && XCT_GetCurVal(&WV4))
        else if (OpMode == MD_HEAT) //暂时先把对WV4的条件去掉 10.10
        {
          SetIdrFanCmd(1); 
        }
      }

      //end,append,Leo

      break;
    //case FAN_DEFROST: 
    case IDRFAN_COOLDEFROST: 
      //TMR_Stop(Tmr_IdrFan); 
      //TMR_SetVal(Tmr_IdrFan, 0);
      
      if (RunSts.Val == RS_NORMAL) 
      {
        TMR_Stop(Tmr_IdrFan);
        TMR_SetVal(Tmr_IdrFan, 0);
        IdrFanSts = IDRFAN_RUN;
      }
      break;
    case IDRFAN_HEATDEFROST:
      if (RunSts.Val == RS_NORMAL) 
      {
        TMR_Stop(Tmr_IdrFan);
        TMR_SetVal(Tmr_IdrFan, 0);
        IdrFanSts = IDRFAN_RUN;
      }
      break;
    default:
      break;
  }
}

void SetIdrFanCmd(u8 level)
{
  if ( level ) 
  {
    XCT_SetAutoVal(&IdrACFan, 1);
  }
  else 
  {
    XCT_SetAutoVal(&IdrACFan, 0);
  }
}

