#include "r_cg_macrodriver.h"
#include "MyTypedefine.h"
#include "EEV_Control.h"
#include "PmvDriver.h"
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
#include "Dio.h"
#include "EeValue1.h"
#include "Seev_control.h"

typedef enum
{
  LEVSTS_INIT       = 0,
  LEVSTS_STARTRESET = 1,
  LEVSTS_RESETTING  = 2,
  LEVSTS_STOP       = 3,
  LEVSTS_RUNNING    = 4
} TLEV_STS;

enum
{
  LEV_INIT = 0,
  LEV_SHH  = 2,
  LEV_TD_LOW = 3,
  LEV_TD_HIGH = 4,
  LEV_MIN_LIMIT = 7,
};

#define DETA_TSH_HEAT_MAX   5
#define TSH_HEAT_MAX        12

#define EEV_SHS_COOLING   0
#define EEV_LOW_PROTECT   1
#define EEV_HIGH_PROTECT  2


CreateActuator(EEVProtectObj, 3);

s16 ProtectTarget;

s16 CoolShsTarget;
s16 CoolShsKd;
u8  EevReason;
s16 HeatShsPls;

static u8 LpState;
static u16 LpCnt;

static u16 EevShLowCnt;
static u16 EevShHighCnt;
static u16 EevTdHighCnt;

static u16 EEVMinPls;

static TLEV_STS LEV_STS = LEVSTS_INIT;
static u8 resetFinish = 0;

static s16 formalTemp = 0x0fff;
s16 FormalTempTd = 150;

static s16 getSHS_HEATING(s16 tempTao, s16 tempInvRPS, u8 typeHP);
void ResetEEVToOffStep(void);
static void getCoolSHS_Kd(s16 tempTd);
static s16 TdHighPrct;

static void EEVProtectObj_Init(void)
{
  TAlgConfig AlgConfig;
  AlgConfig.PID.Err.Range_Min      = -100;   // -800
  AlgConfig.PID.Err.Range_Max      =  60;   //  800
  AlgConfig.PID.Err.DeadRange_Min  =  -10;    //  -25
  AlgConfig.PID.Err.DeadRange_Max  =   10;    //   25
  AlgConfig.PID.DErr.Range_Min     =  -3;    // -150
  AlgConfig.PID.DErr.Range_Max     =   3;    //  150
  AlgConfig.PID.DErr.DeadRange_Min =  -1;    //  -10
  AlgConfig.PID.DErr.DeadRange_Max =   1;    //   10

  AlgConfig.PID.Cd_Div = 1;
  AlgConfig.PID.Cd_Mul = 125;
  AlgConfig.PID.Gain_Div = 60;   //100
  AlgConfig.PID.Gain_Mul = 1;   //68
  EEVProtectObj.AddNewObj(EEV_SHS_COOLING, CA_SEL_DEC);
  EEVProtectObj.ConfigObj(EEV_SHS_COOLING, CA_TYPE_PID, &AlgConfig);

  AlgConfig.PID.Err.Range_Min      = -60;   // -800
  AlgConfig.PID.Err.Range_Max      =  60;   //  800
  AlgConfig.PID.Err.DeadRange_Min  =  -10;    //  -25
  AlgConfig.PID.Err.DeadRange_Max  =   10;    //   25
  AlgConfig.PID.DErr.Range_Min     =  -3;    // -150
  AlgConfig.PID.DErr.Range_Max     =   3;    //  150
  AlgConfig.PID.DErr.DeadRange_Min =  -1;    //  -10
  AlgConfig.PID.DErr.DeadRange_Max =   1;    //   10
  AlgConfig.PID.Cd_Div = 1;
  AlgConfig.PID.Cd_Mul = 5;
  AlgConfig.PID.Gain_Div = 30;   
  AlgConfig.PID.Gain_Mul = 1;   
  EEVProtectObj.AddNewObj(EEV_LOW_PROTECT, CA_SEL_DEC);
  EEVProtectObj.ConfigObj(EEV_LOW_PROTECT, CA_TYPE_PID, &AlgConfig);

  AlgConfig.PID.Err.Range_Min      =  -60;     //-50             //  -50
  AlgConfig.PID.Err.Range_Max      =   60;     // 50             //   50
  AlgConfig.PID.Err.DeadRange_Min  =  -10;     //-10             // -10
  AlgConfig.PID.Err.DeadRange_Max  =   20;     // 20             //  20
  AlgConfig.PID.DErr.Range_Min     =  -3;     //-50             // -50
  AlgConfig.PID.DErr.Range_Max     =   3;     // 20             //  20
  AlgConfig.PID.DErr.DeadRange_Min =  -1;     //-10             // -10
  AlgConfig.PID.DErr.DeadRange_Max =   1;     // 10             //  10
  AlgConfig.PID.Cd_Div = 1;
  AlgConfig.PID.Cd_Mul = 5;
  AlgConfig.PID.Gain_Div = 30;
  AlgConfig.PID.Gain_Mul = 2;
  EEVProtectObj.AddNewObj(EEV_HIGH_PROTECT, CA_SEL_DEC);
  EEVProtectObj.ConfigObj(EEV_HIGH_PROTECT, CA_TYPE_PID, &AlgConfig);

  CoolShsTarget = (s16)E2Data.Variables.CoolEEVInitTarget degree;
  CoolShsKd = ((s16)E2Data.Variables.CoolEEVKdCrct[3] - 10) degree;
}

static void EEVProtectObj_GetObjParam(u8 id, TObjParam *p)
{
  s16 target = 0;
  s16 TdefUseTemp = 0;
  
  switch (id)
  {
    case EEV_SHS_COOLING:
      if (OpMode == MD_COOL && ((RunSts.Val == RS_NORMAL && (RunSts.Step == 2 || RunSts.Step == 1))
                                || RunSts.Val == RS_OILRETURN))
      {
        target = CoolShsTarget + CoolShsKd;
        if (target > 6 degree) target = 6 degree;

        //p->Err = (MyTs - MyTliq)  - target;
        if(E2Data.Variables.UsePressureLow)
          p->Err = (MyTs - MyPs_t) - target;
        else
          //p->Err = (MyTs - MyTliq) - target; 
          p->Err = (MyTs - MyTidrEm) - target; 

        if (p->Err < -5 degree || p->Err > 8 degree)
        {
          //p->Gain_Div = (s16)E2Data.Variables.HeatPmvMul * 10; //推荐值2  //默认值30 --- 200 外:[10]
          p->Gain_Div = (s16)E2Data.Variables.CoolPmvMul * 10; //推荐值2  //默认值30 --- 200 外:[325] 
          p->Gain_Mul = (s16)4;
          //p->Cd_Mul = (s16)E2Data.Variables.HeatPmvDiv;  //默认125 外:[13]
          p->Cd_Mul = (s16)E2Data.Variables.CoolPmvDiv;  //默认125 外:[326]
          p->Cd_Div = 2;
        }
        else if (p->Err < -2 degree || p->Err > 2 degree)
        {
          //p->Gain_Div = (s16)E2Data.Variables.HeatPmvMul * 10; //推荐值2  //默认值30 --- 200
          p->Gain_Div = (s16)E2Data.Variables.CoolPmvMul * 10; //推荐值2  //默认值30 --- 200 
          p->Gain_Mul = (s16)2;
          //p->Cd_Mul = (s16)E2Data.Variables.HeatPmvDiv;  //默认125
          p->Cd_Mul = (s16)E2Data.Variables.CoolPmvDiv;  //默认125 
          p->Cd_Div = 2;
        }
        else
        {
          //p->Gain_Div = E2Data.Variables.HeatPmvMul * 10; //推荐值2  //默认值30 --- 200
          p->Gain_Div = E2Data.Variables.CoolPmvMul * 10; //推荐值2  //默认值30 --- 200 
          p->Gain_Mul = 1;
          //p->Cd_Mul = (s16)E2Data.Variables.HeatPmvDiv;  //默认125
          p->Cd_Mul = (s16)E2Data.Variables.CoolPmvDiv;  //默认125 
          p->Cd_Div = 1;
        }
      }
      else if (OpMode == MD_HEAT &&  ((RunSts.Val == RS_NORMAL && (RunSts.Step == 2 || RunSts.Step == 1))
                                      || RunSts.Val == RS_OILRETURN))
      {
        target = getSHS_HEATING(MyTao, INVComp.Current, 0);

        if(E2Data.Variables.UsePressureLow)
          TdefUseTemp = MyPs_t;
        else
          //TdefUseTemp = MyTdef; 
          //TdefUseTemp = MyToutDef; 
          if ( SNS_ToutDef.isRev ) TdefUseTemp = MyTcm; 

        p->Err = (MyTs - TdefUseTemp) - target;

        if (EevShLowCnt >= 30)
        {
          p->Gain_Div = (s16)E2Data.Variables.HeatPmvMul * 10; //推荐值2  //默认值30 --- 200
          p->Gain_Mul = (s16)4; //降速增加3倍 0
          p->Cd_Mul = E2Data.Variables.HeatPmvDiv;  //默认125
          p->Cd_Div = 2; //不增加 0
        }
        else if (EevShHighCnt >= 19)
        {
          if (MyTao > -17 degree)
          {
            p->Gain_Div = (s16)E2Data.Variables.HeatPmvMul * 10; //扩大4倍 0
            p->Gain_Mul = (s16)3;
            p->Cd_Mul = E2Data.Variables.HeatPmvDiv;  //默认125
            p->Cd_Div = 2;
          }
          else
          {
            p->Gain_Div = (s16)E2Data.Variables.HeatPmvMul * 10; //扩大4倍 0
            p->Gain_Mul = (s16)2;
            p->Cd_Mul = E2Data.Variables.HeatPmvDiv;  //默认125,减小微分比例 0
            p->Cd_Div = 2;
          }
        }
        else
        {
          if (MyTao > (s16) - 17 degree && MyTao <= (s16) - 10 degree)
          {
            if (MyTd < (s16)101 degree)
            {
              if ((MyTs - TdefUseTemp) > (s16) - 2 degree)
              {
                p->Gain_Div = (s16)E2Data.Variables.HeatPmvMul * 20; //推荐值2  //默认值 0
                p->Gain_Mul = (s16)1;
                p->Cd_Mul   = (s16)E2Data.Variables.HeatPmvDiv;  //默认125
                p->Cd_Div   = 1;
              }
              else
              {
                p->Gain_Div = (s16)E2Data.Variables.HeatPmvMul * 10; //推荐值2  //默认值30 --- 200
                p->Gain_Mul = 2;
                p->Cd_Mul = (s16)E2Data.Variables.HeatPmvDiv;  //默认125  ,速度加快一点 0
                p->Cd_Div = 1;
              }
            }
            else
            {
              p->Gain_Div = (s16)E2Data.Variables.HeatPmvMul * 10; //推荐值2  //默认值30 --- 200
              p->Gain_Mul = 2;
              p->Cd_Mul = (s16)E2Data.Variables.HeatPmvDiv * 2; //默认125
              p->Cd_Div = 1;
            }
          }
          else if (MyTao > -10 degree && MyTao <= 5 degree)
          {
            if ((MyTs - TdefUseTemp) > -2 degree)
            {
              p->Gain_Div = (s16)E2Data.Variables.HeatPmvMul * 20; //推荐值2  //默认值 0
              p->Gain_Mul = (s16)1;
              p->Cd_Mul   = (s16)E2Data.Variables.HeatPmvDiv;  //默认125
              p->Cd_Div   = 2;
            }
            else
            {
              p->Gain_Div = (s16)E2Data.Variables.HeatPmvMul * 10; //推荐值2  //默认值30 --- 200
              p->Gain_Mul = 1;
              p->Cd_Mul = (s16)E2Data.Variables.HeatPmvDiv;  //默认125  ,速度加快一点 0
              p->Cd_Div = 1;
            }
          }
          else if (MyTao > 5 degree)
          {
            //if ((MyTs - MyTao) > -2 degree) 
            if ((MyTs - TdefUseTemp) > (s16)-2 degree) 
            {
              p->Gain_Div = (s16)E2Data.Variables.HeatPmvMul * 10; //推荐值2  //默认值30 --- 200
              p->Gain_Mul = (s16)1;
              p->Cd_Mul = (s16)E2Data.Variables.HeatPmvDiv;  //默认125
              p->Cd_Div = 1;
            }
            else
            {
              p->Gain_Div = (s16)E2Data.Variables.HeatPmvMul * 10; //推荐值2  //默认值30 --- 200
              p->Gain_Mul = 2;
              p->Cd_Mul = (s16)E2Data.Variables.HeatPmvDiv;  //默认125
              p->Cd_Div = 1;
            }
          }
          else
          {
            //if (IU.IDs[0]._Teo < 45 degree) 
            if ( MyTindoor < 45 degree )
            {
              if ((MyTs - TdefUseTemp) > -2 degree)
              {
                p->Gain_Div = (s16)E2Data.Variables.HeatPmvMul * 40; //推荐值2  //默认值30 --- 200
                p->Gain_Mul = (s16)1;
                p->Cd_Mul = (s16)E2Data.Variables.HeatPmvDiv;  //默认125
                p->Cd_Div = 1;
              }
              else
              {
                p->Gain_Div = (s16)E2Data.Variables.HeatPmvMul * 10; //推荐值2  //默认值30 --- 200
                p->Gain_Mul = 2;
                p->Cd_Mul = (s16)E2Data.Variables.HeatPmvDiv;  //默认125
                p->Cd_Div = 1;
              }
            }
            else
            {
              if (MyTd < 101 degree)
              {
                if ((MyTs - TdefUseTemp) > -2 degree)
                {
                  p->Gain_Div = (s16)E2Data.Variables.HeatPmvMul * 30; //推荐值2  //默认值30 --- 200
                  p->Gain_Mul = (s16)1;
                  p->Cd_Mul = (s16)E2Data.Variables.HeatPmvDiv;  //默认125
                  p->Cd_Div = 1;
                }
                else
                {
                  p->Gain_Div = (s16)E2Data.Variables.HeatPmvMul * 20; //推荐值2  //默认值30 --- 200
                  p->Gain_Mul = 2;
                  p->Cd_Mul = (s16)E2Data.Variables.HeatPmvDiv * 2; //默认125
                  p->Cd_Div = 1;
                }
              }
              else
              {
                p->Gain_Div = (s16)E2Data.Variables.HeatPmvMul * 10; //推荐值2  //默认值30 --- 200
                p->Gain_Mul = 2;
                p->Cd_Mul = (s16)E2Data.Variables.HeatPmvDiv * 2; //默认125
                p->Cd_Div = 1;
              }
            }
          }
        }
      }
      else
      {
        p->Err = CA_INVALID_VALUE;
      }
      break;
    case EEV_LOW_PROTECT:
      if (OpMode == MD_HEAT && RunSts.Val == RS_NORMAL && (RunSts.Step == 2 || RunSts.Step == 1))
      {
        if (E2Param.IndoorParamValue.IsEvi)
          p->Err = CA_INVALID_VALUE;
        else
        {
          p->Gain_Div = 30;
          p->Gain_Mul = 1;
          p->Cd_Mul = 4;
          p->Cd_Div = 1;
          if (INVOnOffTime > 10 * 60)
          {
            if(E2Data.Variables.UsePressureHigh)
              p->Err = MyTd - MyPd_t - (s16)E2Data.Variables.HeatOdrPmvMin degree;  //按照排气过热度来,出水温度 0
            else
              //p->Err = (s16)MyTd - (s16)IU.IDs[0]._Teo - (s16)E2Data.Variables.HeatOdrPmvMin degree; 
              //p->Err = MyTd - MyTidrEm - (s16)E2Data.Variables.HeatOdrPmvMin degree;
              p->Err = MyTd - MyTindoor - (s16)E2Data.Variables.HeatOdrPmvMin degree;
          }
          else
            p->Err = CA_INVALID_VALUE;
        }
      }
      else if (OpMode == MD_COOL && RunSts.Val == RS_NORMAL && (RunSts.Step == 2 || RunSts.Step == 1))
      {
        p->Err = CA_INVALID_VALUE; //append,Leo
        
        if (INVOnOffTime > 1 * 60 && MyTao > 15 degree)
        {
          p->Gain_Div = 30;
          p->Gain_Mul = 1;
          p->Cd_Mul = 4;
          p->Cd_Div = 1;
          if(E2Data.Variables.UsePressureHigh)
            p->Err = MyTd - (MyPd_t + (s16)E2Data.Variables.HeatOdrPmvMin degree);
          else
            p->Err = MyTd - MyTcm - (s16)E2Data.Variables.HeatOdrPmvMin degree;
        }
        else
          p->Err = CA_INVALID_VALUE;
      }
      else
      {
        p->Err = CA_INVALID_VALUE;
      }
      break;
    case EEV_HIGH_PROTECT:
      if (OpMode == MD_HEAT && RunSts.Val == RS_NORMAL && (RunSts.Step == 2 || RunSts.Step == 1))
      {
        if (E2Param.IndoorParamValue.IsEvi)
          p->Err = CA_INVALID_VALUE;
        else
        {
          p->Gain_Div = 30;
          p->Gain_Mul = 1;
          p->Cd_Mul = 4;
          p->Cd_Div = 1;
          //p->Err = MyTd - IU.IDs[0]._Teo - (s16)E2Data.Variables.HeatOdrPmvMax degree;
          if(E2Data.Variables.UsePressureHigh)
            p->Err = MyTd - MyPd_t - (s16)E2Data.Variables.HeatOdrPmvMax degree;
          else
            //p->Err = MyTd - IU.IDs[0]._Teo - (s16)E2Data.Variables.HeatOdrPmvMax degree; 
            //p->Err = MyTd - MyTidrEm - (s16)E2Data.Variables.HeatOdrPmvMax degree; 
            p->Err = MyTd - MyTindoor - (s16)E2Data.Variables.HeatOdrPmvMax degree; 
        }
      }
      else if (OpMode == MD_COOL && RunSts.Val == RS_NORMAL && (RunSts.Step == 2 || RunSts.Step == 1))
      {
        p->Gain_Div = 30;
        p->Gain_Mul = 2;
        p->Cd_Mul = 4;
        p->Cd_Div = 1;

        if (MyTd >= 60 degree)
        {
          //p->Err = MyTd - MyTcm - (s16)E2Data.Variables.HeatOdrPmvMax degree;
          if(E2Data.Variables.UsePressureHigh)
            p->Err = MyTd - MyPd_t - (s16)E2Data.Variables.HeatOdrPmvMax degree;
          else
            p->Err = MyTd - MyTcm - (s16)E2Data.Variables.HeatOdrPmvMax degree; //[63]:42
        }
        else
          p->Err = CA_INVALID_VALUE;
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


static void EEVProtectObj_GetActParam(TActParam *p)
{
  if (p == 0) return;
  p->CurrentPos = 0;
  p->MaxPos = CA_INVALID_VALUE;
  p->MinPos = CA_INVALID_VALUE;
  if (p->IsReset) return;
}

/*********************************************************************
 *                                                                   *
 *                        膨胀阀控制主程序 ---应用程序                           *
 *                                                                   *
 *********************************************************************/
void LEV_CONTROL_SL(void)
{
  u8 i = 0;
  u8 ret1 = 0, ret2 = 0;
  s16 shs = 0;
  s16 tempVal = 0;
  s16 temp = 0;
  s16 s16Temp = 0;
  s16 tempTD = 0;
  u16 temp2 = 0;
  static TTMR *TMR_LEVRST = TMR_NULL;
  //static u16 TIM20S = 0;
  static u16 TimLEV = 0;
  static s16 TdLowPrct = 0;
  static u8 StartMinPlsEn = 0;
  s16 s16ToutdefApp = 0;

  if ( SNS_ToutDef.isRev )
   s16ToutdefApp = MyTcm;
  else
   s16ToutdefApp = MyToutDef;
  
  switch(LEV_STS)
  {
    case LEVSTS_INIT:
      if(TMR_NULL == TMR_LEVRST)
        TMR_LEVRST = TMR_Get(TMR_1SEC, TMR_DIR_DEC, TMR_STATE_RUNNING, 0); //获取定时器 0
      TMR_Stop(TMR_LEVRST);
      LEV_STS = LEVSTS_STARTRESET;
      EEVProtectObj.Init();
      EEVProtectObj.ResetObj(EEV_SHS_COOLING);
      EEVProtectObj.ResetObj(EEV_LOW_PROTECT);
      EEVProtectObj.ResetObj(EEV_HIGH_PROTECT);
      break;

    case LEVSTS_STARTRESET: /* 刚上电初始化,多关560步 */
      BeginReset(&PMV1, 700, 60);
      BeginReset(&PMV2, 700, 60);
      LEV_STS = LEVSTS_RESETTING;
      break;

    case LEVSTS_RESETTING:
      ret1 = IsResetFinish(&PMV1);
      ret2 = IsResetFinish(&PMV2);
      if (ret1 && ret2)
      {
        LEV_STS = LEVSTS_STOP;
      }
      break;

    case LEVSTS_STOP: /* 等待开机 */
      if (RunSts.Val >= RS_STARTUP)
      {
        getCoolSHS_Kd(MyTd);
        TMR_SetVal(TMR_LEVRST, (u32)60 * 60 * 24);
        TMR_Stop(TMR_LEVRST);
        EEVProtectObj.ResetObj(EEV_SHS_COOLING);
        EEVProtectObj.ResetObj(EEV_LOW_PROTECT);
        EEVProtectObj.ResetObj(EEV_HIGH_PROTECT);
        LEV_STS = LEVSTS_RUNNING;
        StartMinPlsEn = 0;
        resetFinish = 0;
        //相关参数初始化 0
        TimLEV = 30 * 40;
        formalTemp = 0x0fff;
        FormalTempTd = 1500;
      }
      else
      {
        //如果机组刚从运行阶段到停机阶段,且无故障,则复位动作  0
        //如果有故障,则开到相应的开度停30秒,再关闭电子膨胀阀  0
        if (resetFinish == 0)
        {
          if (Errors.Affected.System)
          {
            ResetEEVToOffStep();
          }

          if (INVOnOffTime >= 3 * 60)
          {
            SetAutoVal(&PMV1, 60);
            SetAutoVal(&PMV2, 0);
            resetFinish = 1;
            TMR_SetVal(TMR_LEVRST, (u32)60 * 60 * 24);
            TMR_Start(TMR_LEVRST);
          }
        }
        else
        {
          /* 系统处于停机状态 */
          if(TMR_GetVal(TMR_LEVRST) == 0)   /* 24hours进行一次回阀 */
          {
            TMR_SetVal(TMR_LEVRST, (u32)60 * 60 * 24);
            LEV_STS = LEVSTS_INIT;
            /* 停止计时 */
            TMR_Stop(TMR_LEVRST);
          }
        }
      }
      EevReason = LEV_INIT;
      break;
    /********************************************************
    * 对于Running处的调阀方式
    * 目前从规格书上看,RS_STARTUP、RS_OILRETURN、RS_DEFROST、
    * RS_PUMPDOWN都是用固定的开度,对于这部分,在主流程中进行
    * 控制,RS_NORMAL则在该处进行动态调阀
    ********************************************************/
    case LEVSTS_RUNNING:
      if ((RunSts.Val == RS_NORMAL && RunSts.Step != 5))
      {
        if (E2Param.IndoorParamValue.COPTestIdx)
          return;

        if (OpMode == MD_COOL)
        {
          getCoolSHS_Kd(MyTd);

          if (TimLEV == 0)
          { 
            //if (E2Data.Variables.CoolDschargeHighSet >= 105 && E2Data.Variables.CoolDschargeHighSet <= 120)
            if (E2Data.Variables.CoolDschargeHighSet >= 95 && E2Data.Variables.CoolDschargeHighSet <= 120)
            {
              s16Temp = (s16)E2Data.Variables.CoolDschargeHighSet degree;
            }
            else
            {
              //s16Temp = 105 degree; 
              s16Temp = 95 degree; 
            }
            
            //if (MyTd < 100 degree) 
            //if ( MyTd < 105 degree ) 
            if ( MyTd < s16Temp ) 
            {
              //if (MyTd >= 90 degree) 
              //if (MyTd >= 95 degree)  //orig,Leo
              if (MyTd >= 95 degree && MyTindoor < 0 degree )  //append,Leo
                EEVMinPls = E2Data.Variables.CoolEEVMinPls[1];
              else
                EEVMinPls = E2Data.Variables.CoolEEVMinPls[0];

              EEVProtectObj.Restart();
              ProtectTarget = EEVProtectObj.DoObj(EEV_SHS_COOLING);

              //
              //if (MyTd >= 95 degree && ProtectTarget < 0)
              //  ProtectTarget = 0;

              EEVProtectObj.Restart();
              TdLowPrct = EEVProtectObj.DoObj(EEV_LOW_PROTECT);

              if ((u16)TdLowPrct != CA_INVALID_VALUE)
              {
                if ((u16)ProtectTarget != CA_INVALID_VALUE)
                {
                  if (TdLowPrct < -3)
                    TdLowPrct = -3;
                  
                  if (ProtectTarget > TdLowPrct)
                  {
                    EevReason = LEV_TD_LOW;
                    ProtectTarget = TdLowPrct;
                  }
                  else
                  {
                    EevReason = LEV_SHH;
                  }
                }
                else
                {
                  EevReason = LEV_SHH;
                }
              }

              EEVProtectObj.Restart();
              TdHighPrct = EEVProtectObj.DoObj(EEV_HIGH_PROTECT);

              if ((u16)TdHighPrct != CA_INVALID_VALUE)
              {
                if ((u16)ProtectTarget != CA_INVALID_VALUE)
                {
                  if (TdHighPrct > 3) TdHighPrct = 3;

                  if (TdHighPrct > ProtectTarget)
                  {
                    EevReason = LEV_TD_HIGH;
                    ProtectTarget = TdHighPrct;
                  }
                  else
                  {
                    EevReason = LEV_SHH;
                  }
                }
                else
                {
                  EevReason = LEV_SHH;
                }
              }

              if ((u16)ProtectTarget != CA_INVALID_VALUE)
              {
                if (ProtectTarget < -3)
                  ProtectTarget = -3;
                else if (ProtectTarget > 3)
                  ProtectTarget = 3;

                //if ( XCT_GetCurVal(&INVComp) &&  INVOnOffTime < 360 )
                if ( XCT_GetCurVal(&INVComp) &&  INVOnOffTime < (u32)E2Data.Variables.PMV1AdaptMinu * 60 )
                {
                  if ( ProtectTarget < 0 )
                  {
                    ProtectTarget = 0;
                    ProtectTarget -= E2Data.Variables.PMV1AdaptPls;
                  }
                  else 
                    ProtectTarget = E2Data.Variables.PMV1AdaptPls;
                }
                
                tempVal = ProtectTarget;
                tempVal += GetCurVal(&PMV1);

                if (tempVal < EEVMinPls) tempVal = EEVMinPls;
                else if (tempVal > 480)
                  tempVal = 480;

                if (!(RunSts.Val == RS_NORMAL && RunSts.Step == 5))
                {
                  SetAutoVal(&PMV1, tempVal);
                }
                TimLEV = (u16)E2Data.Variables.CoolEEVCtrlPeriod * 40;  //30S调节一次  0
              }
            }
            else
            {
              tempVal = 2 + GetCurVal(&PMV1);

              if (tempVal > 480) tempVal = 480;
              else if (tempVal < EEVMinPls) tempVal = EEVMinPls;

              TimLEV = (u16)E2Data.Variables.CoolEEVCtrlPeriod * 40;  //30S调节一次  0

              SetAutoVal(&PMV1, tempVal);
            }
          }
          else
            TimLEV--;
        }
        //制热xs调阀一次 0
        else if (OpMode == MD_HEAT)
        {
          //if (SwType.SwLp == 1) 
          if (SwType.SwLp == 1 || E2Data.Variables.SwLpChkEn )
          {
            LpCnt = 0;
            LpState = 1;
          }
          else
          {
            if (LpState == 1)
            {
              if (LpCnt >= 7200)//3 * 60 * 40)
              {
                LpState = 0;
                LpCnt = 0;
              }
              else
                LpCnt++;
            }
            else
            {
              LpCnt = 0;
            }
          }

          //定义制热电子膨胀阀最小开度0
          if (LpState == 0)
          {
            if (MyTao >= (s16)6 degree)
            {
              EEVMinPls = E2Data.Variables.HeatEEVMinPls[3];
            }
            else if (MyTao >= (s16) - 6 degree)
            {
              EEVMinPls = E2Data.Variables.HeatEEVMinPls[2];
            }
            else if (MyTao >= (s16) - 12 degree)
            {
              EEVMinPls =  E2Data.Variables.HeatEEVMinPls[1];
            }
            else if (MyTao >= (s16) - 20 degree)
            {
              EEVMinPls =  E2Data.Variables.HeatEEVMinPls[0];
            }
            else
            {
              EEVMinPls = E2Data.Variables.HeatMinPls;
            }
          }
          else
          {
            if (MyTao >= (s16)6 degree)
            {
              EEVMinPls = E2Data.Variables.HeatEEVMinPls[3] + 20;
            }
            else if (MyTao >= (s16) - 6 degree)
            {
              EEVMinPls = E2Data.Variables.HeatEEVMinPls[2] + 20;
            }
            else if (MyTao >= (s16) - 12 degree)
            {
              EEVMinPls =  E2Data.Variables.HeatEEVMinPls[1] + 20;
            }
            else if (MyTao >= (s16) - 20 degree)
            {
              EEVMinPls =  E2Data.Variables.HeatEEVMinPls[0] + 20;
            }
            else
            {
              EEVMinPls = E2Data.Variables.HeatMinPls + 20;
            }
          }

          if (TimLEV == 0)
          {
            if (FormalTempTd == 1500)
              FormalTempTd = MyTd;

            if (E2Data.Variables.HeatDschargeHighSet >= 90 && E2Data.Variables.HeatDschargeHighSet <= 120)
            {
              temp = (s16)E2Data.Variables.HeatDschargeHighSet degree;
            }
            else
            {
              temp = 102 degree;
            }
            tempTD = MyTd;
            temp2 = XCT_GetCurVal(&INVComp);
            
            if (( MyTd < temp) || (MyTd >= 100 degree && ( XCT_GetCurVal(&INVComp) > 0 && INVOnOffTime <= 3 * 60)))
            {
              if (MyTao > -17 degree)  
              {
                //if (MyTs - MyTdef < -2 degree) 
                //if (MyTs - MyToutDef < -2 degree) 
                if (MyTs - s16ToutdefApp < -2 degree) 
                {
                  EevShLowCnt++;
                  if (EevShLowCnt >= 30)
                    EevShLowCnt = 30;
                }
                else
                {
                  EevShLowCnt = 0;
                }

                //if (MyTs - MyTdef > 6 degree)  
                //if (MyTs - MyToutDef > 6 degree)     
                if (MyTs - s16ToutdefApp > 6 degree)  
                {
                  EevShHighCnt++;
                  if (EevShHighCnt >= 1 * 30)
                    EevShHighCnt = 1 * 30;
                }
                else
                {
                  EevShHighCnt = 0;
                }
              }
              else
              {
                //if (MyTs - MyTdef < -2 degree) 
                //if (MyTs - MyToutDef < -2 degree)    
                if (MyTs - s16ToutdefApp < -2 degree)    
                {
                  EevShLowCnt++;
                  if (EevShLowCnt >= 20)
                    EevShLowCnt = 20;
                }
                else
                {
                  EevShLowCnt = 0;
                }

                //if (MyTs - MyTdef > 6 degree) 
                //if (MyTs - MyToutDef > 6 degree)   
                if (MyTs - s16ToutdefApp > 6 degree)    
                {  
                  EevShHighCnt++;
                  if (EevShHighCnt >= 20)
                    EevShHighCnt = 20;
                }
                else
                {
                  EevShHighCnt = 0;
                }
              }

              if (MyTd > 101 degree && MyTao < -10 degree && E2Param.IndoorParamValue.IsEvi)
              {
                EevTdHighCnt++;
                if (EevTdHighCnt >= 30)
                  EevTdHighCnt = 30;
              }
              else
              {
                EevTdHighCnt = 0;
              }

              EEVProtectObj.Restart();
              HeatShsPls = EEVProtectObj.DoObj(EEV_SHS_COOLING);

              if (HeatShsPls >= 3)
                HeatShsPls = 3;
              else if (HeatShsPls <= -2)
                HeatShsPls = -2;
              tempVal = HeatShsPls;
              EevReason = LEV_SHH;

              if (EevTdHighCnt >= 60)
              {
                EevReason = LEV_TD_HIGH;

                if (E2Data.Variables.HeatEEVCtrlPeriod >= 6)
                  tempVal = -3;
                else if (E2Data.Variables.HeatEEVCtrlPeriod >= 4)
                  tempVal = -2;
                else
                  tempVal = -1;
              }

              EEVProtectObj.Restart();
              TdLowPrct = EEVProtectObj.DoObj(EEV_LOW_PROTECT);

              if ((u16)TdLowPrct != CA_INVALID_VALUE)
              {
                TdLowPrct = TdLowPrct / 2;
                if (TdLowPrct < -2)
                  TdLowPrct = -2;

                if (tempVal > TdLowPrct)
                {
                  EevReason = LEV_TD_LOW;
                  tempVal = TdLowPrct;
                }
              }

              EEVProtectObj.Restart();
              TdHighPrct = EEVProtectObj.DoObj(EEV_HIGH_PROTECT);
              if ((u16)TdHighPrct != CA_INVALID_VALUE)
              {
                if (TdHighPrct > 2)
                  TdHighPrct = 2;

                if ((s16)tempVal <= (s16)TdHighPrct)
                {
                  EevReason = LEV_TD_HIGH;
                  tempVal = TdHighPrct;
                }
              }

              tempVal += GetCurVal(&PMV1);

              if (tempVal > 480)
                tempVal = 480;
              else if (tempVal < EEVMinPls)
              {
                EevReason = LEV_MIN_LIMIT;
                tempVal = EEVMinPls;
              }

              if (!(RunSts.Val == RS_NORMAL && RunSts.Step == 5))
              {
                SetAutoVal(&PMV1, tempVal);
              }

              formalTemp = shs;
              TimLEV = (u16)E2Data.Variables.HeatEEVCtrlPeriod * 40;  //30S调节一次0
            }
            else
            {
              //保护情况30S调节一次 0
              EevReason = LEV_TD_HIGH;

              EEVProtectObj.Restart();
              TdHighPrct = EEVProtectObj.DoObj(EEV_HIGH_PROTECT);

              //更改点 0
              //tempVal = 5 + XCT_GetAutoVal(&LEV1);

              if (MyTd - FormalTempTd >= 3 degree)        //特别快 0
                tempVal = 1 + GetCurVal(&PMV1);
              else if (MyTd - FormalTempTd >= 2 degree)   //比较快 0
                tempVal = 1 + GetCurVal(&PMV1);
              else if (MyTd - FormalTempTd >= 1 degree)   //慢慢升 0
                tempVal = 1 + GetCurVal(&PMV1);
              else if (MyTd - FormalTempTd >= 0)          //不升 0
                tempVal = 1 + GetCurVal(&PMV1);
              else
                tempVal = 1 + GetCurVal(&PMV1);     //降2步 0

              if (tempVal > 480) tempVal = 480;
              else if (tempVal < EEVMinPls) tempVal = EEVMinPls;

              SetAutoVal(&PMV1, tempVal);

              TimLEV = (u16)E2Data.Variables.HeatEEVCtrlPeriod * 40; //30S调节一次0

              EevReason = LEV_TD_HIGH;
            }

            FormalTempTd = MyTd;
          }
          else
          {
            TimLEV--;
          }
        }
      }
      else
      {
        StartMinPlsEn = 0;
        FormalTempTd = 150;

        TimLEV = E2Data.Variables.HeatEEVCtrlPeriod * 40;
        formalTemp = 0x0fff;
        EEVProtectObj.ResetObj(EEV_SHS_COOLING);
        EEVProtectObj.ResetObj(EEV_HIGH_PROTECT);
        EEVProtectObj.ResetObj(EEV_LOW_PROTECT);
      }

      if(XCT_GetCurVal(&INVComp) == 0 rps)
      {
        EevReason = LEV_TD_HIGH;
        LEV_STS = LEVSTS_STOP;
      }
  }
}

FlagStatus IsLEVResetCmplt(void) //LEV复位完毕 0
{
  return LEV_STS >= LEVSTS_STOP ? SET : RESET;
}


static void getCoolSHS_Kd(s16 tempTd)
{
  if (tempTd > 95 degree)
  {
    CoolShsKd = (s16)((s16)E2Data.Variables.CoolEEVKdCrct[0] - 10) degree;
  }
  else if (tempTd > 90 degree && tempTd <= 95 degree)
  {
    if (CoolShsKd != (s16)((s16)E2Data.Variables.CoolEEVKdCrct[0] - 10) degree)
      CoolShsKd = (s16)((s16)E2Data.Variables.CoolEEVKdCrct[1] - 10) degree;
  }
  else if (tempTd > 75 degree && tempTd <= 90 degree)
  {
    CoolShsKd = (s16)((s16)E2Data.Variables.CoolEEVKdCrct[1] - 10) degree;
  }
  else if (tempTd > 70 degree && tempTd <= 75 degree)
  {
    if (CoolShsKd != (s16)((s16)E2Data.Variables.CoolEEVKdCrct[1] - 10) degree)
    {
      CoolShsKd = (s16)((s16)E2Data.Variables.CoolEEVKdCrct[2] - 10) degree;
    }
  }
  else if (tempTd > 65 degree && tempTd <= 70 degree)
  {
    CoolShsKd = (s16)((s16)E2Data.Variables.CoolEEVKdCrct[2] - 10) degree;
  }
  else if (tempTd > 60 degree && tempTd <= 65 degree)
  {
    if (CoolShsKd != (s16)((s16)E2Data.Variables.CoolEEVKdCrct[2] - 10) degree)
    {
      CoolShsKd = (s16)((s16)E2Data.Variables.CoolEEVKdCrct[3] - 10) degree;
    }
  }
  else // tempTd < 60 degree
  {
    CoolShsKd = (s16)((s16)E2Data.Variables.CoolEEVKdCrct[3] - 10) degree;
  }
}


static s16 getSHS_HEATING(s16 tempTao, s16 tempInvRPS, u8 typeHP)
{
  s16 ret = 0;

  if (E2Data.Variables.UsePressureLow)
  {
    if (tempTao <= -3 degree) 
      ret = (s16) E2Data.Variables.HeatShsHeatingForPs[0] degree;
    else if (tempTao > 6 degree) 
      ret = (s16) E2Data.Variables.HeatShsHeatingForPs[2] degree;
    else 
      ret = (s16) E2Data.Variables.HeatShsHeatingForPs[1] degree;
  }
  else
  {
    if (tempTao <= -3 degree) 
     ret = (s16) E2Data.Variables.HeatShsHeatingForTdef[0] degree;
    else if (tempTao > 6 degree) 
     ret = (s16) E2Data.Variables.HeatShsHeatingForTdef[2] degree;
    else 
     ret = (s16) E2Data.Variables.HeatShsHeatingForTdef[1] degree;
  }
  return ret;
}

void ResetEEVToOffStep(void)
{
  SetAutoVal(&PMV1, (u16)E2Data.Variables.EEVOffPLS * 2);
}

