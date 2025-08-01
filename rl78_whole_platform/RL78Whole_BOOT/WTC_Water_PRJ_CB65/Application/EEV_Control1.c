#include "EEV_Control.h"
#include "MyTypedefine.h"
#include "ChInvCompDriver.h"
#include "RunStsMk.h"
#include "Sensor.h"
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
#include "E2Data.h"
#include "Seev_control.h"

typedef enum {
    LEVSTS_INIT       = 0,
    LEVSTS_STARTRESET = 1,
    LEVSTS_RESETTING  = 2,
    LEVSTS_STOP       = 3,
    LEVSTS_RUNNING    = 4
} TLEV_STS;



enum {
  LEV_INIT = 0,
  LEV_SHH  = 2,
  LEV_TD_LOW = 3,
  LEV_TD_HIGH = 4,
  LEV_MIN_LIMIT = 7,
};



#define DETA_TSH_HEAT_MAX   5
#define TSH_HEAT_MAX        12

//static s16 tempTd = 150;

const s8 heatAdjustTab[TSH_HEAT_MAX][DETA_TSH_HEAT_MAX] = 
{
{-5, -5, -4, -2, -1},
{-5, -4, -3, -1,  0},
{-4, -3, -2,  0,  0},
{-3, -2, -1,  0,  1},
{-3, -1,  0,  0,  2},
{-1,  0,  0,  1,  3},
{ 0,  1,  0,  2,  4},
{ 1,  1,  1,  3,  5},
{ 2,  2,  2,  4,  6},
{ 3,  3,  4,  5,  6},
{ 4,  5,  5,  6,  6},
};



#define EEV_SHS_COOLING   0
#define EEV_LOW_PROTECT   1
#define EEV_HIGH_PROTECT  2


CreateActuator(EEVProtectObj,3);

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
s16 TdDiff;
u8 DivValue;


static s16 getSHS_HEATING(s16 tempTao, s16 tempInvRPS, u8 typeHP);
static s16 getHeatAdjust(s16 tempTSH, s16 detaTSH);
void ResetEEVToOffStep(void);
static void getCoolSHS_Kd(s16 tempTd);
static s16 TdHighPrct;


/* 膨胀阀运转状态 */
//u8 LEV_STS=0;
static u16 ResetArray[]= 
{
    /***************************/
    /*                         */
    /*   第一个膨胀阀复位序列   */
    /*                         */
    /***************************/
    6,   //0.数组长度
    0,   //1.第一个动作是关阀
#if !SoftTest
    700, //2.第一个动作关700
#else
    700, //2.第一个动作关700
#endif
    0,   //3
    0,   //4.两个0表示复位结束
    0,   //5.复位后开度放在0

    /***************************/
    /*                         */
    /*   第二个膨胀阀复位序列   */ 
    /*                         */
    /***************************/
    6,   //6.数组长度
    0,   //7.第一个动作是关阀
#if !SoftTest
    700, //8.第一个动作关700
#else
    700, //8.第一个动作关700
#endif
    0,   //9
    0,   //10.两个0表示复位结束
    0,   //11.复位后开度放在0

    /***************************/
    /*                         */
    /*   第三个膨胀阀复位序列   */ 
    /*                         */
    /***************************/
    6,   //12.数组长度
    0,   //13.第一个动作是关阀
#if !SoftTest
    700, //2.第一个动作关700
#else
    700, //2.第一个动作关700
#endif
    0,
    0,   //16.两个0表示复位结束
    0,   //17.复位后开度放在0

    /***************************/
    /*                         */
    /*   第四个膨胀阀复位序列   */ 
    /*                         */
    /***************************/
    6,   //6.数组长度
    0,   //7.第一个动作是关阀
#if !SoftTest
    700, //2.第一个动作关700
#else
    700, //2.第一个动作关700
#endif
    0,
    0,   //10.两个0表示复位结束
    0,   //11.复位后开度放在0

    /***************************/
    /*                         */
    /*   第五个膨胀阀复位序列   */ 
    /*                         */
    /***************************/
    6,   //12.数组长度
    0,   //13.第一个动作是关阀
#if !SoftTest
    700, //2.第一个动作关700
#else
    700, //2.第一个动作关700
#endif
    0,
    0,   //16.两个0表示复位结束
    0    //17.复位后开度放在0
};


static void EEVProtectObj_Init(void)
{
  static s16 SHHistory[ErrHistoryBufferSize(5)];
  
  TAlgConfig AlgConfig;
  AlgConfig.PID.Err.Range_Min      = -100;   // -800
  AlgConfig.PID.Err.Range_Max      =   60;   //  800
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
  EEVProtectObj.AddNewObj(EEV_SHS_COOLING,CA_SEL_DEC);
  EEVProtectObj.ConfigObj(EEV_SHS_COOLING,CA_TYPE_PID,&AlgConfig);
  EEVProtectObj.SetDErrDelay(EEV_SHS_COOLING,5,SHHistory);
  
  AlgConfig.PID.Err.Range_Min      = -60;   // -800
  AlgConfig.PID.Err.Range_Max      =  60;   //  800
  AlgConfig.PID.Err.DeadRange_Min  =  -10;    //  -25
  AlgConfig.PID.Err.DeadRange_Max  =   10;    //   25
  AlgConfig.PID.DErr.Range_Min     =  -3;    // -150
  AlgConfig.PID.DErr.Range_Max     =   3;    //  150
  AlgConfig.PID.DErr.DeadRange_Min =  -1;    //  -10
  AlgConfig.PID.DErr.DeadRange_Max =   1;    //   10
  AlgConfig.PID.Cd_Div = 1;
  AlgConfig.PID.Cd_Mul = 2;
  AlgConfig.PID.Gain_Div = 30;   //
  AlgConfig.PID.Gain_Mul = 1;   //
  EEVProtectObj.AddNewObj(EEV_LOW_PROTECT,CA_SEL_DEC);
  EEVProtectObj.ConfigObj(EEV_LOW_PROTECT,CA_TYPE_PID,&AlgConfig);
  
  /*
  AlgConfig.PID.Err.Range_Min      = -30;   // -800
  AlgConfig.PID.Err.Range_Max      =  30;   //  800
  AlgConfig.PID.Err.DeadRange_Min  =  -5;    //  -25
  AlgConfig.PID.Err.DeadRange_Max  =   5;    //   25
  AlgConfig.PID.DErr.Range_Min     =  -20;    // -150
  AlgConfig.PID.DErr.Range_Max     =   20;    //  150
  AlgConfig.PID.DErr.DeadRange_Min =  -5;    //  -10
  AlgConfig.PID.DErr.DeadRange_Max =   5;    //   10
  AlgConfig.PID.Cd_Div = 1;
  AlgConfig.PID.Cd_Mul = 20;
  AlgConfig.PID.Gain_Div = 20;   //100
  AlgConfig.PID.Gain_Mul = 1;   //68
  */                                           //在现场确认一下是多少
                                               //第二组          // 第一组
  AlgConfig.PID.Err.Range_Min      =  -60;     //-50             //  -50
  AlgConfig.PID.Err.Range_Max      =   60;     // 50             //   50
  AlgConfig.PID.Err.DeadRange_Min  =  -10;     //-10             // -10
  AlgConfig.PID.Err.DeadRange_Max  =   20;     // 20             //  20
  AlgConfig.PID.DErr.Range_Min     =  -3;     //-50             // -50
  AlgConfig.PID.DErr.Range_Max     =   3;     // 20             //  20
  AlgConfig.PID.DErr.DeadRange_Min =  -1;     //-10             // -10
  AlgConfig.PID.DErr.DeadRange_Max =   1;     // 10             //  10
  AlgConfig.PID.Cd_Div = 1;
  AlgConfig.PID.Cd_Mul = 1;
  AlgConfig.PID.Gain_Div = 30;
  AlgConfig.PID.Gain_Mul = 2;
  EEVProtectObj.AddNewObj(EEV_HIGH_PROTECT,CA_SEL_DEC);
  EEVProtectObj.ConfigObj(EEV_HIGH_PROTECT,CA_TYPE_PID,&AlgConfig);
  
  CoolShsTarget = E2Data.Variables.CoolEEVInitTarget degree;
  CoolShsKd = (E2Data.Variables.CoolEEVKdCrct[3] - 10) degree;
}

static void EEVProtectObj_GetObjParam(u8 id, TObjParam* p)
{
  s16 target = 0;
  s16 tempTdef = 0;
  
  //tempTdef = MyTdef; //orig,Leo
  tempTdef = MyTcm;    //append,Leo
  
  switch (id)
  {
    case EEV_SHS_COOLING:
      if (OpMode == MD_COOL && ((RunSts.Val == RS_NORMAL && (RunSts.Step == 2 || RunSts.Step == 1))
                             || RunSts.Val == RS_OILRETURN))
      {
        target = CoolShsTarget + CoolShsKd;
        if (target > 6 degree) target = 6 degree;
        //else if (target < 0 degree) target = 0 degree;
        
        p->Err = (MyTs - IU.IDs[1]._Tliq)  - target;
        
        if (p->Err < -5 degree || p->Err > 8 degree)
        {
          p->Gain_Div = (s16)E2Data.Variables.HeatPmvMul * 10; //推荐值2  //默认值30 --- 200
          p->Gain_Mul = (s16)4;
          p->Cd_Mul = E2Data.Variables.HeatPmvDiv;  //默认125
          p->Cd_Div = 2;
        }
        else if (p->Err < -2 degree || p->Err > 2 degree)
        {
          p->Gain_Div = (s16)E2Data.Variables.HeatPmvMul * 10; //推荐值2  //默认值30 --- 200
          p->Gain_Mul = (s16)2;
          p->Cd_Mul = E2Data.Variables.HeatPmvDiv;  //默认125
          p->Cd_Div = 2;
        }
        else
        {
          p->Gain_Div = E2Data.Variables.HeatPmvMul * 10; //推荐值2  //默认值30 --- 200
          p->Gain_Mul = 1;
          p->Cd_Mul = E2Data.Variables.HeatPmvDiv;  //默认125
          p->Cd_Div = 1;
        }
      }
      else if (OpMode == MD_HEAT &&  ((RunSts.Val == RS_NORMAL && (RunSts.Step == 2 || RunSts.Step == 1))
                             || RunSts.Val == RS_OILRETURN))
      {     
        target = getSHS_HEATING(MyTao, INVComp.Current, 0);
        p->Err = (MyTs - tempTdef) - target;
        
        if (EevShLowCnt >= 30)  //如果SH_Low持续2分钟,则开始启用大的调阀手段 
        {
          p->Gain_Div = (s16)E2Data.Variables.HeatPmvMul * 10; //推荐值2  //默认值30 --- 200
          p->Gain_Mul = (s16)4; //降速增加3倍 
          p->Cd_Mul = E2Data.Variables.HeatPmvDiv;  //默认125
          p->Cd_Div = 2; //不增加 
        }
        else if (EevShHighCnt >= 30) //如果SH_HIGH持续2分钟,则开始启用大的调阀手段 
        {
          if (MyTao > -17 degree)
          {
            p->Gain_Div = (s16)E2Data.Variables.HeatPmvMul * 10; //扩大4倍 
            p->Gain_Mul = (s16)3;
            p->Cd_Mul = E2Data.Variables.HeatPmvDiv;  //默认125 
            p->Cd_Div = 2;
          }
          else
          {
            p->Gain_Div = (s16)E2Data.Variables.HeatPmvMul * 10; //扩大4倍 
            p->Gain_Mul = (s16)2;
            p->Cd_Mul = E2Data.Variables.HeatPmvDiv;  //默认125,减小微分比例 
            p->Cd_Div = 2;
          }
        }
        else
        {
          if (MyTao > -17 degree && MyTao <= -10 degree)
          {
            if (MyTd < 101 degree)
            {
              if ((MyTs - tempTdef) > -2 degree)
              {
                p->Gain_Div = (s16)E2Data.Variables.HeatPmvMul * 20; //推荐值2  //默认值 
                p->Gain_Mul = (s16)1;
                p->Cd_Mul   = E2Data.Variables.HeatPmvDiv;  //默认125 
                p->Cd_Div   = 1;
              }
              else
              {
                p->Gain_Div = E2Data.Variables.HeatPmvMul * 10; //推荐值2  //默认值30 --- 200
                p->Gain_Mul = 2;
                p->Cd_Mul = E2Data.Variables.HeatPmvDiv;  //默认125  ,速度加快一点 
                p->Cd_Div = 1;
              }
            }
            else
            {
              p->Gain_Div = E2Data.Variables.HeatPmvMul * 10; //推荐值2  //默认值30 --- 200
              p->Gain_Mul = 2;
              p->Cd_Mul = E2Data.Variables.HeatPmvDiv*2;  //默认125
              p->Cd_Div = 1;
            }
          }
          else if (MyTao > -10 degree && MyTao <= 5 degree)
          {
            if ((MyTs - tempTdef) > -2 degree)
            {
              p->Gain_Div = (s16)E2Data.Variables.HeatPmvMul * 20; //推荐值2  //默认值 
              p->Gain_Mul = (s16)1;
              p->Cd_Mul   = E2Data.Variables.HeatPmvDiv;  //默认125
              p->Cd_Div   = 2;
            }
            else
            {
              p->Gain_Div = E2Data.Variables.HeatPmvMul * 10; //推荐值2  //默认值30 --- 200
              p->Gain_Mul = 1;
              p->Cd_Mul = E2Data.Variables.HeatPmvDiv;  //默认125  ,速度加快一点 
              p->Cd_Div = 1;
            }
          }
          else if (MyTao > 5 degree)
          {
            if ((MyTs - tempTdef) > -2 degree)
            {
              p->Gain_Div = (s16)E2Data.Variables.HeatPmvMul * 10; //推荐值2  //默认值30 --- 200
              p->Gain_Mul = (s16)1;
              p->Cd_Mul = E2Data.Variables.HeatPmvDiv;  //默认125
              p->Cd_Div = 1;
            }
            else
            {
              p->Gain_Div = E2Data.Variables.HeatPmvMul * 10; //推荐值2  //默认值30 --- 200
              p->Gain_Mul = 2;
              p->Cd_Mul = E2Data.Variables.HeatPmvDiv;  //默认125
              p->Cd_Div = 1;
            }
          }
          else
          {
            //if (MyTeo < 45 degree) //orig,Leo
            if (MyTindoor < 45 degree) //append,Leo
            {
              if ((MyTs - tempTdef) > -2 degree)
              {
                p->Gain_Div = (s16)E2Data.Variables.HeatPmvMul * 40; //推荐值2  //默认值30 --- 200
                p->Gain_Mul = (s16)1;
                p->Cd_Mul = E2Data.Variables.HeatPmvDiv;  //默认125
                p->Cd_Div = 1;
              }
              else
              {
                p->Gain_Div = E2Data.Variables.HeatPmvMul * 10; //推荐值2  //默认值30 --- 200
                p->Gain_Mul = 2;
                p->Cd_Mul = E2Data.Variables.HeatPmvDiv;  //默认125
                p->Cd_Div = 1;
              }
            }
            else
            {
              if (MyTd < 101 degree)
              {
                if ((MyTs - tempTdef) > -2 degree)
                {
                  p->Gain_Div = (s16)E2Data.Variables.HeatPmvMul * 30; //推荐值2  //默认值30 --- 200
                  p->Gain_Mul = (s16)1;
                  p->Cd_Mul = E2Data.Variables.HeatPmvDiv;  //默认125
                  p->Cd_Div = 1;
                }
                else
                {
                  p->Gain_Div = E2Data.Variables.HeatPmvMul * 20; //推荐值2  //默认值30 --- 200
                  p->Gain_Mul = 2;
                  p->Cd_Mul = E2Data.Variables.HeatPmvDiv*2;  //默认125
                  p->Cd_Div = 1;
                }
              }
              else
              {
                p->Gain_Div = E2Data.Variables.HeatPmvMul * 10; //推荐值2  //默认值30 --- 200
                p->Gain_Mul = 2;
                p->Cd_Mul = E2Data.Variables.HeatPmvDiv*2;  //默认125
                p->Cd_Div = 1;
              }
            }
          }
        }
        /*
        if (MyTao < 10 degree)
        {
          if (MyTd > 90 degree && ((u16)TdHighPrct != CA_INVALID_VALUE && TdHighPrct <= 0))  //关阀可以慢一点
          {
            p->Gain_Mul = E2Data.Variables.HeatPmvMul; //推荐值2
          }
          else if (FormalTempTd != 1500 
            && (FormalTempTd - MyTd) >= 3 degree 
            && MyTs <= MyTdef - 5) //如果排气温度下降很快,且吸气小于除霜管温
          {
            p->Gain_Mul = E2Data.Variables.HeatPmvMul;  //加大关阀节奏
          }
          else if (MyTd <= 60 degree && MyTs < MyTdef) //阀要往小关
          {
            p->Gain_Mul = E2Data.Variables.HeatPmvMul;  //加大关阀节奏, 10号参数,默认是3
          }
          else
          {
            if (p->Err > 4 degree)
            {
              p->Gain_Mul = E2Data.Variables.HeatPmvMul;  //加大开/关阀节奏,
            }
            if (p->Err <= 4 degree && p->Err >= -1 degree)
            {
              p->Gain_Mul = 1;
            }
            else if (p->Err < -1 degree && p->Err >= -4)
            {
              p->Gain_Mul = 2;
            } 
            else
            {
              p->Gain_Mul = E2Data.Variables.HeatPmvMul;  //加大开/关阀节奏, 
            }
          }
        }
        else
        {
            if (p->Err < 4 degree && p->Err > -4 degree)
            {
              p->Gain_Mul = 4;  //正常控制速度
            }
            else
            {
              p->Gain_Mul = 10;  //加大开/关阀节奏, 
            }
        }
        */
      }
      else
      {
        p->Err = CA_INVALID_VALUE;
      }
      break;
    case EEV_LOW_PROTECT:
      if (OpMode == MD_HEAT && RunSts.Val == RS_NORMAL && (RunSts.Step == 2 || RunSts.Step == 1))
      {
        if (E2Data.Variables.EevCtrlType == 0)
          p->Err = CA_INVALID_VALUE;
        else
        {
          if (INVOnOffTime > 10 * 60)
            //p->Err = MyTd - IU.IDs[1]._Teo - E2Data.Variables.HeatOdrPmvMin degree; //orig,Leo
            /*
             注意调试这里,没有出水,如果算过热度,Leo
            */
            {} //append,Leo
          else
            p->Err = CA_INVALID_VALUE;
        }
      }
      else if (OpMode == MD_COOL && RunSts.Val == RS_NORMAL && (RunSts.Step == 2 || RunSts.Step == 1))
      {
        if (INVOnOffTime > 1 * 60 && MyTao > 15 degree)
          //p->Err = MyTd - MyTdef - (s16)E2Data.Variables.CoolTdShMinTar degree; //orig,Leo
          p->Err = MyTd - MyTcm - (s16)E2Data.Variables.CoolTdShMinTar degree;    //append,Leo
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
        if (E2Data.Variables.EevCtrlType == 0)
          p->Err = CA_INVALID_VALUE;
        else
        {
          p->Gain_Div = 30;
          p->Gain_Mul = 1;
          p->Cd_Mul = 4;
          //p->Err = MyTd - MyTeo - (s16)E2Data.Variables.HeatOdrPmvMax degree; //orig,Leo
          p->Err = MyTd - MyTindoor - (s16)E2Data.Variables.HeatOdrPmvMax degree; //orig,Leo
        }
      }
      else if (OpMode == MD_COOL && RunSts.Val == RS_NORMAL && (RunSts.Step == 2 || RunSts.Step == 1))
      {
        p->Gain_Div = 30;
        p->Gain_Mul = 2;
        p->Cd_Mul = 1;
        
        if (MyTd >= 60 degree)
        {
          p->Cd_Mul = 1;
          //p->Err = MyTd - MyTdef - (s16)E2Data.Variables.CoolTdShMaxTar degree; //orig,Leo
          p->Err = MyTd - MyTcm - (s16)E2Data.Variables.CoolTdShMaxTar degree;    //append,Leo
        }
        else
          p->Err = CA_INVALID_VALUE;
      }
      else
      {
        p->Err = CA_INVALID_VALUE;
      }
      break;
    default: break;
  }
}

static void EEVProtectObj_GetActParam(TActParam* p)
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
  s16 shs = 0;
  s16 tempVal = 0;
  s16 temp = 0;
  static TTMR * TMR_LEVRST = TMR_NULL;
  //static u16 TIM20S = 0;
  static u16 TimLEV = 0;
  static s16 TdLowPrct = 0;

  switch(LEV_STS)
  {
  case LEVSTS_INIT:
    if(TMR_NULL == TMR_LEVRST) 
    TMR_LEVRST = TMR_Get(TMR_1SEC, TMR_DIR_DEC, ENABLE, TMR_STATE_RUNNING, 0); //获取定时器
      //电子膨胀阀要根据内机的数量来定,现在暂时为2个
    LEV1.Exist = 1; 
    LEV2.Exist = 1; 
    //LEV3.Exist = 1;
    //LEV4.Exist = 1;
    //LEV5.Exist = 1;
      TMR_Stop(TMR_LEVRST);
      LEV_STS = LEVSTS_STARTRESET;
      EEVProtectObj.Init();
      EEVProtectObj.ResetObj(EEV_SHS_COOLING);
      EEVProtectObj.ResetObj(EEV_LOW_PROTECT);
      EEVProtectObj.ResetObj(EEV_HIGH_PROTECT);
      break;

  case LEVSTS_STARTRESET: /* 刚上电初始化,多关560步 */
    EEV_Reset(ResetArray,255);
    LEV_STS=LEVSTS_RESETTING;
    break;

  case LEVSTS_RESETTING: /* 系统是否完成上电初始化 */
    if(EEV_Reset(0,0))  //等待膨胀阀复位完成
    {
      TMR_SetVal(TMR_LEVRST, (u32)60*60*24);      
      TMR_Start(TMR_LEVRST);
      LEV_STS = LEVSTS_STOP;
      //新增,待检验
      //resetFinish = 1;
    }
    break;

  case LEVSTS_STOP: /* 等待开机 */
    //if(/*RUNSTS>=RS_STARTUP && */XCT_GetCurVal(&INVComp)!=0)/* 系统接受开机命令 */
    if (RunSts.Val >= RS_STARTUP)
    {
      getCoolSHS_Kd(MyTd);
      TMR_SetVal(TMR_LEVRST, (u32)60*60*24);      
      TMR_Stop(TMR_LEVRST);
      EEVProtectObj.ResetObj(EEV_SHS_COOLING);
      EEVProtectObj.ResetObj(EEV_LOW_PROTECT);
      EEVProtectObj.ResetObj(EEV_HIGH_PROTECT);
      LEV_STS=LEVSTS_RUNNING;
      resetFinish = 0;
      //相关参数初始化
      TimLEV = 30*40;
      formalTemp = 0x0fff;
      FormalTempTd = 1500;
    }
    else
    {
      //如果机组刚从运行阶段到停机阶段,且无故障,则复位动作
      //如果有故障,则开到相应的开度停30秒,再关闭电子膨胀阀
      if (resetFinish == 0)
      {
        //EEV_Reset(ResetArray,0);
        //LEV_STS=LEVSTS_RESETTING;
        if (Errors.Affected.System)
        {
          ResetEEVToOffStep();
        }
        
        if ( (INVOnOffTime >= 3*60 && Errors.Affected.System > 0)
          || (INVOnOffTime >= 60 && Errors.Affected.System == 0))
        {
          XCT_SetAutoVal(&LEV1, E2Data.Variables.EEVOffPLS);
          XCT_SetAutoVal(&LEV2, 0);
          resetFinish = 1;
          TMR_SetVal(TMR_LEVRST, (u32)60*60*24);
          TMR_Start(TMR_LEVRST);
        }
      }
      else
      {
        if (Errors.Affected.System)
        {
          ResetEEVToOffStep();
        }
        
        if ( (INVOnOffTime >= 3*60 && Errors.Affected.System > 0)
          || (INVOnOffTime >= 60 && Errors.Affected.System == 0))
        {
          XCT_SetAutoVal(&LEV1, E2Data.Variables.EEVOffPLS);
          XCT_SetAutoVal(&LEV2, 0);
          resetFinish = 1;
          TMR_SetVal(TMR_LEVRST, (u32)60*60*24);
          TMR_Start(TMR_LEVRST);
        }
        /* 系统处于停机状态 */
        if(TMR_GetVal(TMR_LEVRST)==0)     /* 24hours进行一次回阀 */
        {
          ResetArray[2]  = XCT_GetCurVal(&LEV1) + 500;
          ResetArray[5]  = XCT_GetCurVal(&LEV1);
          
          ResetArray[8]  = XCT_GetCurVal(&LEV2) + 500;
          ResetArray[11] = XCT_GetCurVal(&LEV2);

          EEV_Reset(ResetArray,0);
          LEV_STS=LEVSTS_RESETTING;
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
      if (E2Param.IndoorParamValue.COPTestEnable == 1)
        return;
      
      if (OpMode == MD_COOL)
      {
        getCoolSHS_Kd(MyTd);
        if (TimLEV == 0)
        {
          if (MyTd < 102 degree)
          {
            if (MyTd >= 90 degree)
              EEVMinPls = E2Data.Variables.CoolEEVMinPls[1];
            else
              EEVMinPls = E2Data.Variables.CoolEEVMinPls[0];
            
            EEVProtectObj.Restart();
            ProtectTarget = EEVProtectObj.DoObj(EEV_SHS_COOLING);
            
            if (MyTd >= 95 degree && ProtectTarget < 0)
              ProtectTarget = 0;
            
            EEVProtectObj.Restart();
            TdLowPrct = EEVProtectObj.DoObj(EEV_LOW_PROTECT);
            
            if ((u16)TdLowPrct != CA_INVALID_VALUE)
            {
              if ((u16)ProtectTarget != CA_INVALID_VALUE)
              {
                //TdLowPrct = TdLowPrct;
                if (TdLowPrct < -1)
                  TdLowPrct = -1;
              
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
                if (TdHighPrct > 2) TdHighPrct = 2;
                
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
            //else
            //{
              //EevReason = LEV_SHH;
            //}
            
            if ((u16)ProtectTarget != CA_INVALID_VALUE)
            {
              ProtectTarget = ProtectTarget;
              if (ProtectTarget < -2)
                ProtectTarget = -2;
              else if (ProtectTarget > 2)
                ProtectTarget = 2;
              
              tempVal = ProtectTarget;
              tempVal += XCT_GetCurVal(&LEV1);
              
              if (tempVal < EEVMinPls) tempVal = EEVMinPls;
              else if (tempVal > 480)
                tempVal = 480;
              
              if (!(RunSts.Val == RS_NORMAL && RunSts.Step == 5))
              {
                XCT_SetAutoVal(&LEV1, tempVal);
              }
              TimLEV = E2Data.Variables.CoolEEVCtrlPeriod * 40;  //30S调节一次
            }
          }
          else
          {
            tempVal = 1 + XCT_GetAutoVal(&LEV1);      
            
            if (tempVal > EEV_HEAT_MAX_RPS) tempVal = EEV_HEAT_MAX_RPS;
            else if (tempVal < EEVMinPls) tempVal = EEVMinPls;
            
            TimLEV = E2Data.Variables.CoolEEVCtrlPeriod * 40;  //30S调节一次
            
            XCT_SetAutoVal(&LEV1, tempVal);
          }
        }
        else
          TimLEV--;
      }
      //制热xs调阀一次
      else if (OpMode == MD_HEAT)
      {
        if (SW_LP.Value == 1)
        {
          LpCnt = 0;
          LpState = 1;
        }
        else
        {
          if (LpState == 1)
          {
            if (LpCnt >= 3 * 60 * 40)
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
        
        //定义制热电子膨胀阀最小开度
        if (LpState == 0)
        {
          if (MyTao < -20 degree)
          {
            EEVMinPls = E2Data.Variables.HeatEEVMinPls[0];
          }
          else if (MyTao < -12 degree)
          {
            EEVMinPls = E2Data.Variables.HeatEEVMinPls[1];
          }
          else if (MyTao < -6 degree)
          {
            EEVMinPls =  E2Data.Variables.HeatEEVMinPls[2];
          }
          else if (MyTao < 6 degree)
          {
            EEVMinPls =  E2Data.Variables.HeatEEVMinPls[3];
          }
          else
          {
            EEVMinPls = E2Data.Variables.HeatEEVMinPls[4];
          }
        }
        else
        {
          //如果低压开关断开,最小开度+20
          if (MyTao < -20 degree)
          {
            EEVMinPls = E2Data.Variables.HeatEEVMinPls[0]+20;
          }
          else if (MyTao < -12 degree)
          {
            EEVMinPls = E2Data.Variables.HeatEEVMinPls[1]+20;
          }
          else if (MyTao < -6 degree)
          {
            EEVMinPls =  E2Data.Variables.HeatEEVMinPls[2]+20;
          }
          else if (MyTao < 6 degree)
          {
            EEVMinPls =  E2Data.Variables.HeatEEVMinPls[3]+20;
          }
          else
          {
            EEVMinPls = E2Data.Variables.HeatEEVMinPls[4]+20;
          }
        }
        
        if (TimLEV == 0)
        {
          if (FormalTempTd == 1500)
            FormalTempTd = MyTd;
          
          if (E2Data.Variables.DschargeHighSet >= 102 && E2Data.Variables.DschargeHighSet <= 120)
          {
            temp = E2Data.Variables.DschargeHighSet degree;
          }
          else
          {
            temp = 102 degree;
          }
          
          if (   MyTd < temp
             || (MyTd >= 100 degree && (XCT_GetCurVal(&INVComp) > 0 && INVOnOffTime <= 3*60 && OutdoorAttribute.CompType == USE_INVCOMP))
             || (MyTd >= 100 degree && (XCT_GetCurVal(&FixComp) > 0 && INVOnOffTime <= 3*60 && OutdoorAttribute.CompType == USE_FIXCOMP)))
          {
            //如果吸气过热度持续低于1℃,则采用大的参数先提升过热度 
            if (MyTao > -17 degree)
            {
              //if (MyTs - MyTdef < -2 degree) //orig,Leo
              if (MyTs - MyTcm < -2 degree) //append,Leo
              {
                EevShLowCnt++;
                if (EevShLowCnt >= 30)
                  EevShLowCnt = 30;
              }
              else
              {
                EevShLowCnt = 0;
              }
              
              if (MyTs - MyTdef > 6 degree)
              {
                EevShHighCnt++;
                if (EevShHighCnt >= 1*30)
                  EevShHighCnt = 1*30;
              }
              else
              {
                EevShHighCnt = 0;
              }
            }
            else
            {
              //if (MyTs - MyTdef < -2 degree) //orig,Leo
              if (MyTs - MyTcm < -2 degree)    //append,Leo
              {
                EevShLowCnt++;
                if (EevShLowCnt >= 30)
                  EevShLowCnt = 30;
              }
              else
              {
                EevShLowCnt = 0;
              }
              
              //if (MyTs - MyTdef > 6 degree)  //orig,Leo
              if (MyTs - MyTcm > 6 degree)     //append,Leo
              {
                EevShHighCnt++;
                if (EevShHighCnt >= 30)
                  EevShHighCnt = 30;
              }
              else
              {
                EevShHighCnt = 0;
              }
            }
            
            if (MyTd > 101 degree && MyTao < -10 degree)
            {
              EevTdHighCnt++;
              if (EevTdHighCnt >= 60)
                EevTdHighCnt = 60;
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
              
              if (E2Data.Variables.HeatEEVCtrlPeriod1 >= 6)
                tempVal = -3;
              else if (E2Data.Variables.HeatEEVCtrlPeriod1 >= 4)
                tempVal = -2;
              else
                tempVal = -1;
            }
            //if (MyTd > 100 degree && tempVal < 0) tempVal = 0;
            
            EEVProtectObj.Restart();
            TdLowPrct = EEVProtectObj.DoObj(EEV_LOW_PROTECT);
            
            if ((u16)TdLowPrct != CA_INVALID_VALUE)
            {
              TdLowPrct = TdLowPrct / 2;
              if (TdLowPrct < -6)
                TdLowPrct = -6;
              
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
              if (TdHighPrct > 10)
                TdHighPrct = 10;
              
              if ((s16)tempVal <= (s16)TdHighPrct)
              {
                EevReason = LEV_TD_HIGH;
                tempVal = TdHighPrct;
              }
            }
            
            tempVal += XCT_GetCurVal(&LEV1);
            
            if (tempVal > 480) 
              tempVal = 480;
            else if (tempVal < EEVMinPls) 
            {
              EevReason = LEV_MIN_LIMIT;
              tempVal = EEVMinPls;
            }
            
            if (!(RunSts.Val == RS_NORMAL && RunSts.Step == 5))
            {
              XCT_SetAutoVal(&LEV1, tempVal);
            }
            
            formalTemp = shs;
            TimLEV = E2Data.Variables.HeatEEVCtrlPeriod1 * 40;  //30S调节一次
          }
          else
          {
            //保护情况30S调节一次
            EevReason = LEV_TD_HIGH;
            
            EEVProtectObj.Restart();
            TdHighPrct = EEVProtectObj.DoObj(EEV_HIGH_PROTECT);
            
            //更改点
            //tempVal = 5 + XCT_GetAutoVal(&LEV1);
            
            if (MyTd - FormalTempTd >= 3 degree)        //特别快
              tempVal = 1 + XCT_GetAutoVal(&LEV1);      
            else if (MyTd - FormalTempTd >= 2 degree)   //比较快
              tempVal = 1 + XCT_GetAutoVal(&LEV1);
            else if (MyTd - FormalTempTd >= 1 degree)   //慢慢升
              tempVal = 1 + XCT_GetAutoVal(&LEV1);
            else if (MyTd - FormalTempTd >= 0)          //不升
              tempVal = 1 + XCT_GetAutoVal(&LEV1);
            else
              tempVal = 1 + XCT_GetAutoVal(&LEV1);     //降2步
            
            if (tempVal > EEV_HEAT_MAX_RPS) tempVal = EEV_HEAT_MAX_RPS;
            else if (tempVal < EEVMinPls) tempVal = EEVMinPls;
            
            XCT_SetAutoVal(&LEV1, tempVal);
            
            TimLEV = E2Data.Variables.HeatEEVCtrlPeriod1*40; //30S调节一次
            
            EevReason = LEV_TD_HIGH;
          }
          
          FormalTempTd = MyTd;
        }
        else
        {
          TimLEV--;
        }
        
        if (EEV_OffsetEnable == 1)
        {
          tempVal = XCT_GetAutoVal(&LEV1);
          EEV_OffsetEnable = 2;
          if (tempVal > EEV_HEAT_MAX_RPS) tempVal = EEV_HEAT_MAX_RPS;
          XCT_SetAutoVal(&LEV1, tempVal);
        }
      }
    }
    else
    {
      FormalTempTd = 150;
      //相关参数初始化
      TimLEV = E2Data.Variables.HeatEEVCtrlPeriod1*40;
      formalTemp = 0x0fff;
      EEVProtectObj.ResetObj(EEV_SHS_COOLING);
      EEVProtectObj.ResetObj(EEV_HIGH_PROTECT);
      EEVProtectObj.ResetObj(EEV_LOW_PROTECT);
    }
    
    if( ((XCT_GetCurVal(&INVComp) == 0 rps && OutdoorAttribute.CompType == USE_INVCOMP)
      ||(XCT_GetCurVal(&FixComp) == 0 && OutdoorAttribute.CompType == USE_FIXCOMP))
      && (RunSts.Val <= RS_THERMOFF))
    {
      EevReason = LEV_TD_HIGH;
      LEV_STS = LEVSTS_STOP;
    }
  }
}

FlagStatus IsLEVResetCmplt(void) //LEV复位完毕
{
  return LEV_STS >= LEVSTS_STOP ? SET : RESET;
}


static void getCoolSHS_Kd(s16 tempTd)
{
  if (tempTd > 95 degree)
  {
    CoolShsKd = (E2Data.Variables.CoolEEVKdCrct[0] - 10) degree;
  }
  else if (tempTd > 90 degree && tempTd <= 95 degree)
  {
    if (CoolShsKd != (E2Data.Variables.CoolEEVKdCrct[0] - 10) degree)
      CoolShsKd = (E2Data.Variables.CoolEEVKdCrct[1] - 10) degree;
  }
  else if (tempTd > 75 degree && tempTd <= 90 degree)
  {
    CoolShsKd = (E2Data.Variables.CoolEEVKdCrct[1] - 10) degree;
  }
  else if (tempTd > 70 degree && tempTd <= 75 degree)
  {
    if (CoolShsKd != (E2Data.Variables.CoolEEVKdCrct[1] - 10) degree)
    {
      CoolShsKd = (E2Data.Variables.CoolEEVKdCrct[2] - 10) degree;
    }
  }
  else if (tempTd > 65 degree && tempTd <= 70 degree)
  {
    CoolShsKd = (E2Data.Variables.CoolEEVKdCrct[2] - 10) degree;
  }
  else if (tempTd > 60 degree && tempTd <= 65 degree)
  {
    if (CoolShsKd != (E2Data.Variables.CoolEEVKdCrct[2] - 10) degree)
    {
      CoolShsKd = (E2Data.Variables.CoolEEVKdCrct[3] - 10) degree;
    }
  }
  else
  {
    CoolShsKd = (E2Data.Variables.CoolEEVKdCrct[3] - 10) degree;
  }
}


static s16 getSHS_HEATING(s16 tempTao, s16 tempInvRPS, u8 typeHP)
{
  s16 ret = 0;
  
  if (XCT_GetCurVal(&INVComp) > (65 rps))
  {
    if (tempTao <= -3 degree) ret = (s16) E2Data.Variables.HeatShsHeatingA[0] degree;
    else if (tempTao > 6 degree) ret = (s16) E2Data.Variables.HeatShsHeatingA[2] degree;
    else ret = (s16) E2Data.Variables.HeatShsHeatingA[1] degree;
  }
  else
  {
    if (tempTao <= -3 degree) ret = (s16) E2Data.Variables.HeatShsHeatingB[0] degree;
    else if (tempTao > 6 degree) ret = (s16) E2Data.Variables.HeatShsHeatingB[2] degree;
    else ret = (s16) E2Data.Variables.HeatShsHeatingB[1] degree;
  }
  return ret;
}


static s16 getHeatAdjust(s16 tempTSH, s16 detaTSH)
{
  if (detaTSH > 2 degree)
  {
    detaTSH = 2 degree;
  }
  else if (detaTSH < -2 degree)
  {
    detaTSH = -2 degree;
  }
  detaTSH = (detaTSH + 2 degree + 5)/10;
  
  if (tempTSH > 5 degree)
  {
    tempTSH = 5 degree;
  }
  else if (tempTSH < -5 degree)
  {
    tempTSH = -5 degree;
  }
  tempTSH = (tempTSH + 5 degree + 5) / 10;
  
  return heatAdjustTab[tempTSH][detaTSH];
}


void ResetEEVToOffStep(void)
{
  XCT_SetAutoVal(&LEV1, 400);
}
