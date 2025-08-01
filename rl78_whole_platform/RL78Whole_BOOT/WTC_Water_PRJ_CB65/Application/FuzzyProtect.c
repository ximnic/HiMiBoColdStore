#include "r_cg_macrodriver.h"
#include "mytypedefine.h"
#include "FuzzyProtect.h"
#include "RunStsMk.h"
#include "Sensors.h"
#include "ChInvCompDriver.h"
#include "MDMAKE.h"
#include "indoorproxy.h"
#include "outdoorProxy.h"
#include "INVCompLmtManager.h"
#include "DIO.h"
#include "RS_Normal.h"
#include "BitIO.h"
#include "macrodefine.h"
#include "EeValue1.h"
#include "ControlAlg.h"
#include "WaterSterilized.h"
#include "WinterDefrostCheck.h"

CreateActuator(OutputCapacity, 7);

s16 TdHighLimitVal;

u8  ActiveOne;

TlimitedPrctTCB TdHighLimitTCB;
TlimitedPrctTCB PdHighLimitTCB;
TlimitedPrctTCB TempSetTCB;
TlimitedPrctTCB InvTemprLimitTCB;
TlimitedPrctTCB InvCrntHighTCB;
TlimitedPrctTCB IptCrntHighTCB;
TlimitedPrctTCB PsLowLimitTCB;
TLimitedFlg LimitedFlg;

//限频保护运行函数,每25Ms运行一次 0
void RunFuzzyProtect(void)
{
  static u16 initFlg = 0;
  s16 temp = CA_INVALID_VALUE;
  s16 temp1 = CA_INVALID_VALUE;
  s16 s16ToutdefApp = 0;
  
   if ( SNS_ToutDef.isRev )
    s16ToutdefApp = MyTcm;
   else
    s16ToutdefApp = MyToutDef;
   
  //初始化OutputCapacity
  if (initFlg == 0)
  {
    initFlg = 1;

    TdHighLimitTCB.EnablePrct = 0;
    TdHighLimitTCB.LimitedVal = CA_INVALID_VALUE;
    TdHighLimitTCB.Tmr = 0;

    PdHighLimitTCB.EnablePrct = 0;
    PdHighLimitTCB.LimitedVal = CA_INVALID_VALUE;
    PdHighLimitTCB.Tmr = 0;

    TempSetTCB.EnablePrct = 0;
    TempSetTCB.LimitedVal = CA_INVALID_VALUE;
    TempSetTCB.Tmr = 0;

    InvTemprLimitTCB.EnablePrct = 0;
    InvTemprLimitTCB.LimitedVal = CA_INVALID_VALUE;
    InvTemprLimitTCB.Tmr = 0;

    //TempDiffHighTCB.EnablePrct = 0;
    //TempDiffHighTCB.LimitedVal = CA_INVALID_VALUE;
    //TempDiffHighTCB.Tmr = 0;

    InvCrntHighTCB.EnablePrct = 0;
    InvCrntHighTCB.LimitedVal = CA_INVALID_VALUE;
    InvCrntHighTCB.Tmr = 0;

    IptCrntHighTCB.EnablePrct = 0;
    IptCrntHighTCB.LimitedVal = CA_INVALID_VALUE;
    IptCrntHighTCB.Tmr = 0;

    //TempDiffHighTCB.EnablePrct = 0;
    //TempDiffHighTCB.LimitedVal = CA_INVALID_VALUE;
    //TempDiffHighTCB.Tmr = 0;

    PsLowLimitTCB.EnablePrct = 0;
    PsLowLimitTCB.LimitedVal = CA_INVALID_VALUE;
    PsLowLimitTCB.Tmr = 0;

    //TwoHighLimitTCB.EnablePrct = 0;
    //TwoHighLimitTCB.LimitedVal = CA_INVALID_VALUE;
    //TwoHighLimitTCB.Tmr = 0;

    OutputCapacity_Init();
  }

  //根据制冷吸气温度调节,制热排气温度调节判断 0
  if (RunSts.Val == RS_NORMAL && RunSts.Step == 2)
  {
    if (TempSetTCB.Tmr >= 40 * 30) //30S获取一次 0
    {
      TempSetTCB.Tmr = 0;
      OutputCapacity.Restart();
      temp = OutputCapacity.DoObj(CAP_TempSet);
      if ((u16)temp != CA_INVALID_VALUE)
        temp1 = temp * 5;

      if ((u16)temp != CA_INVALID_VALUE && temp < 0)
        TempSetTCB.LimitedVal = temp * 5;
      else if ((u16)temp != CA_INVALID_VALUE && temp > 0)
        TempSetTCB.LimitedVal = temp * 2;

      if ((u16)temp != CA_INVALID_VALUE)
        TempSetTCB.EnablePrct = 1;
    }
    else
      TempSetTCB.Tmr++;
  }
  else
  {
    OutputCapacity.ResetObj(CAP_TempSet);
    TempSetTCB.LimitedVal = CA_INVALID_VALUE;
  }

  //排气温度过高限制频率保护 0
  //根据状态判断是否需要使用模糊控制保护 0
  if (RunSts.Val < RS_STARTUP)
  {
    LimitedFlg.TdHigh = 0;
    OutputCapacity.ResetObj(CAP_TdHigh);
  }
  else
  {
    if (TdHighLimitTCB.Tmr >= 10 * 40) //执行10s
    {
      TdHighLimitTCB.Tmr = 0;
      OutputCapacity.Restart();
      temp = OutputCapacity.DoObj(CAP_TdHigh);  //获取限频保护执行值 0

      if ((u16)temp != CA_INVALID_VALUE)
      {
        if ((u16)temp1 != CA_INVALID_VALUE && temp < temp1)
          temp1 = temp;
        else if ((u16)temp1 == CA_INVALID_VALUE)
          temp1 = temp;
      }

      if ((u16)temp == CA_INVALID_VALUE)
      {
        TdHighLimitVal = 0;
        TdHighLimitTCB.EnablePrct = 0;
        TdHighLimitTCB.LimitedVal = CA_INVALID_VALUE;
        LimitedFlg.TdHigh = 0;
      }
      else
      {
        //限制频率执行值只有在小于0 且 排气温度>80度 0
        //if (temp < 0 && MyTd > 80 degree && XCT_GetCurVal(&INVComp)) //append,Leo
        if (temp < 0 && MyTd > 96 degree && XCT_GetCurVal(&INVComp))  //orig,Leo
        {
          if (temp < (s16) - 6 rps) temp = (s16) - 6 rps;
          
          TdHighLimitTCB.EnablePrct = 1;
          TdHighLimitTCB.LimitedVal = temp;
          LimitedFlg.TdHigh = 1;
        }
        else
        {
          if (temp < 0)
            TdHighLimitTCB.LimitedVal = 6 rps;
          else
            TdHighLimitTCB.LimitedVal = temp;

          TdHighLimitTCB.EnablePrct = 0;
          LimitedFlg.TdHigh = 0;
        }
      }
    }
    else
      TdHighLimitTCB.Tmr++;
  }

  //排气,压力过高限制频率 0
  if (RunSts.Val < RS_STARTUP)
  {
    LimitedFlg.PdHigh = 0;
    OutputCapacity.ResetObj(CAP_PdHigh);
  }
  else if (RunSts.Val >= RS_STARTUP && XCT_GetCurVal(&INVComp) > 0)
  {
    if (PdHighLimitTCB.Tmr >= 40 * 10) //10S
    {
      PdHighLimitTCB.Tmr = 0;
      OutputCapacity.Restart();
      temp = OutputCapacity.DoObj(CAP_PdHigh);  //获取限频保护执行值  0

      if ((u16)temp1 != CA_INVALID_VALUE && temp < temp1)
        temp1 = temp;
      else if ((u16) temp1 == CA_INVALID_VALUE)
        temp1 = temp;

      if ((u16)temp == CA_INVALID_VALUE)
      {
        PdHighLimitTCB.EnablePrct = 0;
        PdHighLimitTCB.LimitedVal = CA_INVALID_VALUE;
        LimitedFlg.PdHigh = 0;
      }
      else 
      {
       if (    temp < 0
            && (   ((MyTcm > 45 degree)  && OpMode == MD_COOL) 
                   //|| ((MyTliq > 40 degree) && OpMode == MD_HEAT))) 
                || (E2Data.Variables.UseSensorTidrEm &&((MyTidrEm > 40 degree) && OpMode == MD_HEAT))
                )
           ) 
        {
          PdHighLimitTCB.EnablePrct = 1;
          PdHighLimitTCB.LimitedVal = temp;
          LimitedFlg.PdHigh = 1;
        }
        else
        {
          if (temp < 0)
            PdHighLimitTCB.LimitedVal = 6 rps;
          else
            PdHighLimitTCB.LimitedVal = temp;
          PdHighLimitTCB.EnablePrct = 0;
          LimitedFlg.PdHigh = 0;
        }
      }
    }
    else
    {
      PdHighLimitTCB.Tmr++;
    }
  }
  else
  {
    PdHighLimitTCB.EnablePrct = 0;
    PdHighLimitTCB.LimitedVal = 0;
    LimitedFlg.PdHigh = 0;
  }

  //if (RunSts.Val < RS_STARTUP || RunSts.Val == RS_OILRETURN)
  if ( RunSts.Val <= RS_STARTUP || RunSts.Val == RS_OILRETURN || RunSts.Val == RS_COOL_DEFROST )
  {
    LimitedFlg.PsLow = 0;
    PsLowLimitTCB.LimitedVal = CA_INVALID_VALUE;
    OutputCapacity.ResetObj(CAP_PsLow);
  }
  //else if (RunSts.Val >= RS_STARTUP && XCT_GetCurVal(&INVComp) > 0)
  else if (RunSts.Val > RS_STARTUP && XCT_GetCurVal(&INVComp) > 0)
  {
    if (PsLowLimitTCB.Tmr >= 15 * 40)
    {
      PsLowLimitTCB.Tmr = 0;
      OutputCapacity.Restart();
      temp = OutputCapacity.DoObj(CAP_PsLow);

      if ((u16)temp1 != CA_INVALID_VALUE && temp < temp1)
        temp1 = temp;
      else if ((u16) temp1 == CA_INVALID_VALUE)
        temp1 = temp;

      if ((u16)temp == CA_INVALID_VALUE)
      {
        PsLowLimitTCB.EnablePrct = 0;
        PsLowLimitTCB.LimitedVal = CA_INVALID_VALUE;
        LimitedFlg.PsLow = 0;
      }
      else
      {
        //if (temp < 0 && MyTdef < -10 degree && OpMode == MD_HEAT)  //模拟制热低压  0 
        //if (temp < 0 && MyToutDef < -10 degree && OpMode == MD_HEAT)  //模拟制热低压  0
        if (temp < 0 && s16ToutdefApp < -10 degree && OpMode == MD_HEAT)  //模拟制热低压  0
        {
          PsLowLimitTCB.EnablePrct = 1;
          PsLowLimitTCB.LimitedVal = temp;
          LimitedFlg.PsLow = 1;
        }
        //else if (temp < 0 && MyTliq < -2 degree && OpMode == MD_COOL) //模拟制冷低压 0 
        else if (temp < 0 && E2Data.Variables.UseSensorTidrEm && MyTidrEm < -2 degree && OpMode == MD_COOL) 
        {
          PsLowLimitTCB.EnablePrct = 1;
          PsLowLimitTCB.LimitedVal = temp;
          LimitedFlg.PsLow = 1;
        }
        //else if (temp < 0 && E2Data.Variables.UsePressureLow && MyPs_t < -2 degree && OpMode == MD_COOL) 
        else if (temp < 0 && E2Data.Variables.UsePressureLow && MyPs_t < -5 degree && OpMode == MD_COOL) 
        {
          PsLowLimitTCB.EnablePrct = 1;
          PsLowLimitTCB.LimitedVal = temp;
          LimitedFlg.PsLow = 1;
        }
        else
        {
          PsLowLimitTCB.EnablePrct = 0;
          if (temp < 0)
            PsLowLimitTCB.LimitedVal = 6 rps;
          else
            PsLowLimitTCB.LimitedVal = temp;
          LimitedFlg.PsLow = 0;
        }
      }
    }
    else
    {
      PsLowLimitTCB.Tmr++;
    }
  }

  //驱动散热片温度过高限频 0
  if (XCT_GetCurVal(&INVComp))
  {
    if (InvTemprLimitTCB.Tmr >= 15 * 40)
    {
      InvTemprLimitTCB.Tmr = 0;
      OutputCapacity.Restart();
      temp = OutputCapacity.DoObj(CAP_IPMHigh);

      if ((u16)temp1 != CA_INVALID_VALUE && temp < temp1)
        temp1 = temp;
      else if ((u16) temp1 == CA_INVALID_VALUE)
        temp1 = temp;

      if ((u16)temp == CA_INVALID_VALUE)
      {
        InvTemprLimitTCB.Tmr = 0;
        InvTemprLimitTCB.EnablePrct = 0;
        InvTemprLimitTCB.LimitedVal = CA_INVALID_VALUE;
      }
      else
      {
        if (temp < 0 && INVComp.Tempture > 45 degree)
        {
          InvTemprLimitTCB.EnablePrct = 1;
          InvTemprLimitTCB.LimitedVal = temp;
          LimitedFlg.IPMHigh = 1;
        }
        else
        {
          if (temp < 0)
            InvTemprLimitTCB.LimitedVal = 6 rps;
          else
            InvTemprLimitTCB.LimitedVal = temp;
          InvTemprLimitTCB.Tmr = 0;
          InvTemprLimitTCB.EnablePrct = 0;
        }
      }
    }
    else
    {
      InvTemprLimitTCB.Tmr++;
    }
  }
  else
  {
    LimitedFlg.IPMHigh = 0;
    OutputCapacity.ResetObj(CAP_IPMHigh);
  }

  if (XCT_GetCurVal(&INVComp))
  {
    if (IptCrntHighTCB.Tmr >= 1 * 40)
    {
      IptCrntHighTCB.Tmr = 0;
      OutputCapacity.Restart();
      temp = OutputCapacity.DoObj(CAP_IptCrntHigh);

      if ((u16)temp != CA_INVALID_VALUE && temp1 != CA_INVALID_VALUE && temp * 2 < temp1)
        temp1 = temp;
      else if ((u16) temp1 == CA_INVALID_VALUE)
        temp1 = temp;

      if ((u16)temp == CA_INVALID_VALUE)
      {
        IptCrntHighTCB.Tmr = 0;
        IptCrntHighTCB.EnablePrct = 0;
        IptCrntHighTCB.LimitedVal = CA_INVALID_VALUE;
      }
      else
      {
        if (temp < 0)
        {
          IptCrntHighTCB.EnablePrct = 1;
          IptCrntHighTCB.LimitedVal = temp;
          LimitedFlg.IiptHigh = 1;
        }
        else
        {
          if (temp < 0)
            IptCrntHighTCB.LimitedVal = 6 rps;
          else
            IptCrntHighTCB.LimitedVal = temp;
          IptCrntHighTCB.Tmr = 0;
          IptCrntHighTCB.EnablePrct = 0;
          LimitedFlg.IiptHigh = 0;
        }
      }
    }
    else
    {
      IptCrntHighTCB.Tmr++;
    }
  }
  else
  {
    LimitedFlg.IiptHigh = 0;
    OutputCapacity.ResetObj(CAP_IptCrntHigh);
  }

  if (XCT_GetCurVal(&INVComp))
  {
    if (InvCrntHighTCB.Tmr >= 1 * 40)
    {
      InvCrntHighTCB.Tmr = 0;
      OutputCapacity.Restart();
      temp = OutputCapacity.DoObj(CAP_InvCrntHigh);

      if ((u16)temp != CA_INVALID_VALUE && temp1 != CA_INVALID_VALUE && temp * 2 < temp1)
        temp1 = temp;
      else if ((u16) temp1 == CA_INVALID_VALUE)
        temp1 = temp;

      if ((u16)temp == CA_INVALID_VALUE)
      {
        InvCrntHighTCB.Tmr = 0;
        InvCrntHighTCB.EnablePrct = 0;
        InvCrntHighTCB.LimitedVal = CA_INVALID_VALUE;
      }
      else
      {
        if (temp < 0)
        {
          InvCrntHighTCB.EnablePrct = 1;
          InvCrntHighTCB.LimitedVal = temp;
          LimitedFlg.IOVLHigh = 1;
        }
        else
        {
          if (temp < 0)
            InvCrntHighTCB.LimitedVal = 6 rps;
          else
            InvCrntHighTCB.LimitedVal = temp;
          InvCrntHighTCB.Tmr = 0;
          InvCrntHighTCB.EnablePrct = 0;
          LimitedFlg.IOVLHigh = 0;
        }
      }
    }
    else
    {
      InvCrntHighTCB.Tmr++;
    }
  }
  else
  {
    LimitedFlg.IOVLHigh = 0;
    OutputCapacity.ResetObj(CAP_InvCrntHigh);
  }

  if (  temp1 < 0
        && (u16)temp1 != CA_INVALID_VALUE
        && (  PdHighLimitTCB.EnablePrct
            ||TdHighLimitTCB.EnablePrct
            ||IptCrntHighTCB.EnablePrct
            ||InvTemprLimitTCB.EnablePrct
            ||PsLowLimitTCB.EnablePrct
            ||InvCrntHighTCB.EnablePrct))
  {
    if (INVComp.RpsLimitorDownType)
    {
      temp1 = (s16)((s16)temp1 + 2) / 4 + XCT_GetCurVal(&INVComp);
    }
    else if (RunSts.Val != RS_OILRETURN && RunSts.Val != RS_HEAT_DEFROST)
    {
      temp1 = (s16)((s16)temp1 + 2) / 4 + INVComp.Cmd_Auto; //Normal阶段还是要改用Cmd,跳频点会有问题 0
    }
    else
    {
      temp1 = (s16)((s16)temp1 + 2) / 4 + INVComp.Cmd_Auto;
    }

    if (temp1 > INVComp.MaxRPS)
      temp1 = INVComp.MaxRPS;
    else if (temp1 < INVComp.MinRPS)
      temp1 = INVComp.MinRPS;

    if (OpMode != MD_IDLE && RunSts.Val >= RS_STARTUP)
    {
      //关机时不执行限降频操作,由于需要去掉temp1 < INVComp.Cmd_Auto条件,所以增补停机条件  0
      //进入除霜时不进行限降频操作  0
      if (  !(RunSts.Val == RS_NORMAL  && (RunSts.Step == 4 || RunSts.Step == 5))
            && !(RunSts.Val == RS_HEAT_DEFROST && (RunSts.Step == 0 || RunSts.Step == 1)))
      {
        if (((u16)temp1 != CA_INVALID_VALUE))
        {
          XCT_SetAutoVal(&INVComp, temp1);
          SetCompDecSpeed(INV_FAST);
          MostSeriousLmt = COMP_RPS_FAST_DOWN;
        }
      }
    }
  }
  else
  {
    if (    !PdHighLimitTCB.EnablePrct
         && !TdHighLimitTCB.EnablePrct
         && !InvTemprLimitTCB.EnablePrct
         && !PsLowLimitTCB.EnablePrct
         && !IptCrntHighTCB.EnablePrct
         && !InvCrntHighTCB.EnablePrct)
    {
      MostSeriousLmt = COMP_RPS_NORMAL;
    }
  }
}


/* 设置算法集和各个算法对象的参数
 * 可以采用 AddNewAlg 和 ConfigAlg 函数设置各个算法对象 */
void OutputCapacity_Init(void)
{
  static s16 TdHighHistory[ErrHistoryBufferSize(5)];
  static s16 TINVFinHighHistory[ErrHistoryBufferSize(5)];
  static s16 TempSetHistory[ErrHistoryBufferSize(5)];

  TAlgConfig AlgConfig;
  //
  AlgConfig.PID.Err.Range_Min      =  -4 degree;
  AlgConfig.PID.Err.Range_Max      =   4 degree;
  AlgConfig.PID.Err.DeadRange_Min  =  -2;
  AlgConfig.PID.Err.DeadRange_Max  =   2;
  AlgConfig.PID.DErr.Range_Min     =  -2 degree;
  AlgConfig.PID.DErr.Range_Max     =   2 degree;
  AlgConfig.PID.DErr.DeadRange_Min =  -2;
  AlgConfig.PID.DErr.DeadRange_Max =   2;
  AlgConfig.PID.Cd_Div = 10;
  AlgConfig.PID.Cd_Mul = 15;
  AlgConfig.PID.Gain_Div = 50;
  AlgConfig.PID.Gain_Mul = 15;
  OutputCapacity.AddNewObj(CAP_TempSet, CA_SEL_DEC);
  OutputCapacity.ConfigObj(CAP_TempSet, CA_TYPE_PID, &AlgConfig);
  OutputCapacity.SetDErrDelay(CAP_TempSet, 5, TempSetHistory);

  //排气温度过高保护控制 0
  AlgConfig.Fuzzy.pTable = FuzzyIDPredefined(CAP_TdHigh1);
  AlgConfig.Fuzzy.Gain_Div = CA_INVALID_VALUE;
  AlgConfig.Fuzzy.Gain_Mul = CA_INVALID_VALUE;
  OutputCapacity.AddNewObj(CAP_TdHigh, CA_SEL_DEC);
  OutputCapacity.ConfigObj(CAP_TdHigh, CA_TYPE_FUZZY, &AlgConfig);
  OutputCapacity.SetDErrDelay(CAP_TdHigh, 5, TdHighHistory);

  // 排气压力过高保护控制: 饱和温度0.1度 0
  AlgConfig.PID.Err.Range_Min      = -125;   // -800
  AlgConfig.PID.Err.Range_Max      =  125;   //  800
  AlgConfig.PID.Err.DeadRange_Min  =  -4;    //  -25
  AlgConfig.PID.Err.DeadRange_Max  =   4;    //   25
  AlgConfig.PID.DErr.Range_Min     = -25;    // -150
  AlgConfig.PID.DErr.Range_Max     =  25;    //  150
  AlgConfig.PID.DErr.DeadRange_Min =  -3;    //  -10
  AlgConfig.PID.DErr.DeadRange_Max =   3;    //   10
  AlgConfig.PID.Cd_Div = 1;
  AlgConfig.PID.Cd_Mul = 2;
  AlgConfig.PID.Gain_Div = 1;   //100
  AlgConfig.PID.Gain_Mul = 5;   //68
  OutputCapacity.AddNewObj(CAP_PdHigh, CA_SEL_DEC);
  OutputCapacity.ConfigObj(CAP_PdHigh, CA_TYPE_PID, &AlgConfig);

  //吸气压力过低保护控制 0
  AlgConfig.PID.Err.Range_Min      = -90;  // -250;
  AlgConfig.PID.Err.Range_Max      = 220;  //  600;
  AlgConfig.PID.Err.DeadRange_Min  =  -5;  //   -8;
  AlgConfig.PID.Err.DeadRange_Max  =   5;  //    8;
  AlgConfig.PID.DErr.Range_Min     = -60;  // -150;
  AlgConfig.PID.DErr.Range_Max     =  60;  //  150;
  AlgConfig.PID.DErr.DeadRange_Min =  -2;  //   -4;
  AlgConfig.PID.DErr.DeadRange_Max =   2;  //    4;
  AlgConfig.PID.Cd_Div = 1;
  AlgConfig.PID.Cd_Mul = 3;
  AlgConfig.PID.Gain_Div = 10; //100
  AlgConfig.PID.Gain_Mul = 18; //68
  OutputCapacity.AddNewObj(CAP_PsLow, CA_SEL_DEC);
  OutputCapacity.ConfigObj(CAP_PsLow, CA_TYPE_PID, &AlgConfig);

  //IPM温度过高 0
  AlgConfig.PID.Err.Range_Min      = -10 degree;
  AlgConfig.PID.Err.Range_Max      =  10 degree;
  AlgConfig.PID.Err.DeadRange_Min  =  -1 degree;
  AlgConfig.PID.Err.DeadRange_Max  =   1 degree;
  AlgConfig.PID.DErr.Range_Min     =  -3 degree;
  AlgConfig.PID.DErr.Range_Max     =   3 degree;
  AlgConfig.PID.DErr.DeadRange_Min =  -1 degree;
  AlgConfig.PID.DErr.DeadRange_Max =   1 degree;
  AlgConfig.PID.Cd_Div = 10;
  AlgConfig.PID.Cd_Mul = 15;
  AlgConfig.PID.Gain_Div = 50;
  AlgConfig.PID.Gain_Mul = 34;
  OutputCapacity.AddNewObj(CAP_IPMHigh, CA_SEL_DEC);
  OutputCapacity.ConfigObj(CAP_IPMHigh, CA_TYPE_PID, &AlgConfig);
  OutputCapacity.SetDErrDelay(CAP_IPMHigh, 5, TINVFinHighHistory);

  AlgConfig.Fuzzy.pTable = FuzzyIDPredefined(CAP_IOVL1);
  AlgConfig.Fuzzy.Gain_Div = CA_INVALID_VALUE;
  AlgConfig.Fuzzy.Gain_Mul = CA_INVALID_VALUE;
  OutputCapacity.AddNewObj(CAP_InvCrntHigh, CA_SEL_DEC);
  OutputCapacity.ConfigObj(CAP_InvCrntHigh, CA_TYPE_FUZZY, &AlgConfig);

  //输入电流保护 0
  AlgConfig.Fuzzy.pTable = FuzzyIDPredefined(CAP_IOVL1);
  AlgConfig.Fuzzy.Gain_Div = CA_INVALID_VALUE;
  AlgConfig.Fuzzy.Gain_Mul = CA_INVALID_VALUE;
  OutputCapacity.AddNewObj(CAP_IptCrntHigh, CA_SEL_DEC);
  OutputCapacity.ConfigObj(CAP_IptCrntHigh, CA_TYPE_FUZZY, &AlgConfig);
}

/* 调用时传来的偏差和极限输出都是无效值,增益为初始化设定的值(非上次的值)
 * 调用时传递的TObjParam*的IsReset为非零值时,表示复位或重新计算
 * 在返回的p中设置对应算法的偏差值,增益和控制输出的最值
 * 返回的偏差设为无效值时,将停止计算,并将结果设为无效(CA_INVALID_VALUE)
 * 返回的极限输出设为无效值时,将不进行输出范围检查
 * 返回的增益等于无效值时,采用初始化时的值
 * 对于预定义的模糊控制,其最终增益等于内部默认值乘以本次设定值,其他的控制算法一律替换掉初始化时的值,但不保存 */
static void OutputCapacity_GetObjParam(u8 id, TObjParam *p)
{
  static u8 HoldState = 0;
  s16 target = 0, temp = 0;
  
  if(p->IsReset)
  {
    p->Err = CA_INVALID_VALUE;
    return;
  }

  switch(id)
  {
    case CAP_TempSet:
      target = IU.IDs[0]._TaiCmd;

      if (OpMode == MD_COOL)
      {
        //temp = IU.IDs[0]._Tei + (s16)((s16)E2Data.Variables.WaterInCorrect - 10) degree; 
        //temp = IU.IDs[0]._Tindoor + (s16)((s16)E2Data.Variables.WaterInCorrect - 10) degree; 
        temp = IU.IDs[0]._Tindoor + (s16)((s16)E2Data.Variables.TindoorCorrect - 10) degree; 
        
        p->Err = temp - target;

#if 0  
        //出水温度低于7度开始强制限频0
        if(IU.IDs[0]._Teo <= 7 degree)
          p->Err = -1;
#endif
 
#if 0  
        if (p->Err > 0)
          p->Gain_Mul = E2Data.Variables.UpSpeed;
        else
          p->Gain_Mul = 20;

        p->Gain_Div = 50;
#endif 

        
        if ( temp - target >= (s16)5 degree )
        {
          p->Err = temp - target;
          p->Gain_Mul = E2Data.Variables.UpSpeed;
          //p->Gain_Mul = 50;
          p->Gain_Div = 50;
        }
        else if ( temp - target >= (s16)2 degree )
        {
          //if (E2Param.IndoorParamValue.ShutOffMode == 0) //到温停机 0
          if (0) 
          {
            p->Err = temp - target + (s16)10 degree;
          }
          else
          {
            p->Err = temp - target;
          }
          p->Gain_Mul = E2Data.Variables.UpSpeed/2;
          //p->Gain_Mul = 50;
          p->Gain_Div = 50;
        }
        else if ( temp - target >= (s16)1 degree )
        {
          if ( E2Param.IndoorParamValue.ShutOffMode == 0) //到温停机 0
          {
            //p->Err = temp - target + (s16)10 degree;
            p->Err = temp - target + (s16)1 degree + (s16)E2Param.IndoorParamValue.CoolHeatStopTemprDiff degree;
          }
          else if ( E2Param.IndoorParamValue.ShutOffMode == 1) //保持 0
          {
            //p->Err = temp - target - (s16)1 degree;
            p->Err = temp - target - (s16)5;
          }
          else //智能模式, 0℃以上,到温停,以下则到温保持 0 
          {
            if ( HoldState == 0 )
            {
              if ( MyTao > (s16)((s16)E2Param.IndoorParamValue.CoolShutOffTempr - 20) degree + 1 degree)
               HoldState = 1;

              p->Err = temp - target - (s16)2 degree;
            }
            else
            {
              if (MyTao < (s16)((s16)E2Param.IndoorParamValue.CoolShutOffTempr - 20) degree - 1 degree)
                HoldState = 0;

              if (INVOnOffTime > (u32)30 * 60)
               //p->Err = temp - target + (s16)10 degree;
               p->Err = temp - target + (s16)1 degree;
              else
               p->Err = temp - target;
            }
          }

          p->Gain_Mul = E2Data.Variables.UpSpeed / 4;
          p->Gain_Div = 50;
        }
        else
        {
          if ( E2Param.IndoorParamValue.ShutOffMode == 0) //到温停机 0
          {
            //p->Err = temp - target + (s16)10 degree;
            p->Err = temp - target + (s16)1 degree + (s16)E2Param.IndoorParamValue.CoolHeatStopTemprDiff degree;
          }
          else if ( E2Param.IndoorParamValue.ShutOffMode == 1) //保持 0
          {
            //p->Err = temp - target - (s16)1 degree;
            p->Err = temp - target - (s16)5;
          }
          else //智能模式, 0℃以上,到温停,以下则到温保持 0 
          {
            if ( HoldState == 0 )
            {
              if ( MyTao > (s16)((s16)E2Param.IndoorParamValue.CoolShutOffTempr - 20) degree + 1 degree)
               HoldState = 1;

              p->Err = temp - target - (s16)1 degree;
            }
            else
            {
              if (MyTao < (s16)((s16)E2Param.IndoorParamValue.CoolShutOffTempr - 20) degree - 1 degree)
                HoldState = 0;

              if (INVOnOffTime > (u32)25 * 60)
               p->Err = temp - target + (s16)2 degree;
              else
               p->Err = temp - target - (s16)1 degree;
            }
          }
          p->Gain_Mul = E2Data.Variables.UpSpeed / 4;
          p->Gain_Div = 50;
        }
        
      }
      else if (OpMode == MD_HEAT)
      {
        if (IU.IDs[0]._ModeCmd == MDCMD_HEAT)
        {
#if 0 
          if (E2Param.IndoorParamValue.HeatInOutWaterSelect)
            temp = IU.IDs[0]._Teo + (s16)((s16)E2Data.Variables.WaterOutCorrect - 10) degree;
          else
            //temp = IU.IDs[0]._Tei + (s16)((s16)E2Data.Variables.WaterInCorrect - 10) degree; 
            temp = IU.IDs[0]._Tindoor + (s16)((s16)E2Data.Variables.WaterInCorrect - 10) degree; 
#endif
          //temp = IU.IDs[0]._Tindoor + (s16)((s16)E2Data.Variables.WaterInCorrect - 10) degree; 
          temp = IU.IDs[0]._Tindoor + (s16)((s16)E2Data.Variables.TindoorCorrect - 10) degree;
          
          if (target - temp >= 5 degree)
          {
            p->Err = target - temp;
            p->Gain_Mul = E2Data.Variables.UpSpeed;
            p->Gain_Div = 50;
          }
          else if (target - temp >= 2 degree)
          {
            //if (E2Param.IndoorParamValue.ShutOffMode == 0) //到温停机 0
            if (0)
            {
              p->Err = target + 10 degree - temp;
            }
            else
            {
              p->Err = target - temp;
            }
            p->Gain_Mul = E2Data.Variables.UpSpeed / 2;
            p->Gain_Div = 50;
          }
          else if (target - temp >= 1 degree)
          {
            if (E2Param.IndoorParamValue.ShutOffMode == 0) //到温停机 0
            {
              p->Err = target + (s16)1 degree - temp + (s16)E2Param.IndoorParamValue.CoolHeatStopTemprDiff degree;
            }
            else if (E2Param.IndoorParamValue.ShutOffMode == 1) //保持 0
            {
              p->Err = target - 1 degree - temp;
            }
            else
            {
              //智能模式, 0度以上,到温停,以下则到温保持。  0
              if (HoldState == 0)
              {
                //0度以下 0
                if (MyTao > (s16)((s16)E2Param.IndoorParamValue.HeatShutOffTempr - 20) degree + 1 degree)
                  HoldState = 1;

                p->Err = target - 2 degree - temp;
              }
              else
              {
                //0度以上 0
                if (MyTao < (s16)((s16)E2Param.IndoorParamValue.HeatShutOffTempr - 20) degree - 1 degree)
                  HoldState = 0;

                if (INVOnOffTime > (u32)30 * 60)
                  //p->Err = target + 10 degree - temp;
                  p->Err = target + 1 degree - temp;
                else
                  p->Err = target - temp;
              }
            }

            p->Gain_Mul = E2Data.Variables.UpSpeed / 4;
            p->Gain_Div = 50;
          }
          else
          {
            if (E2Param.IndoorParamValue.ShutOffMode == 0) //到温停机 0
            {
              //p->Err = target + 10 degree - temp;
              p->Err = target + (s16)1 degree - temp + E2Param.IndoorParamValue.CoolHeatStopTemprDiff degree;
            }
            else if (E2Param.IndoorParamValue.ShutOffMode == 1) //保持 0
            {
              p->Err = target - 1 degree - temp;
            }
            else
            {
              //智能模式, 0度以上,到温停,以下则到温保持。 0
              if (HoldState == 0)
              {
                //0度以下 0
                if (MyTao > (s16)((s16)E2Param.IndoorParamValue.HeatShutOffTempr - 20) degree + 1 degree)
                  HoldState = 1;

                p->Err = target - 1 degree - temp;
              }
              else
              {
                //0度以上 0
                if (MyTao < (s16)((s16)E2Param.IndoorParamValue.HeatShutOffTempr - 20) degree - 1 degree)
                  HoldState = 0;

                //25分钟内恒温,以后到温停 0
                if (INVOnOffTime > (s16)25 * 60)
                  p->Err = target + 2 degree - temp;
                else
                  p->Err = target - 1 degree - temp;
              }
            }
            p->Gain_Mul = E2Data.Variables.UpSpeed / 4;
            p->Gain_Div = 50;
          }
        }
        else if (IU.IDs[0]._ModeCmd == MDCMD_HEAT2 || WaterSterilized) //热水一直处于升频 0
        {
          temp = IU.IDs[0]._Ttank;
          p->Err = 65 degree - temp;
          p->Gain_Mul = E2Data.Variables.UpSpeed;
          p->Gain_Div = 50;
        }
        else if (WinterDefrostStatus == WIN_DERST_OUT_RUN)
        {
          //temp = IU.IDs[0]._Teo; 
          temp = IU.IDs[0]._Tindoor;
          p->Err = 50 degree - temp;
          p->Gain_Mul = E2Data.Variables.UpSpeed;
          p->Gain_Div = 50;
        }
        else
        {
          p->Err = 0;
          p->Gain_Mul = E2Data.Variables.UpSpeed;
          p->Gain_Div = 50;
        }
      }
      else
        p->Err = CA_INVALID_VALUE;
      break;

    case CAP_TdHigh:
      //设定偏差  0
      if (RunSts.Val >= RS_STARTUP)
        p->Err = (s16)E2Data.Variables.TdLmtTar degree - MyTd;
      else
        p->Err = CA_INVALID_VALUE;
      //设定Gain
      //p->Gain_Mul = 5; //orig,Leo
      p->Gain_Mul = 15;  //append,Leo
      p->Gain_Div = 5;
 
      //设定最大 & 最小值  0
      //p->MinValue = CA_INVALID_VALUE; //orig,Leo
      //p->MaxValue = CA_INVALID_VALUE; //orig,Leo
      break;
      
    case CAP_PdHigh:
      if(OpMode == MD_COOL)
      {
        target = (s16)E2Data.Variables.CoolTcmLmtTar degree;

        if(E2Data.Variables.UsePressureHigh)
          temp = MyPd_t;
        else
        {
          if(MyToutDef > MyTcm) 
            temp = MyToutDef;
          else
            temp = MyTcm;

          if ( SNS_ToutDef.isRev ) 
           temp = MyTcm; 
        }

        p->Err = target - temp;
      }
      else if (OpMode == MD_HEAT)
      {
        if (!XCT_GetCurVal(&WV4))
        {
          target = (s16)E2Data.Variables.HeatTcmLmtTar degree;
          if(E2Data.Variables.UsePressureHigh)
            temp = MyPd_t;
          else
            //temp = MyTliq; 
            temp = MyTidrEm;

          p->Err = target - temp;
        }
        else
        {
          target = (s16)E2Data.Variables.CoolTcmLmtTar degree;
          if(E2Data.Variables.UsePressureHigh)
            temp = MyPd_t;
          else
            temp = MyTcm;
            
          p->Err = target - temp;
        }
      }
      else
        p->Err = CA_INVALID_VALUE;
      break;

    case CAP_PsLow:
      if (OpMode == MD_COOL)
      {
        target = (s16)((s16)E2Data.Variables.CoolPsLowLimitTar - 100) degree;
        if(E2Data.Variables.UsePressureLow)
          temp = MyPs_t;
        else
          //temp = MyTliq;//MyTliq; 
          temp = MyTidrEm; 
        p->Err = temp - target;
        p->Err = CA_INVALID_VALUE; 
      }
      else
      {
        target = (s16)((s16)E2Data.Variables.HeatPsLowLimitTar - 100) degree;
        if(E2Data.Variables.UsePressureLow)
        {
          temp = MyPs_t;
          p->Err = temp - target;
        }
        else
          p->Err = CA_INVALID_VALUE;
      }
      break;

    case CAP_IPMHigh:
      if (XCT_GetCurVal(&INVComp) > 0)
      {
        p->Err = (s16)E2Data.Variables.InvTemprLmtTar degree - INVComp.Tempture;
      }
      else
      {
        p->Err = CA_INVALID_VALUE;
      }
      break;

    case CAP_InvCrntHigh:
      if (XCT_GetCurVal(&INVComp) > 0)
      {
        if (MD_COOL == OpMode)
          p->Err = (s16)((s16)E2Data.Variables.CoolInvAmpLimitTar * 10 - INVComp.DCCurrent);
        else
          p->Err = (s16)((s16)E2Data.Variables.HeatInvAmpLimitTar * 10 - INVComp.DCCurrent);
      }
      else
      {
        p->Err = CA_INVALID_VALUE;
      }
      break;

    case CAP_IptCrntHigh:
      if (XCT_GetCurVal(&INVComp) > 0)
      {
        if (OpMode == MD_COOL)
          p->Err = (s16)((u16)E2Data.Variables.CoolACAmpLimitTar * 10 - INVComp.ACCurrent);
        else
          p->Err = (s16)((u16)E2Data.Variables.HeatACAmpLimitTar * 10 - INVComp.ACCurrent);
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

/* 调用时传来的当前值和极限输出是上次调用时设定的值
 * 调用时传递的TActParam*的IsReset为非零值时,表示复位或重新计算
  * 在返回的p中设置执行器的当前位置,最大位置,最小位置(针对汇总全部控制对象之后的值)
 * 返回的极限输出设为无效值(CA_INVALID_VALUE)时,将不进行输出范围检查
返回的当前值为设无效值时,将不能进行全部控制对象的计算 */
static void OutputCapacity_GetActParam(TActParam *p)
{
  //p->CurrentPos = XCT_GetCurVal(&INVComp);
  if (p == 0) return;
  if (p->IsReset) return;
  p->CurrentPos = 0;
  p->MaxPos = CA_INVALID_VALUE;
  p->MinPos = CA_INVALID_VALUE;
}

int16_t Cap_GetControlTemperature(void)
{
  int16_t ret = 0;

  //ret = IU.IDs[0]._Tei; 
  ret = IU.IDs[0]._Tindoor;
  
  return ret;
}

