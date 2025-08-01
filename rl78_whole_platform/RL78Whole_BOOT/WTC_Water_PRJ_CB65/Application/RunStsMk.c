#define RUNSTSMK_GLOBAL
#include "r_cg_macrodriver.h"
#include "RunStsMk.h"
#include "MDMake.h"
#include "IndoorProxy.h"
//#include "StartUpEntry.h"
#include "ErrorManager.h"
#include "RS_Initial.h"
#include "RS_ErrOrOff.h"
#include "RS_ThermOff.h"
#include "RS_Startup.h"
#include "RS_Normal.h"
#include "RS_OilReturn.h"
#include "RS_Pumpdown.h"
//#include "RS_Defrost.h" 
#include "RS_HeatDefrost.h" 
#include "BitIO.h"
#include "myenumtypesdefine.h"
#include "QuietRun.h"
#include "DIO.h"
#include "ChInvCompDriver.h"
#include "OutdoorProxy.h"
#include "MacroDefine.h"
#include "Sensors.h"
#include "EeValue1.h"
#include "RS_CoolDefrost.h"
#include "MiscFunc.h"
#include "OtherLoadControl.h"

#define INV_A_OIL_HZ ((u16)E2Data.Variables.OilReturnActiveRps rps)
#define INV_B_OIL_HZ ((u16)E2Data.Variables.OilReturnTimeClrRps rps)

TTMR *TMR_INVOnOff = TMR_NULL;
TTMR *TMR_INVTotalOn = TMR_NULL;
TTMR *TMR_INVLessThanAHourTmr = TMR_NULL;
static TTMR *TME_INVMoreThanBHourTmr = TMR_NULL;

static u16 GetMaxInvRps(void);
static void INVOnOffTime_Run(void);   
static void INVTotalOnTime_Run(void);    
static void INVOilRunTime_Run(void);
static void CompMaxRpsLmt_Run(void);

void RunSts_Init(void)
{
  if(TMR_NULL == RunSts.TMR ) RunSts.TMR  = TMR_Get(TMR_1SEC, TMR_DIR_INC, TMR_STATE_RUNNING, 0); //
  if(TMR_NULL == RunSts.TMR2) RunSts.TMR2 = TMR_Get(TMR_1SEC, TMR_DIR_INC, TMR_STATE_RUNNING, 0); //
 
  SetRunSts(RS_INITIAL);
}

void RunSts_Run(void)
{
  //SetRunSts(RS_THERMOFF);

  if (RUNSTS == RS_INITIAL)
    RS_InitialRun();   
  else if (RUNSTS == RS_ERROROFF)
    RS_ErrOrOffRun();  
  else if (RUNSTS == RS_THERMOFF)
    RS_ThermOffRun();  
  else if (RUNSTS == RS_STARTUP)
    RS_StartupRun();   
  else if (RUNSTS == RS_NORMAL)
    RS_NormalRun();    
  else if (RUNSTS == RS_OILRETURN)
    RS_OilReturnRun(); 
  else if (RUNSTS == RS_HEAT_DEFROST)
    //RS_DefrostRun();    
    RS_HeatDefrostRun(); 
  else if (RUNSTS == RS_COOL_DEFROST)
    RS_CoolDefrostRun();
  else
   {
     SetRunSts(RS_ERROROFF);
   }

  INVOnOffTime_Run();  
  INVTotalOnTime_Run();
  INVOilRunTime_Run();
  CompMaxRpsLmt_Run();
  CoolDefForceTimer_Run();
  TindoorExpChk();
}


//确定压缩机在正常运行阶段的最大运行频率0
//方法：从几个判断条件中选择一个最小的0
static void CompMaxRpsLmt_Run(void)
{
  u8 INV_Add = 0;
  u8 INV_Reduce = 0;
  //u16 u16Tmp = 0;
  //u8 i = 0;
  static u8 bCoolMaxLock = 0;
  
  if (OpMode == MD_COOL) 
  {
    INV_Add = E2Data.Variables.Cool_INV_PowerFul_Add;
    INV_Reduce = E2Data.Variables.Cool_INV_ECO_Reduce;

    if (E2Data.Variables.CoolMaxRps == 255)
    {
      INVComp.MaxRPS = (u16)GetMaxInvRps();
    }
    else
    {
      INVComp.MaxRPS = (u16)E2Data.Variables.CoolMaxRps rps;
    }
    
    INVComp.MinRPS = (u16)E2Data.Variables.CoolMinRps rps;

    //append,Leo
    if ( MyTd > E2Data.Variables.TdLmtTar degree ) 
    {
      bCoolMaxLock = 1;
    }
    if ( bCoolMaxLock )
    {
      INVComp.MaxRPS = 65 rps;
    }
    if  ( MyTd <= (s16)90 degree ) bCoolMaxLock = 0;
    //end,append,Leo
    
  }
  else if (OpMode == MD_HEAT)
  {
    INV_Add = E2Data.Variables.Heat_INV_PowerFul_Add;
    INV_Reduce = E2Data.Variables.Heat_INV_ECO_Reduce;

    if (E2Data.Variables.HeatMaxRps == 255)
      INVComp.MaxRPS = (u16)GetMaxInvRps();
    else
      INVComp.MaxRPS = (u16)E2Data.Variables.HeatMaxRps rps;

    INVComp.MinRPS = (u16)E2Data.Variables.HeatMinRps rps;
  }
  
  if(INV_Add > 20)
    INV_Add = 20;

  if(INV_Reduce > 20)
    INV_Reduce = 20;

  if (E2Param.IndoorParamValue.RunMode == 1) //节能0
  {  
    //INVComp.MaxRPS = (u16)((u32)(INVComp.MaxRPS * (100 - INV_Reduce)) / 100); 
    INVComp.MaxRPS = getPercent(INVComp.MaxRPS,100 - INV_Reduce);
    if (INVComp.MaxRPS < (u16)35 rps) INVComp.MaxRPS = (u16)35 rps;
  }
  else if (E2Param.IndoorParamValue.RunMode == 2)
  {
    INVComp.MaxRPS = (u16)((u32)(INVComp.MaxRPS * (100 + INV_Add)) / 100);
    if (INVComp.MaxRPS > (u16)110 rps)
      INVComp.MaxRPS = (u16)110 rps;
  }

  if ( SNS_Td.isReplaceEn && SNS_Td.WarnFlg ) //排气故障,最高频,0
  {
    if ( INVComp.MaxRPS > 50 rps )
      INVComp.MaxRPS = 50 rps;
  }

}

#define Heatlist_row      5
#define Heatlist_colume   7

s16 Inv_List_Heat[Heatlist_row][Heatlist_colume] = //5 7
{
  0,     430,  70,  0, -70, -120, -250,
  150,   44,   68,  68, 72,  76,   75,
  300,   42,   72,  74, 76,  78,   74,
  400,   40,   74,  74, 74,  76,   73,
  550,   36,   64,  64, 68,  74,   72,
};

#define Coollist_row      5
#define Coollist_colume   5

s16 Inv_List_Cool[Coollist_row][Coollist_colume + 2] = //00  +2主要是为了凑数,和制热的行列一样,防止下面指针引用时错误00
{
  0,      500,  430, 350, -50, -50, -50,

  50,     45,   64,  80,  60,  60,  60,
  150,    45,   68,  74,  55,  55,  55,
  230,    42,   64,  70,  55,  55,  55,
  350,    40,   52,  56,  46,  46,  46,

};

s16 Line_List[Heatlist_row - 2][Heatlist_colume - 1]; //00制热3 6 制冷3 4

void GetINVListData(void)
{
  u8 i = 0, j = 0;

  if(OpMode == MD_HEAT)
  {
    for(i = 0; i < Heatlist_row - 1; i++)
    {
      for(j = 0; j < Heatlist_colume - 1; j++)
      {
        Inv_List_Heat[i + 1][j + 1] =  E2Data.Variables.HeatINV_List[i][j];
      }
    }
  }
  else
  {
    for(i = 0; i < Coollist_row - 1; i++)
    {
      for(j = 0; j < Coollist_colume - 1; j++)
      {
        Inv_List_Cool[i + 1][j + 1] =  E2Data.Variables.CoolINV_List[i][j];
      }
    }
  }
}


static u16 GetMaxInvRps(void)
{
  u8 i = 0, j = 0;
  s16 UsetaoTemp;
  static s16 UseTeiTemp = 0;
  static s32 Temp[2];
  static u16 ret = 0;
  static u8 FirstRun = 1;
  static u8 count = 0;
  s16 (*Inv_List)[7];
  u8 row = 0, col = 0;
  s16 testAA[20];

  UsetaoTemp = MyTao;

  ///UseTeiTemp=IU.IDs[0]._Tei; 
  UseTeiTemp = IU.IDs[0]._Tindoor; 

  if(FirstRun == 1)
  {
    FirstRun = 0;
    ret = (u16)INVComp_GetCommVal(&INVComp);
    return ret;
  }
  else
  {
    if(count < 100)
    {
      count++;
      Temp[0] += MyTao;
      //Temp[1] += IU.IDs[0]._Tei; 
      Temp[1] += IU.IDs[0]._Tindoor; 
      return ret;
    }
    else
    {
      count = 0;
      UsetaoTemp = (s16)(Temp[0] / 100);
      UseTeiTemp = (s16)(Temp[1] / 100);
      Temp[0] = Temp[1] = 0;
    }
  }
  GetINVListData();

  if (OpMode == MD_HEAT)
  {
    Inv_List = Inv_List_Heat;
    row = Heatlist_row;
    col = Heatlist_colume;
  }
  else //if (OpMode == MD_COOL)
  {
    Inv_List = Inv_List_Cool;
    row = Coollist_row;
    col = Coollist_colume;
  }

  {
    if(UsetaoTemp < Inv_List[0][col - 1])
      UsetaoTemp = Inv_List[0][col - 1];
    else if(UsetaoTemp > Inv_List[0][1])
      UsetaoTemp = Inv_List[0][1];

    if(UseTeiTemp < Inv_List[1][0])
      UseTeiTemp = Inv_List[1][0];
    else   if(UseTeiTemp > Inv_List[row - 1][0])
      UseTeiTemp = Inv_List[row - 1][0];

    //0000频率自动计算00000
    //0000边界列填充0000
    for(i = 0; i < row - 2; i++)
    {
      if((UseTeiTemp >= Inv_List[i + 1][0]) && (UseTeiTemp <= Inv_List[i + 2][0]))
      {
        for(j = 0; j < col - 1; j++)
        {
          Line_List[i][j] = (s16)((s32)10 * (Inv_List[i + 2][j + 1] - Inv_List[i + 1][j + 1]) * (UseTeiTemp - Inv_List[i + 1][0]) / (Inv_List[i + 2][0] - Inv_List[i + 1][0]) + 10 * Inv_List[i + 1][j + 1]);
        }
      }
    }

    for(i = 0; i < row - 2; i++)
    {
      if((UseTeiTemp >= Inv_List[i + 1][0]) && (UseTeiTemp <= Inv_List[i + 2][0]))
      {
        for(j = 0; j < col - 2; j++)
        {
          if((UsetaoTemp <= Inv_List[0][j + 1]) && (UsetaoTemp >= Inv_List[0][j + 2]))
          {
            ret = (u16)((float)((float)(UsetaoTemp - Inv_List[0][j + 1]) * (float)(Line_List[i][j + 1] - Line_List[i][j])) / ((float)(Inv_List[0][j + 2] - Inv_List[0][j + 1])) + Line_List[i][j]);
          }
        }
      }
    }
  }

  return ret;
}

u16 GetStartupEevPls(s16 MyTao_1)
{
  static u16 ret;
  s16 TeiTemp, MyTao_Use;
  static u16 c, X, Y;

  //TeiTemp = IU.IDs[0]._Tei / 10; 
  TeiTemp = IU.IDs[0]._Tindoor / 10; 
  
  MyTao_Use = MyTao_1 / 10;

  /*
  E2Data.Variables.HeatEEVOpenMax=80;
  E2Data.Variables.HeatEEVOpenMin=20;
  E2Data.Variables.HeatEEVPara[0]=5;
  E2Data.Variables.HeatEEVPara[1]=7;
  E2Data.Variables.HeatEEVPara[2]=11;
  E2Data.Variables.HeatEEVChangeTemp[0]=25;
  E2Data.Variables.HeatEEVChangeTemp[1]=45;
  E2Data.Variables.HeatOnlyEEVRunPara=18;
  E2Data.Variables.HeatSeevCanOpenTemp=12;

  E2Data.Variables.CoolEEVOpenMax=85;
  E2Data.Variables.CoolEEVOpenMin=45;

  E2Data.Variables.CoolEEVPara=10;
  E2Data.Variables.CoolEEVOpenTao=38;
  */

  if (OpMode == MD_HEAT)
  {
    // 00根据a的区间确定c的值  00
    if (TeiTemp <= (s16)E2Data.Variables.HeatEEVChangeTemp[0] )
    {
      c = E2Data.Variables.HeatEEVPara[0];
    }
    else if ( TeiTemp < (s16)E2Data.Variables.HeatEEVChangeTemp[1]  )
    {
      c = E2Data.Variables.HeatEEVPara[1];
    }
    else
    {
      c = E2Data.Variables.HeatEEVPara[2];
    }

    // 00计算75-a*1+b*0.6的整数部分00
    X = (u16)(75 - TeiTemp + MyTao_Use * 0.6);

    // 00根据b的值计算Y和Z  00
    if (MyTao_Use > (s16)E2Data.Variables.HeatSeevCanOpenTemp)
    {
      //00 当b > 12时 00
      Y = (u16)(c * X * (u16)E2Data.Variables.HeatOnlyEEVRunPara) / 100;
      ret = (u16)(Y * 480 / 100);
    }
    else
    {
      // 00当b <= 12时 00
      Y = (u16)(c * X) / 10;
      ret = (u16)(Y * 480 / 100);
    }

    // 00比较最大最小返回结果  000
    if (ret > (u16)(480 * (u16)E2Data.Variables.HeatEEVOpenMax / 100) )
    {
      ret = (u16)(480 * (u16)E2Data.Variables.HeatEEVOpenMax / 100);
    }
    else if (ret < (u16)(480 * (u16)E2Data.Variables.HeatEEVOpenMin / 100) )
    {
      ret = (u16)(480 * (u16)E2Data.Variables.HeatEEVOpenMin / 100);
    }
  }
  else if (OpMode == MD_COOL)
  {
    if (MyTao_Use > E2Data.Variables.CoolEEVOpenTao)
    {
      X = (u16)(35 + MyTao_Use + TeiTemp * 0.6);
      Y = (u16)((u16)E2Data.Variables.CoolEEVPara  * X ) / 10;
      ret = (u16)(Y * 480 / 100);
    }
    else
    {
      X = (u16)(100 - MyTao_Use + TeiTemp * 0.6);
      Y = (u16)((u16)E2Data.Variables.CoolEEVPara * X) / 10;
      ret = (u16)(Y * 480 / 100);
    }

    // 00比较最大最小返回结果  000
    if (ret > (u16)(480 * (u16)E2Data.Variables.CoolEEVOpenMax / 100) )
    {
      ret = (u16)(480 * (u16)E2Data.Variables.CoolEEVOpenMax / 100);
    }
    else if (ret < (u16)(480 * (u16)E2Data.Variables.CoolEEVOpenMin / 100) )
    {
      ret = (u16)(480 * (u16)E2Data.Variables.CoolEEVOpenMin / 100);
    }
  }
  else
    ret = 300;

  return ret;
}

static void INVOnOffTime_Run(void)
{
  static u16 old_comp_sts = 0;

  if(TMR_NULL == TMR_INVOnOff)
    TMR_INVOnOff = TMR_Get(TMR_1SEC, TMR_DIR_INC, TMR_STATE_RUNNING, 0);

  if(old_comp_sts != XCT_GetCurVal(&INVComp))
  {
    if(0 rps == old_comp_sts || 0 rps == XCT_GetCurVal(&INVComp))
      TMR_SetVal(TMR_INVOnOff, 0 seconds);
    old_comp_sts = XCT_GetCurVal(&INVComp);
  }

  {
    extern u32 INVOnOffTime;
    INVOnOffTime = TMR_GetVal(TMR_INVOnOff);
  }
}

static void INVTotalOnTime_Run(void)
{
  if (TMR_NULL == TMR_INVTotalOn) TMR_INVTotalOn = TMR_Get(TMR_1SEC, TMR_DIR_INC, TMR_STATE_RUNNING, 0); 
  
  if (0 == XCT_GetCurVal(&INVComp))
    TMR_Stop(TMR_INVTotalOn);
  else
    TMR_Start(TMR_INVTotalOn);
}

static void INVOilRunTime_Run(void)
{
  if (TMR_NULL == TMR_INVLessThanAHourTmr) TMR_INVLessThanAHourTmr = TMR_Get(TMR_1SEC, TMR_DIR_INC, TMR_STATE_RUNNING, 0);
  if (TMR_NULL == TME_INVMoreThanBHourTmr) TME_INVMoreThanBHourTmr = TMR_Get(TMR_1SEC, TMR_DIR_INC, TMR_STATE_RUNNING, 0);
  // GetStartupEevPls(MyTao);
  //GetMaxInvRps();

  if (INV_A_OIL_HZ > XCT_GetCurVal(&INVComp) && XCT_GetCurVal(&INVComp) > 0)
    TMR_Start(TMR_INVLessThanAHourTmr);
  else
    TMR_Stop(TMR_INVLessThanAHourTmr);

  if (INV_B_OIL_HZ <= XCT_GetCurVal(&INVComp))
  {
    TMR_Start(TME_INVMoreThanBHourTmr);
    if ((u16)E2Data.Variables.OilReturnTimeClrMin * 60 <= TMR_GetVal(TME_INVMoreThanBHourTmr))
      TMR_SetVal(TMR_INVLessThanAHourTmr, 0);
  }
  else
  {
    TMR_Stop(TME_INVMoreThanBHourTmr);
    TMR_SetVal(TME_INVMoreThanBHourTmr, 0);
  }
}

