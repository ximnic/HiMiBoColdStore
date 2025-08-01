#include "r_cg_macrodriver.h"
#include "mytypedefine.h"
#include "ErrorManager.h"
#include "INVCompLmtManager.h"
#include "sensors.h"
#include "executor.h"
#include "CHINVCompDriver.h"
#include "MyenumTypesDefine.h"
#include "mdMake.h"
#include "indoorproxy.h"
#include "DIO.h"
#include "FuzzyProtect.h"
#include "RunStsMK.h"
#include "OutdoorProxy.h"
#include "BitIO.h"
#include "macrodefine.h"
#include "Eevalue1.h"

#define AMP_LMT_TIMER  4*1

InvCompLmtStatus MostSeriousLmt = COMP_RPS_NORMAL;

DefineError(InvIpmVoltageLowError, "D6-0",
   ERR_Owner_System,
   ERR_Valid_Always,
   ERR_TimerClear,
   LockCount(0), LockTime(0),
   CheckPointCount(1)){5}
EndErrorDefine

CheckErrorFor(InvIpmVoltageLowError)
   if (INVComp.Error.Flag.IpmVoltageLow || INVComp.Error.Flag.IpmVoltageHigh || INVComp.Error.Flag.AcVoltageErr) 
    #if SoftTest
      return NoCheckPoint;
    #else
      return CheckPoint(1);
    #endif
   else return NoCheckPoint;
EndCheckError

DefineError(InvIpmError, "D1-0",
   ERR_Owner_System,
   ERR_Valid_Always,
   ERR_TimerClear,
   LockCount(6), LockTime(60),
   CheckPointCount(1)){5}
EndErrorDefine
   
CheckErrorFor(InvIpmError)
   if (INVComp.Error.Flag.IpmErr) 
    #if SoftTest
      return NoCheckPoint;
    #else
      return CheckPoint(1);
    #endif
   else return NoCheckPoint;
EndCheckError

DefineError(InvCompUpFailError, "DA-0",
   ERR_Owner_System,
   ERR_Valid_Always,
   ERR_TimerClear,
   LockCount(6), LockTime(60),
   CheckPointCount(1)){10}
EndErrorDefine

CheckErrorFor(InvCompUpFailError)
   if (INVComp.Error.Flag.CompUpFail || INVComp.Error.Flag.IpmxxErr || INVComp.Error.Flag.IpmLoseStepErr||INVComp.Error.Flag.PFC_Err) 
    #if SoftTest
      return NoCheckPoint;
    #else
      return CheckPoint(1);
    #endif
   else return NoCheckPoint;
EndCheckError  

DefineError(InvIpmCurrentCheckError, "D5-0",
   ERR_Owner_System,
   ERR_Valid_Always,
   ERR_TimerClear,
   LockCount(3), LockTime(60),
   CheckPointCount(1)){10}
EndErrorDefine
   
CheckErrorFor(InvIpmCurrentCheckError)
/*
    19,  //  173  制冷模式输入侧电流限频率目标值  173
    24,  //  174  制热模式输入侧电流限频率目标值  174
    25,  //  175  制冷模式输入侧电流保护目标值  175
    28,  //  176  制热模式输入侧电流保护目标值  176
    18,  //  177  制冷压缩机电流限频值  177
    18,  //  178  制热压缩机电流限频值  178
    21,  //  179  制冷压缩机电流保护值  179
    21,  //  180  制热压缩机电流保护值  180
*/

  if (INVComp.Error.Flag.IpmCurrentCheckErr || INVComp.Error.Flag.CT1_Err || INVComp.Error.Flag.IpmCurrentErr) 
    #if SoftTest
      return NoCheckPoint;
    #else
      return CheckPoint(1);
    #endif
  else if(OpMode == MD_COOL && INVComp.ACCurrent > (u16)E2Data.Variables.CoolACAmpProtectTar * 10)
    return CheckPoint(1);
  else if (OpMode == MD_HEAT && INVComp.ACCurrent > (u16)E2Data.Variables.HeatACAmpProtectTar * 10) 
    return CheckPoint(1);
  else if(OpMode == MD_COOL && INVComp.DCCurrent > (u16)E2Data.Variables.CoolInvAmpProtectTar * 10)
    return CheckPoint(1);
  else if (OpMode == MD_HEAT && INVComp.DCCurrent > (u16)E2Data.Variables.HeatInvAmpProtectTar * 10) 
    return CheckPoint(1);
  else 
    return NoCheckPoint;
EndCheckError

DefineError(InvIpmTempHighError, "D9-0",
   ERR_Owner_System,
   ERR_Valid_Always,
   ERR_TimerClear,
   LockCount(3), LockTime(60),
   CheckPointCount(1)){10}
EndErrorDefine
   
CheckErrorFor(InvIpmTempHighError)
   if (INVComp.Error.Flag.IpmTempHighErr 
  || INVComp.Tempture > (s16)E2Data.Variables.InvTemprProtectTar degree) 
    #if SoftTest
      return NoCheckPoint;
    #else
      return CheckPoint(1);
    #endif
   else return NoCheckPoint;
EndCheckError
  
DefineError(InvIpmTempAdcError, "D2-0",
   ERR_Owner_System,
   ERR_Valid_Always,
   ERR_TimerClear,
   LockCount(6), LockTime(60),
   CheckPointCount(1)){10}
EndErrorDefine
   
CheckErrorFor(InvIpmTempAdcError)
   if (INVComp.Error.Flag.IpmTempAdcErr) 
    #if SoftTest
      return NoCheckPoint;
    #else
      return CheckPoint(1);
    #endif
   else return NoCheckPoint;
EndCheckError

DefineError(InvCompOverloadError, "DC-0",
   ERR_Owner_System,
   ERR_Valid_Always,
   ERR_TimerClear,
   LockCount(3), LockTime(60),
   CheckPointCount(1)){5}
EndErrorDefine

CheckErrorFor(InvCompOverloadError)
  if (E2Param.IndoorParamValue.CompOverloadCheckEn)
  {
    if (SwType.SwCp)
      return CheckPoint(1);
    else
      return NoCheckPoint;
  }
  else 
    return NoCheckPoint;
EndCheckError

DefineError(TdHighError,"C4-0",     
     ERR_Owner_System,                
     ERR_Valid_Always,               
     ERR_CheckClear,               
     LockCount(3),LockTime(60),       
     CheckPointCount(1)){ 10 }      
EndErrorDefine

CheckErrorFor(TdHighError)
  if(MyTd > (s16)E2Data.Variables.TdProtectTar degree)
    return CheckPoint(1);
  else
  {
    if (TdHighError.pRunTime->Activated)
    {
      //if (MyTd <= 90 degree)
      if (MyTd <= 85 degree)
        return NoCheckPoint;
      else
        return CheckPoint(1);
    }
    return NoCheckPoint;
  }
EndCheckError

DefineError(TcmHighError,"41-0",      
     ERR_Owner_System,                 
     ERR_Valid_Always,              
     ERR_TimerClear,               
     LockCount(3),LockTime(60),    
     CheckPointCount(1)){ 10 }   
EndErrorDefine

CheckErrorFor(TcmHighError)
    if (OpMode == MD_COOL)
    {
      if(MyTcm > (s16)E2Data.Variables.CoolTcmProtectTar degree)return CheckPoint(1);
      else return NoCheckPoint;
    }
    else if (OpMode == MD_HEAT)
    {
      return NoCheckPoint;
    }
    else
    {
      if (XCT_GetCurVal(&INVComp) > 0)
      {
        if (MyTcm > (s16)E2Data.Variables.CoolTcmProtectTar degree)
        {
          return CheckPoint(1);
        }
        else
          return NoCheckPoint;
      }
      else
      {
        return NoCheckPoint;
      }
    }
EndCheckError

DefineError(LPSWError,"49-0",
    ERR_Owner_System,
    ERR_Valid_Always,
    ERR_CheckClear,
    LockCount(0),LockTime(0),
    CheckPointCount(1)){ 60 }
EndErrorDefine
CheckErrorFor(LPSWError)
{
  static u16 LpsRecoverCnt = 0;
  static u16 CheckStsCnt = 0;
  static u16 ActiveCnt = 0;

  if ( RUNSTS == RS_HEAT_DEFROST || RUNSTS == RS_COOL_DEFROST ) //append,Leo
  {
    return CheckPointNone;
  }

  if ( 0 == E2Data.Variables.SwLpChkEn ) 
  {
    if ( SNS_Ps.WarnFlg == 0 && MyPs_t < -40 degree )
    {
      LpsRecoverCnt = 0;
      return CheckPoint(1);
    }
    else
    {
      if (LPSWError.pRunTime->Activated)
      {
        LpsRecoverCnt++;
        if (LpsRecoverCnt >= (u16)300 * 5)
        {
          return CheckPointNone;
        }
        else
          return CheckPoint(1);
      }
      else
      {
        LpsRecoverCnt = 0;
        return CheckPointNone;
      }
    }
    //return CheckPointNone;
  }
  
  if (XCT_GetCurVal(&INVComp))
  {
    if (CheckStsCnt > 0)
      CheckStsCnt--;
  }
  else
    CheckStsCnt = 5*60*5;
  
  if (SwType.SwLp == 1)
  {
    LpsRecoverCnt = 0;
    
    if (RunSts.Val == RS_HEAT_DEFROST || RunSts.Val == RS_OILRETURN || RunSts.Val == RS_STARTUP)
    {
      CheckStsCnt = 5*60*5;
      LPSWError.pRunTime->HoldTime = 0;
      return CheckPointNone;
    }
    else
    {     
      if (XCT_GetCurVal(&INVComp))
      {
        if (MyTao < (s16)-10 degree)
        {
          if (CheckStsCnt < 5)
            CheckStsCnt = 5;
        }
        
        if (CheckStsCnt > 0)
        {
          ActiveCnt = 0;
          return CheckPointNone;
        }
        else
        {
          ActiveCnt++;
          if (ActiveCnt >= 2*60*5) //2分钟 
          {
            ActiveCnt = 2*60*5;
            return CheckPoint(1);
          }
          else
            return CheckPointNone;
        }
      }
      else
      {
        ActiveCnt = 0;
        CheckStsCnt = 0;
        return CheckPoint(1);
      }
    }
  }
  else
  {
    if (LPSWError.pRunTime->Activated)
    {
      LpsRecoverCnt++;
      if (LpsRecoverCnt >= 20 * 5)
      {
        CheckStsCnt = 0;
        ActiveCnt = 0;
        return CheckPointNone;
      }
      else
        return CheckPoint(1);
    }
    else
    {
      ActiveCnt = 0;
      LpsRecoverCnt = 0;
      return CheckPointNone;
    }
  }
}
EndCheckError

DefineError(HPSWError,"46-0",
    ERR_Owner_System,
    ERR_Valid_Always,
    ERR_TimerClear,
    LockCount(0),LockTime(0),
    CheckPointCount(1)){ 3 }
EndErrorDefine
CheckErrorFor(HPSWError)
{ 
  static u16 HpsRecoverCnt = 0;

  if ( RUNSTS == RS_HEAT_DEFROST || RUNSTS == RS_COOL_DEFROST ) //append,Leo
  {
    return CheckPointNone;
  }

  if ( 0 == E2Data.Variables.SwHpChkEn ) 
  {
    if ( SNS_Pd.WarnFlg == 0 && MyPd_t > 63 degree )
    {
      HpsRecoverCnt = 0;
      return CheckPoint(1);
    }
    else
    {
      if (HPSWError.pRunTime->Activated)
      {
        HpsRecoverCnt++;
        if (HpsRecoverCnt >= (u16)300 * 5)
          return CheckPointNone;
        else
          return CheckPoint(1);
      }
      else
      {
        HpsRecoverCnt = 0;
        return CheckPointNone;
      }
    }
    //return CheckPointNone;
  }

  /*******************************/
  if (SwType.SwHp == 1)
  {
    HpsRecoverCnt = 0;
    return CheckPoint(1);
  }
  else
  {
    if (HPSWError.pRunTime->Activated)
    {
      HpsRecoverCnt++;
      if (HpsRecoverCnt >= 20 * 5)
        return CheckPointNone;
      else
        return CheckPoint(1);
    }
    else
    {
      HpsRecoverCnt = 0;
      return CheckPointNone;
    }
  }
}
EndCheckError

DefineError(NW_CommErr, "52-0",
   ERR_Owner_System,
   ERR_Valid_Always,
   ERR_TimerClear,
   LockCount(0), LockTime(0),
   CheckPointCount(1)){10}
EndErrorDefine

CheckErrorFor(NW_CommErr)
   if (IU.IDs[0]._ComCnt == 0) 
      return CheckPoint(1);
   else return NoCheckPoint;
EndCheckError


