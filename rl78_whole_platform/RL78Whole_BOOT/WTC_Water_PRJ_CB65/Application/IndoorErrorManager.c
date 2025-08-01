#include "r_cg_macrodriver.h"
#include "mytypedefine.h"
#include "IndoorErrorManager.h"
#include "ChInvCompDriver.h"
#include "MDMake.h"
#include "EeValue1.h"
#include "BitIO.h"
#include "Sensors.h"
#include "IndoorProxy.h"
#include "OutdoorProxy.h"

enum
{
  NORMAL,
  ERR,  
};

IdrFault_t IdrFault = 
{0,0,0,0,0,0,0,0,0,0,0,0};

WarningFlg_t WarningFlg = {0};

u8 GetIdrFault(u8 idrAddr)
{
  if (IdrFault.fault_Tem)
    return 0xF3;
  else if (IdrFault.fault_Ttank)
    return 0xF1;
  else if (IdrFault.fault_E2Rom)
    return 0xEE;
  else if (IdrFault.fault_CoolDiffHigh || IdrFault.fault_HeatDiffHigh)
    return 0xFA;
  else if (IdrFault.fault_LowPs)
    return 0xF9;
  else if (IdrFault.fault_ComErr)
    return 0xE6;
  else if (IdrFault.fault_Flow)
    return 0xF5;
#if 0 
  else if (IdrFault.fault_Twi)
    return 0xf2;
#endif
  else if (IdrFault.fault_Tindoor)
    return 0xF2;
  
#if 0
  else if (IdrFault.fault_Two)
    return 0xf4;
#endif
  else if ( IdrFault.fault_TidrFanout ) 
    return 0xF4;

  //else if (IdrFault.fault_Defrost) 
  else if (IdrFault.fault_TidrLow)   
    return 0xF6;
  //else if (IdrFault.fault_TwoHigh) 
  else if (IdrFault.fault_TidrEmHigh)  
    return 0xF7;
  else if (IdrFault.fault_LinComErr)
    return 0;
  else
    return 0;
}

//void CheckCoolTwoLow(void) 
void CheckCoolTindoorLow(void) 
{
  //static u8 TwoLowState = 0; 
  //static u16 TeoLowKeepSec;  
  //static s16 FormalTei;      
  
  static u8 TidrLowState = 0; 
  static u16 TidrLowKeepSec; 
  static s16 LastTidr;        

  //if (TwoLowState == 0) //Normal 
  if (TidrLowState == 0) //Normal 
  {
    if (OpMode == MD_COOL && XCT_GetCurVal(&INVComp))
    {
      //if (IU.IDs[0]._Teo <= 5 degree) 
      if ( MyTindoor < 0 degree )  
      {
        //TeoLowKeepSec++; 
        TidrLowKeepSec++;  
      }
      else
        //TeoLowKeepSec = 0;
        TidrLowKeepSec = 0;    
    }
    else
    {
      //TeoLowKeepSec = 0;
      TidrLowKeepSec = 0; 
    }
    
    //if (TeoLowKeepSec >= 10 * 40)  
    if ( TidrLowKeepSec >= 10 * 40 ) 
    {
      //TeoLowKeepSec = 0; 
      TidrLowKeepSec = 0; 
      
      //TwoLowState = 1;
      TidrLowState = 1; 
      
      //IdrFault.fault_Defrost = 1;  
      IdrFault.fault_TidrLow = 1;  
  
#if 0
      /* 
      if (!IdrFault.fault_Twi)
        FormalTei = IU.IDs[0]._Tei;
      */
      if (0)
        ;
      else
        //FormalTei = 0; 
        LastTidr = 0; 
#endif
    }
  }
  else
  {
    //if (IU.IDs[0]._Teo >= 7 degree) 
    if ( MyTindoor >= 3 degree )      
      //TeoLowKeepSec++; 
      TidrLowKeepSec++; 
    else
      //TeoLowKeepSec = 0; 
      TidrLowKeepSec = 0;  

#if 0 
    if ( // TeoLowKeepSec >= 10 * 40  
         /* && (IU.IDs[0]._Tei >= (FormalTei + 2 degree) || IU.IDs[0]._Tei >= 14 degree)) */ 
        && (IU.IDs[0]._Tindoor >= (FormalTei + 2 degree) || IU.IDs[0]._Tindoor >= 14 degree)) 
    {
      TeoLowKeepSec = 0;
      TwoLowState = 0;
      //IdrFault.fault_Defrost = 0;
      IdrFault.fault_TidrLow = 0; 
    }
#endif
    if ( TidrLowKeepSec >= 10*40 ) 
    {
      TidrLowKeepSec = 0;
      TidrLowState = 0;
      IdrFault.fault_TidrLow = 0;
    }
    else if (IU.IDs[0]._TurnOnCmd && IU.IDs[0]._OpMode == MD_HEAT)
    {
      //TeoLowKeepSec = 0; 
      //TwoLowState = 0; 
      //IdrFault.fault_Defrost = 0; 
      
      TidrLowKeepSec = 0;
      TidrLowState = 0;
      IdrFault.fault_TidrLow = 0;
    }
  }
}


//void CheckTwoHigh(void) 
void CheckTidrEmHigh(void) 
{
  //static u8 TwoState = 0;    
  //static u16 TeoHighKeepSec; 
  //static s16 FormalTei;      

  static u8 TidrEmState = 0;    
  static u16 TidrEmHighKeepSec = 0; 

  if ( !E2Data.Variables.UseSensorTidrEm )
  {
    IdrFault.fault_TidrEmHigh = 0;
    return;
  }
    
  //if (TwoState == 0) //Normal 
  if (TidrEmState == 0) //Normal,
  {
    if ( OpMode == MD_HEAT && XCT_GetCurVal(&INVComp) > 0 )
    {
      //if (IU.IDs[0]._Teo >= (u16)E2Data.Variables.TeoHighTemp degree) 
      if ( MyTidrEm >= (s16)E2Data.Variables.TidrEmHighTempr degree)
        //TeoHighKeepSec++; 
        TidrEmHighKeepSec++;  
      else
        //TeoHighKeepSec = 0; 
        TidrEmHighKeepSec = 0; 
    }
    else
    {
      //TeoHighKeepSec = 0; 
      TidrEmHighKeepSec = 0;
    }
    
    //if (TeoHighKeepSec >= 10 * 40)  
    if (TidrEmHighKeepSec >= 10 * 40) 
    {
      //TeoHighKeepSec = 0;  
      TidrEmHighKeepSec = 0; 
      
      //TwoState = 1; 
      TidrEmState = 1;
      
      //IdrFault.fault_TwoHigh = 1; 
      IdrFault.fault_TidrEmHigh = 1; 

#if 0 
      //if (!IdrFault.fault_Twi)
      //  FormalTei = IU.IDs[0]._Tei;  
      if (0)
       ;
      else
        FormalTei = 0;
#endif

    }
  }
  else
  {
    //if (IU.IDs[0]._Teo <= 55 degree)
    if ( MyTidrEm <= (s16)55 degree ) 
      //TeoHighKeepSec++; 
      TidrEmHighKeepSec++;  
    else
      //TeoHighKeepSec = 0; 
      TidrEmHighKeepSec = 0; 

#if 0 
    if (   TeoHighKeepSec >= 10 * 40
      /* && (IU.IDs[0]._Tei <= (FormalTei - 2 degree) */
       && (IU.IDs[0]._Tindoor <= (FormalTei - 2 degree) 
         /* || IU.IDs[0]._Tei <= 46 degree)) */ 
         || IU.IDs[0]._Tindoor <= 46 degree)) 
    {
      TeoHighKeepSec = 0;
      TwoState = 0;
      IdrFault.fault_TwoHigh = 0;
    }
#endif
    if ( TidrEmHighKeepSec >= 10 * 40 ) 
    {
      TidrEmHighKeepSec = 0;
      TidrEmState = 0;
      IdrFault.fault_TidrEmHigh = 0;
    }
    // If The Mode Turn to COOL, then clear the fault.
    else if (   IU.IDs[0]._TurnOnCmd 
             && IU.IDs[0]._OpMode == MD_COOL )
    {
      //TeoHighKeepSec = 0; 
      TidrEmHighKeepSec = 0;
      
      //TwoState = 0; 
      TidrEmState = 0;  
      
      //IdrFault.fault_TwoHigh = 0;
      IdrFault.fault_TidrEmHigh = 0;   
    }
  }
}

void CheckCoolTeioDiffHigh(void)
{
  static u16 diffKeepSec;
  static u32 lockSec = 0;
  static u8 lockCnt = 0;
  static u8 LockFlg = 0;
  
  if (!IdrFault.fault_CoolDiffHigh)
  {
    if (OpMode == MD_COOL && XCT_GetCurVal(&INVComp) > 0)
    {
      /* if (IU.IDs[0]._Tei - IU.IDs[0]._Teo >= */ 
      if (IU.IDs[0]._Tindoor - IU.IDs[0]._Teo >=  
        (s16)((s16)E2Param.IndoorParamValue.CoolTwoi_DiffHigh degree))
      {
        diffKeepSec++;
      }
      else
        diffKeepSec = 0;
        
      if (diffKeepSec > 180 * 40 && IU.IDs[0]._Teo <= 7 degree)
      {
        IdrFault.fault_CoolDiffHigh = 1;
        lockCnt++;
        diffKeepSec = 0;
      }
    }
    else
    {
      diffKeepSec = 0;
    }
  }
  else
  {
    //if (IU.IDs[0]._Tei - IU.IDs[0]._Teo <= 10 degree) 
    if (IU.IDs[0]._Tindoor - IU.IDs[0]._Teo <= 10 degree)
    {
      diffKeepSec++;
      if (diffKeepSec >= 60 * 40)
        diffKeepSec = 60 * 40;
    }
    else
      diffKeepSec = 0;
    
    if (!LockFlg && diffKeepSec >= 60 * 40)
    {
      diffKeepSec = 0;
      IdrFault.fault_CoolDiffHigh = 0;
    }
  }
  
  if (lockCnt > 0)
    lockSec++;
  else
    lockSec = 0;
    
  if (lockCnt >= 3 && lockSec <= 144000UL)
  {
    LockFlg = 1;
    IdrFault.fault_CoolDiffHigh = 1;
  }
  else if (lockSec > 144000UL && lockCnt < 3)
  {
    lockSec = 0;
    lockCnt = 0;
  }
}


void CheckHeatTeioDiffHigh(void)
{
  static u16 diffKeepSec;
  static u32 lockSec = 0;
  static u16 lockCnt = 0;
  static u8 LockFlg = 0;
  
  if (!IdrFault.fault_HeatDiffHigh)
  {
    if (   OpMode == MD_HEAT && XCT_GetCurVal(&INVComp) > 0)
    {
      //if (IU.IDs[0]._Teo - IU.IDs[0]._Tei >= (s16)E2Param.IndoorParamValue.HeatTwoi_DiffHigh degree) 
      if (IU.IDs[0]._Teo - IU.IDs[0]._Tindoor >= (s16)E2Param.IndoorParamValue.HeatTwoi_DiffHigh degree)
      {
        diffKeepSec++;
      }
      else
        diffKeepSec = 0;
        
      if (diffKeepSec > 180 * 40 && IU.IDs[0]._Teo >= 47 degree)
      {
        IdrFault.fault_HeatDiffHigh = 1;
        lockCnt++;
        diffKeepSec = 0;
      }
    }
    else
    {
      diffKeepSec = 0;
    }
  }
  else
  {
    //if (IU.IDs[0]._Teo - IU.IDs[0]._Tei <= 10 degree) 
    if (IU.IDs[0]._Teo - IU.IDs[0]._Tindoor <= 10 degree) 
    {
      diffKeepSec++;
      if (diffKeepSec >= 60 * 40)
        diffKeepSec = 60 * 40;
    }
    else
    {
      diffKeepSec = 0;
    }
    
    if (!LockFlg && diffKeepSec >= 60 * 40)
    {
      diffKeepSec = 0;
      IdrFault.fault_HeatDiffHigh = 0;
    }
  }
  
  if (lockCnt > 0)
    lockSec++;
  else
    lockSec = 0;
    
  if (lockCnt >= 3 && lockSec <= 144000UL)
  {
    LockFlg = 1;
    IdrFault.fault_HeatDiffHigh = 1;
  }
  else if (lockSec > 144000UL && lockCnt < 3)
  {
    lockSec = 0;
    lockCnt = 0;
  }
}

//长时间不关库门 0
void CheckStoreDoor(void)
{
  //static u16 DoorOpenTime = 0;
  //static u16 DoorCloseTime = 0;
  static u16 KeepTimeCnt = 0;
  static u8 StoreDoorState = 0;

  //StoreDoorState = SwType.StoreDoorState;

  if ( !E2Data.Variables.StoreDoorChkEn )
  {
    WarningFlg.StoreDoorWarn = 0;
    return;
  }
  
  if ( StoreDoorState == 0 )
  {
    if ( SwType.StoreDoorState ) //断开,门开 0
    {
      KeepTimeCnt++;
      if ( KeepTimeCnt > (u16)5*60*40 )
      {
        KeepTimeCnt = 0;
        StoreDoorState = 1;
      }
    }
    else
    {
      KeepTimeCnt = 0;
    }
  }
  else
  {
    if ( SwType.StoreDoorState == 0  ) //闭合,门关 0
    {
      KeepTimeCnt++;
      if ( KeepTimeCnt > (u16)5*40 )
      {
        KeepTimeCnt = 0;
        StoreDoorState = 0;
      }
    }
    else
    {
      KeepTimeCnt = 0;
    }
  }

  WarningFlg.StoreDoorWarn = (StoreDoorState)?1:0;
}




u8 GetWarningCode(void)
{
  u8 retCode = 0;

  if ( WarningFlg.StoreDoorWarn )
  {
    return 0xBE;
  }
  else if ( WarningFlg.TidrTmprSetWarn )
  {
    return 0xBF;
  }
  else if ( SNS_Tindoor.WarnFlg )
  {
    return 0xF2;
  }
  else if ( SNS_Tao.WarnFlg )
  {
    return 0xA1;
  }
  else if ( SNS_Pd.WarnFlg && E2Data.Variables.UsePressureHigh )
  {
    return 0xAB;
  }
  else if ( SNS_Ps.WarnFlg && E2Data.Variables.UsePressureLow )
  {
    return 0xAC;
  }
  else if ( SNS_Td.WarnFlg )
  {
    return 0xA4;
  }
  else if ( SNS_Ts.WarnFlg ) 
  {
    return 0xA7;
  }
  else if ( SNS_Tcm.WarnFlg )
  {
    return 0xA8;
  }
  
  return 0;
}



