#include "r_cg_macrodriver.h"
#include "Mytypedefine.h"
#include "myEnumTypesDefine.h"
#include "SysTimer.h"
#include "IndoorErrorManager.h"
#include "IndoorProxy.h"
#include "Sensors.h"
#include "ChInvCompDriver.h"
#include "mdmake.h"
#include "SysTimer.h"
#include "EeValue1.h"

static TTMR *TidrExpChkInvTotal_TMR = TMR_NULL;
static TTMR *TidrExpChkHold_TMR = TMR_NULL;

u8 TindoorExpChk(void)
{
  static u8 CoolTurnOnOnceFlg = 0;
  static u8 InvOnTotalOnceFlg = 0; 
  s16 s16TmprSetTrg = 0;

  if ( TidrExpChkInvTotal_TMR == TMR_NULL ) 
    TidrExpChkInvTotal_TMR = TMR_Get(TMR_1SEC, TMR_DIR_INC, TMR_STATE_RUNNING, 0);
  
  if ( TidrExpChkHold_TMR == TMR_NULL ) 
    TidrExpChkHold_TMR = TMR_Get(TMR_1SEC, TMR_DIR_INC, TMR_STATE_RUNNING, 0);

  if ( TidrExpChkInvTotal_TMR == TMR_NULL 
       || TidrExpChkHold_TMR == TMR_NULL ) 
     return 2;

  if ( E2Data.Variables.TindoorExpChkEn == 0 ) 
  {
    WarningFlg.TidrTmprSetWarn = 0;
    TMR_Stop(TidrExpChkHold_TMR);
    TMR_SetVal(TidrExpChkHold_TMR,0);
    TMR_Stop(TidrExpChkInvTotal_TMR);
    TMR_SetVal(TidrExpChkInvTotal_TMR,0);
    return 0;
  }

  s16TmprSetTrg = IU.IDs[0]._TaiCmd;
  s16TmprSetTrg += E2Data.Variables.TindoorExpDiff degree;

  if ( XCT_GetCurVal(&INVComp) || InvOnTotalOnceFlg )
  {
    TMR_Start(TidrExpChkInvTotal_TMR);
  }
  else
  {
    TMR_Stop(TidrExpChkInvTotal_TMR);
  }

  //开机情况下,持续的,库温 > (设定温度+差值) 0
  if ( MyTindoor > s16TmprSetTrg && LineCmdOnOff == 1 )
  {
    TMR_Start(TidrExpChkHold_TMR);
  }
  else
  {
    TMR_Stop(TidrExpChkHold_TMR);
    TMR_SetVal(TidrExpChkHold_TMR,0);
  }
  
  if ( InvOnTotalOnceFlg == 0 ) 
  {
    if ( TMR_GetVal(TidrExpChkInvTotal_TMR) > (u32)6*3600 )
    {
      InvOnTotalOnceFlg = 1;
      TMR_SetVal(TidrExpChkHold_TMR,0);
      TMR_SetVal(TidrExpChkInvTotal_TMR,0);
    }
  }
  else
  {
    if ( TMR_GetVal(TidrExpChkInvTotal_TMR) > (u32)E2Data.Variables.TindoorExpChkTotalTime*3600 )
    {
      if ( TMR_GetVal(TidrExpChkHold_TMR) > (u32)E2Data.Variables.TindoorExpHoldTime*3600 )
      {
        WarningFlg.TidrTmprSetWarn = 1; 
        TMR_SetVal(TidrExpChkHold_TMR,0);
      }
      TMR_SetVal(TidrExpChkInvTotal_TMR,0);
      //TMR_SetVal(TidrExpChkHold_TMR,0);
    }
  }

  if ( MyTindoor < s16TmprSetTrg ) //小于判定温度,就复位警告 0
  {
    WarningFlg.TidrTmprSetWarn = 0;
  } 
  
  return 0;
}


