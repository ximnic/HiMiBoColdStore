#include "r_cg_macrodriver.h"
#include "mytypedefine.h"
#include "JudgeTerminalType.h"
#include "indoorErrorManager.h"
#include "OutdoorProxy.h"
#include "IndoorProxy.h"
#include "Sensors.h"

void JudgeTerminalType(void)
{
  static u16 Time = 0;
  
  if (OutdoorAttribute.WaterModulerType == NOTSURE)
  { 
/* 
    if (!SNS_Tin.FailureFlg 
      && !SNS_Tout.FailureFlg 
      && !SNS_Tliq.FailureFlg 
      && IU.IDs[0]._IUTerminal == 0)
*/  
    if (!SNS_Tindoor.FailureFlg 
      && !SNS_TidrEm.FailureFlg 
      //&& !SNS_Tliq.FailureFlg 
      && IU.IDs[0]._IUTerminal == 0)  
    {
      Time++;
      if (Time >= 15 * 40)  
      {
        Time = 0;
        OutdoorAttribute.WaterModulerType = ENTIRETY;   /* 判断是整体的 */
      }
    }
    else if (IU.IDs[0]._IUTerminal == 45)  /* 一旦发现机型变成45,则判断为是分体 */
    {
      OutdoorAttribute.WaterModulerType = SEPARATE;
    }
  }
}




