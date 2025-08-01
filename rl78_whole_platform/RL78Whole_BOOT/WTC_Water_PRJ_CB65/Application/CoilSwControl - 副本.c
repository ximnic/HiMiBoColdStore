#include "mytypedefine.h"
#include "CoilSwControl.h"
#include "BitIO.h"
#include "EeValue1.h"
#include "LineCommDriver.h"
#include "IndoorProxy.h"
#include "OtherLoadControl.h"


u8 CoilSwState = DISABLED;
u8 Sw_OnOffState;//00 联动状态00

void CoilSwControl(void)
{
  static u16 coilSwKeepSec = 0;
    static u16 time = 0, time2 = 0;
    
    
  if(SysPreHeat.PreHeatState)
        return ;
    
    
        /*00以前的联动开关关联的热水、制热转换太乱了,不敢动,重新定义一个,专门用于限制制热到热水的转换00*/
        if (SwType.SwOnOff==0) //Closed
        {
            time++;
            if (time >= 5 * 40)
            {
                time = 5 * 40;
                Sw_OnOffState=0;
            } 
            time2=0;
        }
        else
        {
            time2++;
            if (time2 >= 5 * 40)
            {
                time2 = 5 * 40;
                Sw_OnOffState=1;
            }
            time=0;
        }
        /////////////////////////////////////////////////////////////////////
    
  if (E2Param.IndoorParamValue.FpSwEnable)
  {
    if (IU.IDs[0]._ModeCmd == MDCMD_HEAT2)
    {
      CoilSwState = DISABLED;
      coilSwKeepSec = 0;
    }
    else
    {
      if (LineCmdOnOff == 1)
      {
        if (CoilSwState == DISABLED)
        {
          if (!SwType.SwOnOff) //Closed
          {
            coilSwKeepSec++;
          
            if (coilSwKeepSec >= 5 * 40)
            {
              coilSwKeepSec = 5 * 40;
              CoilSwState = ALLOW_ON;
            }
          }
          else
          {
            coilSwKeepSec = 0;
            CoilSwState = ALLOW_OFF;
          }
        }
        else if (CoilSwState == ALLOW_ON)
        {
          if (SwType.SwOnOff)
          {
            coilSwKeepSec++;
            
            if (coilSwKeepSec >= 3 * 40)
            {
              coilSwKeepSec = 0;
              CoilSwState = ALLOW_OFF;
            }
          }
          else
            coilSwKeepSec = 0;
        }
        else if (CoilSwState == ALLOW_OFF)
        {
          if (!SwType.SwOnOff) //Closed
          {
            coilSwKeepSec++;
          
            if (coilSwKeepSec >= 5 * 40)
            {
              coilSwKeepSec = 0;
              CoilSwState = ALLOW_ON;
            }
          }
          else
            coilSwKeepSec = 0;
        }
      }
      else
      {
        CoilSwState = DISABLED;
        coilSwKeepSec = 0;
      }
    }
  }
  else
  {
    CoilSwState = DISABLED;
    coilSwKeepSec = 0;
  }
}

