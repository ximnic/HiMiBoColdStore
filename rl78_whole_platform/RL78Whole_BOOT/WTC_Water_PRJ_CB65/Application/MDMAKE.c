/******************** (C) COPYRIGHT ********************************************
* File Name          : MdMake.h
* Author             : Kevin.Xu
* Version            : V1.0.0
* Date               : 2014-06-24
* Description        : 
********************************************************************************/
#include "r_cg_macrodriver.h"
#include "MDMake.h"
#include "mytypedefine.h"
#include "IndoorProxy.h"
#include "MacroDefine.h"
#include "runStsMk.h"
#include "BitIO.h"
#include "Sensors.h"
#include "EeValue1.h"
#include "mdmake.h"

ModeType OpMode = MD_IDLE;

void ModeMkRun(void)
{ 
  u8 coolCnt = 0, heatCnt = 0;
  static u16 CoolModeCnt = 0;
  static u16 HeatModeCnt = 0;
  
  if (RunSts.Val == RS_OILRETURN || RunSts.Val == RS_STARTUP || RunSts.Val == RS_PUMPDOWN)
    return;
    
  if (IU.IDs[0]._DVMode == MD_IDLE)
  {
    OpMode = MD_IDLE;
  }
  else if (IU.IDs[0]._DVMode == MD_HEAT)
  {
    if (OpMode == MD_COOL)
    {
      OpMode = MD_IDLE;
    }
    
    if (OpMode == MD_IDLE && RunStsIs(RS_THERMOFF))
    {
      CoolModeCnt = 0;
      HeatModeCnt++;
      if (HeatModeCnt >= 10 * 40)
      {
        HeatModeCnt = 10 * 40;
        OpMode = MD_HEAT;
      }
    }
  }
  else if (IU.IDs[0]._DVMode == MD_COOL)
  {
    if (OpMode == MD_HEAT)
    {
      OpMode = MD_IDLE;
    }
    
    if (OpMode == MD_IDLE && RunStsIs(RS_THERMOFF))
    {
      HeatModeCnt = 0;
      CoolModeCnt++;
      if (CoolModeCnt >= 10 * 40)
      {
        CoolModeCnt = 10 * 40;
        OpMode = MD_COOL;
      }
    }
  }
  else
  {
    CoolModeCnt = 0;
    HeatModeCnt = 0;
    OpMode = MD_IDLE;
  }
}

