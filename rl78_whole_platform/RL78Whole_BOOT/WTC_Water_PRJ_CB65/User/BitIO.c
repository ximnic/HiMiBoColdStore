#include "r_cg_macrodriver.h"
#include "BitIO.h"
#include "EeValue1.h"
#include "ChINVCompDriver.h"
#include "PortDefine.h"
#include "OutdoorProxy.h"

s16 Getsimulated_In(u8 IONum);

/****************************************
 *                                      *
 *             压力开关端口                   *
 *                                      *
 ****************************************/

typedef struct
{
  u8 highCnt : 4;
  u8 lowCnt : 4;
} Cnt_Type;

SW_Type SwType;
Cnt_Type CntType;

/*
SW1-1: P13.7
SW1-2: P12.3
SW1-3: P12.4
SW1-4: P4.1

SW2-1: P12.2
SW2-2: P12.1
SW2-3: P6.3
SW2-4: P1.5
*/
void RefreshBswIO(void)
{
  u8 i = 0;

  CntType.highCnt = 0;
  CntType.lowCnt = 0;
  for (i = 0; i < 10; i++)
  {
    if ( BSW_TRP ) CntType.highCnt++;  //SW1-1: P13.7
    else CntType.lowCnt++;
  }
  if (CntType.highCnt > CntType.lowCnt) SwType.BswIsTrp = 0; //OFF
  else SwType.BswIsTrp = 1; //ON

  CntType.highCnt = 0;
  CntType.lowCnt = 0;
  for (i = 0; i < 10; i++)
  {
    if (BSW_HP1) CntType.highCnt++; //SW2-2: P12.1
    else CntType.lowCnt++;
  }
  if (CntType.highCnt > CntType.lowCnt) SwType.BswIsAcDblFan = 0; //OFF
  else SwType.BswIsAcDblFan = 1; //ON

  CntType.highCnt = 0;
  CntType.lowCnt = 0;
  for (i = 0; i < 10; i++)
  {
    if (BSW_HP2) CntType.highCnt++; //SW2-3: P6.3
    else CntType.lowCnt++;
  }
  if (CntType.highCnt > CntType.lowCnt) SwType.BswHP2 = 0; //OFF
  else SwType.BswHP2 = 1; //ON

  CntType.highCnt = 0;
  CntType.lowCnt = 0;
  for (i = 0; i < 10; i++)
  {
    if (BSW_HP3) CntType.highCnt++; //SW2-4: P1.5
    else CntType.lowCnt++;
  }
  if (CntType.highCnt > CntType.lowCnt) SwType.BswHP3 = 0; //OFF
  else SwType.BswHP3 = 1; //ON

  CntType.highCnt = 0;
  CntType.lowCnt = 0;
  for (i = 0; i < 10; i++)
  {
    if (BSW_FAN) CntType.highCnt++;   //SW2-1: P12.2
    else CntType.lowCnt++;
  }
  /*
  SW2-1:拨OFF->DCFAN; 拨ON->ACFAN
  */
  if (CntType.highCnt > CntType.lowCnt) SwType.BswFanType = 0; //OFF ,SW2-1,
  else SwType.BswFanType = 1; //ON

  CntType.highCnt = 0;
  CntType.lowCnt = 0;
  for (i = 0; i < 10; i++)
  {
    if (BSW_WV4TYPE) CntType.highCnt++; //SW1-2: P12.3
    else CntType.lowCnt++;
  }
  if (CntType.highCnt > CntType.lowCnt) SwType.BswWv4Type = 0; //OFF
  else SwType.BswWv4Type = 1; //ON, WV4_ON_HEAT

  CntType.highCnt = 0;
  CntType.lowCnt = 0;
  for (i = 0; i < 10; i++)
  {
    if (BSW_REF) CntType.highCnt++; //SW1-3: P12.4
    else CntType.lowCnt++;
  }
  if (CntType.highCnt > CntType.lowCnt) SwType.BswRefrigerantType = 0; //OFF
  else SwType.BswRefrigerantType = 1; //ON

  CntType.highCnt = 0;
  CntType.lowCnt = 0;
  for (i = 0; i < 10; i++)
  {
    if (BSW_WATEREN) CntType.highCnt++; //SW1-4: P4.1
    else CntType.lowCnt++;
  }
  if (CntType.highCnt > CntType.lowCnt) SwType.BswWaterEn = 0; //OFF
  else SwType.BswWaterEn = 1; //ON

  SwType.BswWaterEn = 0;
}

#define U16_BIT(x)      ((uint16_t)((uint16_t)0x0100U<<(x)))

void RefreshSWIO(void)
{
  u8 i = 0;
  u16 *BitData = (u16*)&SwType;
  
  CntType.highCnt = 0;
  CntType.lowCnt = 0;
  for (i = 0; i < 10; i++)
  {
    if (SW_LP) CntType.highCnt++;
    else CntType.lowCnt++;
  }
  if (CntType.highCnt > CntType.lowCnt) SwType.SwLp = 0; //OFF
  else SwType.SwLp = 1; //ON

  CntType.highCnt = 0;
  CntType.lowCnt = 0;

  for (i = 0; i < 10; i++)
  {
    if (SW_HP) CntType.highCnt++;
    else CntType.lowCnt++;
  }
  if (CntType.highCnt > CntType.lowCnt) SwType.SwHp = 0; //OFF
  else SwType.SwHp = 1; //ON

  CntType.highCnt = 0;
  CntType.lowCnt = 0;
  for (i = 0; i < 10; i++)
  {
    if (SW_CP) CntType.highCnt++;
    else CntType.lowCnt++;
  }
  if (CntType.highCnt > CntType.lowCnt) SwType.SwCp = 0; //OFF
  else SwType.SwCp = 1; //ON

  CntType.highCnt = 0;
  CntType.lowCnt = 0;

  for (i = 0; i < 10; i++)
  {
    if (SW_FLOW) 
      CntType.highCnt++;
    else 
      CntType.lowCnt++;
  }

/* 
  if (CntType.highCnt > CntType.lowCnt) SwType.SwFlow = 0; //OFF
  else SwType.SwFlow = 1; //ON
*/
  if (CntType.highCnt > CntType.lowCnt)  //短接是高电位,0
    SwType.StoreDoorState = 0; //OFF
  else 
    SwType.StoreDoorState = 1; //ON

  CntType.highCnt = 0;
  CntType.lowCnt = 0;
  for (i = 0; i < 10; i++)
  {
    if (SW_ONOFF) CntType.highCnt++;
    else CntType.lowCnt++;
  }
  if (CntType.highCnt > CntType.lowCnt) SwType.SwOnOff = 0; //OFF
  else SwType.SwOnOff = 1; //ON

  for(i = 0; i < 6; i++)
  {
    if(Getsimulated_In(i) == 0)
    {
      *BitData &= ~(U16_BIT(i));
    }
    else if(Getsimulated_In(i) == 1)
    {
      *BitData |= U16_BIT(i);
    }
  }

  /*
  CntType.highCnt = 0;
  CntType.lowCnt = 0;
  for (i = 0; i < 10; i++)
  {
  if (SW_PCBTEST) CntType.highCnt++;
  else CntType.lowCnt++;
  }
  if (CntType.highCnt > CntType.lowCnt) SwType.SwTest = 1; //OFF
  else SwType.SwTest = 0; //ON

  SwType.SwTest = 0;
  */
}


