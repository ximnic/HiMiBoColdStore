#ifndef __RUNSTSMK_H
#define __RUNSTSMK_H

#ifndef RUNSTSMK_GLOBAL
#define RUNSTSMK_EXT extern
#else
#define RUNSTSMK_EXT
#endif

#include "mytypedefine.h"
#include "SysTimer.h"
#include "EeValue1.h"

#define SOFT_STARTUP_RPS ((u16)E2Data.Variables.invSoftRps rps)  //默认为40

typedef struct
{
  RsValType Val;     //运转过程值--Enum 
  u8 Step;           //查询运转过程中的步骤 0
  TTMR *TMR;         //运转过程中的定时器 0
  TTMR *TMR2;        //运转过程中的定时器2 
} RunStatusType;

/* Public Vars ------------------------------------------------------------*/
RUNSTSMK_EXT RunStatusType RunSts;

#define RUNSTS (RunSts.Val)      //与老版本兼容 0

//使用以下四个宏定义访问RunSts,防止误写引起的RunSts被篡改 0
#define RunStsIs(sts)    (sts == RUNSTS)
#define RunStsIsNot(sts) (sts != RUNSTS)
#define SetRunSts(sts)   (RUNSTS = sts)
#define GetRunSts()      (RUNSTS)

#define RSSTEP_EXIT_READY (0xff)

#define SetINVSpeedCmd(xx_rps) XCT_SetAutoVal(&INVComp, xx_rps)

RUNSTSMK_EXT u16 OR_Real;

extern TTMR* TMR_INVTotalOn;
extern TTMR* TMR_INVOnOff;
extern TTMR* TMR_INVLessThanAHourTmr;

void RunSts_Init(void);
void RunSts_Run(void);
u16 GetStartupEevPls(s16 MyTao_1);

#endif

