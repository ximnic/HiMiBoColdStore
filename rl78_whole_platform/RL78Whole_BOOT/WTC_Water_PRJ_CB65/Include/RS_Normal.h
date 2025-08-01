#ifndef RS_NORMAL_H
#define RS_NORMAL_H

#include "mytypedefine.h"

extern u16 NewEnergyRps; 
extern void RS_NormalRun(void);
extern u8 CapacityRatio;
extern u8 DefrostRatio;
extern u32 DefrostTimer;
extern u8 ColdStart;

extern u16 JudgeIsModeNormal(void);
extern void FirstPowerColdStateCheck(void);
extern void NormalColdStateCheck(void);
extern u8 GetLimitedState(void);

#endif

