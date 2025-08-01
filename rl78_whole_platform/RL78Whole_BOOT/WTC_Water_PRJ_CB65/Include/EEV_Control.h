#ifndef EEV_CONTROL_INCLUDE_H
#define EEV_CONTROL_INCLUDE_H

#include "mytypedefine.h"

void LEV_CONTROL_SL(void);
void ResetEEVToOffStep(void);

extern s16 CoolShsTarget;
extern s16 CoolShsKd;
extern s16 ProtectTarget;
extern u8  EevReason;

#endif

