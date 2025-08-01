/*
file: RS_CoolDefrost.h
*/
#ifndef __RS_COOL_DEFROST_H__
#define __RS_COOL_DEFROST_H__

extern u8 CoolDefrostManual;
extern TTMR *CoolDefForce_TMR;

void RS_CoolDefrostRun(void);
u8 CoolDefrostCheck(void);
void SetDrainWaterHeat(u8 state);
void CoolDefForceTimer_Run(void);

#endif

