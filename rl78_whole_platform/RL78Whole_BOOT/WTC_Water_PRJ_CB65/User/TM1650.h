#ifndef TM1650_H
#define TM1650_H

#include "mytypedefine.h"

extern void TM1650Disp2Num(u8 snum);
extern void TM1650Init(u8 light,u8 segMod, u8 DispMod, u8 Onoff);
extern void DispProcess(void);

#endif

