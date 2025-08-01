#ifndef SV_CONTROL_H
#define SV_CONTROL_H

#include "mytypedefine.h"

enum
{
  SV_OFF = 0,
  SV_FOR_AIR = 1,
  SV_FOR_WATER = 2,
};

extern void SV_Control(void);
extern u8 SV_Status;

#endif

