#ifndef COIL_SW_CONTROL_H
#define COIL_SW_CONTROL_H

#include "mytypedefine.h"

enum
{
  DISABLED,
  ALLOW_ON,
  ALLOW_OFF,
};

extern u8 CoilSwState;
extern u8 Sw_OnOffState;
extern void CoilSwControl(void);

#endif

