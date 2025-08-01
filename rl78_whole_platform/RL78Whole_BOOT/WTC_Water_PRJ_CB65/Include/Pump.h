#ifndef PUMP_H
#define PUMP_H

#include "MyTypedefine.h"
#include "SysTimer.h"
enum
{
  PUMP_OFF,
  PUMP_ON,
  PUMP_ERR
};

extern u8 PumpState;
extern u8 HeatPumpState;
extern void PumpControl(void);
extern void HeatPumpControl(void);

#endif

