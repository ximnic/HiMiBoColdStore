


#ifndef FAN_PID_H
#define FAN_PID_H

#include "ControlAlg.h"


#define FanDriverPID  0

extern TActuator* pFanDriverCtrl;
extern void FanPidInit(void);

#endif
