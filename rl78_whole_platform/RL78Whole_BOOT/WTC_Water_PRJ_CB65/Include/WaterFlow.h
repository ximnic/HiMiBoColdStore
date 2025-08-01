#ifndef WATER_FLOW_H
#define WATER_FLOW_H

#include "mytypedefine.h"

enum
{
  WATERFLOWOFF,
  WATERFLOWCHECKING,
  WATERFLOWNORMAL,
  WATERFLOWABNORMAL,
  WATERFLOWLOCK,
} ;

extern u8 WaterFlowState;
extern u8 WaterFlowState1;
extern void CheckWaterFlow(void);

#endif

