#ifndef INVCOMP_LMT_MANAGER_H
#define INVCOMP_LMT_MANAGER_H

#include "mytypedefine.h"

typedef enum
{
  COMP_RPS_NORMAL     = 0,  //压机正常调频 0
  COMP_RPS_SLOWUP     = 1,  //压机允许慢速升频 0
  COMP_RPS_KEEP       = 2,  //压机保持 (不允许升频) 0
  COMP_RPS_SLOWDOWN   = 3,  //压机降频 (只允许1HZ/10S的降频) 0
  COMP_RPS_MIDDLEDOWN = 4,  //压机中降 (只允许快速降频) 0
  COMP_RPS_FAST_DOWN  = 5,  //压机快降 (只允许快速降频) 0
} InvCompLmtStatus;

extern InvCompLmtStatus MostSeriousLmt;

#endif

