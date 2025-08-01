#ifndef WINTER_DEFROST_CHECK_H
#define WINTER_DEFROST_CHECK_H

#include "mytypedefine.h"

enum
{
  WIN_DFRST_NONE,
  WIN_DFRST_TAO_ERR,
  WIN_DFRST_TWI_ERR,
  WIN_DERST_BOTH_ERR,
  WIN_DERST_PUMP_RUN,
  WIN_DERST_HEATER_RUN,
  WIN_DERST_OUT_RUN,
};

extern u8 WinterDefrostStatus;
extern void CheckWinterDefrost(void);

#endif

