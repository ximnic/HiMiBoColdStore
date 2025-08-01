#ifndef PCB_TEST_H
#define PCB_TEST_H

#include "mytypedefine.h"

typedef union
{
  u16 wholeNum;
  struct
  {
    u8 uLow8;
    u8 uHigh8;
  } tNumU8;
  struct
  {
    u16 Bit1 : 1;
    u16 Bit2 : 1;
    u16 Bit3 : 1;
    u16 Bit4 : 1;
    u16 Bit5 : 1;
    u16 Bit6 : 1;
    u16 Bit7 : 1;
    u16 Bit8 : 1;
    u16 Bit9 : 1;
    u16 Bit10 : 1;
    u16 Bit11 : 1;
    u16 Bit12 : 1;
    u16 Bit13 : 1;
    u16 Bit14 : 1;
    u16 Bit15 : 1;
    u16 Bit16 : 1;
  } wholeBit;
} tNumBit;

extern tNumBit NumBitForBSW;
extern tNumBit NumBitForSW;
extern tNumBit NumBitForSensor;
extern tNumBit NumBitEepAndPower;

extern u8 ValveTestIdx;
extern u8 ValveJumpEnable;
//extern u8 PCBTestEnable;
extern u8 PCBTestErr;

extern void PCBTestRun(void);
extern u8 PackPCB_TEST_ECHO_18H(u8 *pBuf);

#endif

