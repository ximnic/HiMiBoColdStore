#ifndef FUZZY_PROTECT_H
#define FUZZY_PROTECT_H

#include "mytypedefine.h"

typedef struct
{
  s16 LimitedVal;
  u16 EnablePrct;
  u16 Tmr;
} TlimitedPrctTCB;

typedef struct
{
  u16 Reserved : 9;
  u16 TwoHigh  : 1;
  u16 TempDiffHigh :1;
  u16 IiptHigh : 1;
  u16 IPMHigh :  1;
  u16 IOVLHigh : 1;
  u16 TdHigh   : 1;
  u16 PfcHigh  : 1;
  u16 PsLow    : 1;
  u16 PdHigh   : 1;
} TLimitedFlg;


#define CAP_TempSet       0       //回水设定温度控制 0
#define CAP_TdHigh        1       //排气温度过高控制 
#define CAP_PdHigh        2       //Pd过高控制 0
#define CAP_IPMHigh       3       //IPM过高控制 0
#define CAP_InvCrntHigh   4       //压缩机电流过大控制 0
#define CAP_IptCrntHigh   5       //输入电流过大控制 0
#define CAP_PsLow         6       //低压过低 0

#define ACTIVE_NONE      255

extern u8  ActiveOne;  //对应以上的DEFINE,其他不能用 0

extern TlimitedPrctTCB TdHighLimitTCB;
extern TlimitedPrctTCB PdHighLimitTCB;
extern TlimitedPrctTCB TempSetTCB;
extern TlimitedPrctTCB InvTemprLimitTCB;
extern TlimitedPrctTCB InvCrntHighTCB;
extern TlimitedPrctTCB IptCrntHighTCB;
extern TlimitedPrctTCB PsLowLimitTCB;

extern TLimitedFlg LimitedFlg;
extern void RunFuzzyProtect(void);

#endif

