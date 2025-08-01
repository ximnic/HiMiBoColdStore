#ifndef LOCKCONTROL_H_INCLUDE
#define LOCKCONTROL_H_INCLUDE
#include "mytypedefine.h"









extern u8 bLocked;
extern u8 MainCpuId[12];

//extern FlagStatus GetLockReq;

u8 PackCU_LockInfo_C8H(u8 *pBuf);
void UnpackCU_STLock_C9H(const u8 *pBuf);
void UnpackCU_GetLock_C7H(const u8 *pBuf);
void UnpackCU_BRDCST_ALL_AFH(const u8 *pBuf);
FlagStatus IsLocked(void);
//void LockControl_SL(void);

#endif
