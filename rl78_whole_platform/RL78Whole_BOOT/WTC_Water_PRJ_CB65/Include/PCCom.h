/******************** (C) COPYRIGHT ********************************************
* File Name          : PCCom.h
* Author             : Henry.feng
* Version            : V1.0.0
* Date               : 2011-08-17
* Description        :  
********************************************************************************/
#ifndef PCCOM_INCLUDE_H
#define PCCOM_INCLUDE_H

#include "mytypedefine.h"
#include "SerialDll1.h"
#include "PCComDrv.h"

#define HDR_0x7E  (0x7E)  //报文头码 0
#define MXBC_0x30 (0x34)  //报文最大长度 0

//-------------------------------------------------------------

extern TSerDllData PCCom;

extern u8 OnlineTestState;
void PCCom_Run(void);
void PCCom_Reset(void);

extern u8 CommType;
extern u8 CommTypeLine_RTU;

FlagStatus PCCom_GetErrStatus(void);      //返回通讯故障状态 0
extern u16 PCCom_FrameChkHeadCRC(u8 *pBuf,  u8 frame_size,u8 ComData); 

#endif

