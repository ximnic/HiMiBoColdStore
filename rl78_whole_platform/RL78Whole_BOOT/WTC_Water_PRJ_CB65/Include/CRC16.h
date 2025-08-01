/******************** (C) COPYRIGHT ********************************************
* File Name          : CRC16.h
* Author             : Henry.feng
* Version            : V1.0.0
* Date               : 2010-08-25
* Description        : CRC16：
********************************************************************************/
#ifndef _CRC16_H
#define _CRC16_H

#include "mytypedefine.h"

u16 GetCRC16(u8 *Array,  u16 Len);     /* 函数以 u8 类型返回 CRC  */
u16 GetCRC16_acla(u8 *Array,  u16 Len, u16 init_val );
#endif
