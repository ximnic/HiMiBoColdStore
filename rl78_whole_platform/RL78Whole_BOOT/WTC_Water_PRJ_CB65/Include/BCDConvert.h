/******************** (C) COPYRIGHT ********************************************
* File Name          : BCDConvert.h
* Author             : Henry.feng
* Version            : V1.0.0
* Date               : 2011-08-25
* Description        : BCDConvert£º
********************************************************************************/
#ifndef __BCDCONVERT_H
#define __BCDCONVERT_H

#include "mytypedefine.h"

u8 BCD2Hex(const u8 val);
u8 Hex2BCD(const u8 val);
u32 ASC2Long(const u8 *buf, u8 len);

#endif
