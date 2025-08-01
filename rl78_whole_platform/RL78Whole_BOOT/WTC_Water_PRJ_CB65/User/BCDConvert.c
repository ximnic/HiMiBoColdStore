/******************** (C) COPYRIGHT ********************************************
* File Name          : BCDConvert.c
* Author             : Henry.feng
* Version            : V1.0.0
* Date               : 2011-08-25
* Description        : BCDConvert.c£º
********************************************************************************/

#include "BCDConvert.h"

u8 BCD2Hex(const u8 val)
{
  return (val >> 4) * 10 + (val % 16);
}

u8 Hex2BCD(const u8 val)
{
  return ((val / 10) << 4) + (val % 10);
}

u32 ASC2Long(const u8 *buf, u8 len)
{
  u32 temp = 0;
  u8 data;
  
  while(len--) {
    data = *buf;
    if(data < '0' || data > '9') data = '0';
    temp = temp * 10 + (data - '0');
    buf++;
  }
  
  return temp;
}

