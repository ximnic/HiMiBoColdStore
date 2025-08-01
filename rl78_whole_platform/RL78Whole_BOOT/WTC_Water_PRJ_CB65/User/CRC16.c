/******************** (C) COPYRIGHT ********************************************
* File Name          : CRC16.c
* Author             : Henry.feng
* Version            : V1.0.0
* Date               : 2010-08-25
* Description        : CRC16£º
********************************************************************************/
#define CRC16_GLOBAL
#include "r_cg_macrodriver.h"
#include "CRC16.h"

u16 GetCRC16(u8 *Array,  u16 Len)
{
  u16  IX, IY, CRC;
  u8 Rcvbuf[2] = { 0 };
  
  if ( Len <= 0 )
    return 0;

  CRC = 0xFFFF;
  for ( IX = 0; IX < Len; IX++ )
  {
    CRC = CRC ^ ( unsigned int ) ( Array[IX] );
    for ( IY = 0; IY <= 7; IY++ )
    {
      if ( ( CRC & 1 ) != 0 )
        CRC = ( CRC >> 1 ) ^ 0xA001;
      else
        CRC = CRC >> 1;
    }
  }

  Rcvbuf[0] = (u8)(( CRC & 0xff00 ) >> 8);
  Rcvbuf[1] = (u8)( CRC & 0x00ff );

  CRC  = (u16)Rcvbuf[1] << 8;
  CRC = CRC | Rcvbuf[0];

  return CRC;
}

u16 GetCRC16_acla(u8 *Array, u16 Len, u16 init_val)
{
  u16 IX = 0;
  u16 IY = 0;
  u16 crc = 0;

  u8 Rcvbuf[2] = { 0, 0 };

  if ( Len <= 0 )
    return 0;

  crc = (init_val >> 8);
  init_val <<= 8;
  crc |= init_val;

  for ( IX = 0; IX < Len; IX++ )
  {
    crc = crc ^ ( unsigned int ) ( Array[IX] );
    for ( IY = 0; IY <= 7; IY++ )
    {
      if ( ( crc & 1 ) != 0 )
        crc = ( crc >> 1 ) ^ 0xA001;
      else
        crc = crc >> 1;
    }
  }

  Rcvbuf[0] = (u8)(( crc & 0xff00 ) >> 8);
  Rcvbuf[1] = (u8)( crc & 0x00ff );

  crc  = (u16)Rcvbuf[1] << 8;
  crc = crc | Rcvbuf[0];

  return crc;
}

