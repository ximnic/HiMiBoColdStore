#ifndef SIMULATE_SERIAL_H
#define SIMULATE_SERIAL_H

#include "SimulateSerial.h"
#include "SerialDll1.H"

typedef enum
{
  IDLE    = 0,
  START_BIT   = 1,
  BYTE    = 2,
  STOP_BIT  = 3,
  BYTE_ERROR  = 4,
  CHECK_BIT   = 5
} Byte_e;

typedef struct
{
  u8 paramMaxCntPerBit; //获取一个BIT最多采集次数,最多11次 0
  u8 rcvEnable;     //接收使能 0
  u8 byteBuf;       //字节数 0
  u8 bitIdx;        //单字节索引 0
  u8 highCntPerBit;   //获取一个高电平的次数,最多11次 0
  u8 lowCntPerBit;    //获取一个低电平的次数,最多11次 0
  Byte_e rcvState;    //字节获取状态 0
  u8 (*getBit)();     //获取bit 0
  void (*SetRcv)(void); //设定为接收状态 0
} rcvTCB_t;

typedef struct
{
  u8 ParamMaxCntPerBit; //
  u8 sndEnable;     //
  u8 sndBitCnt;     //
  u8 byteBuf;       //
  u8 bitIdx;        //
  Byte_e sndState;    //
  void (*setBit)(u8);   //
  void (*setSnd)(void); //
} sndTCB_t;

typedef struct
{
  u8 RcvOrSnd;      //0-Rcv , 1-Snd
  u8 CheckBitType;   //0-No, 1-Even, 2-Odd
  u8 ByteDirCnt;    //获取Byte中1的个数 0
  rcvTCB_t rcvTCB;    
  sndTCB_t sndTCB;
  TSerDllData * SerDllx;
} simSerialHal_t;

extern void SerialTimerInit(void);
extern simSerialHal_t simSerialHal[1];
extern void SimSerial_IRQHandler(void);
extern void rcvByte(simSerialHal_t* simSerial);
extern void sndByte(simSerialHal_t* simSerial);
extern void SetSerialCheckBit(simSerialHal_t* simSerial, u8 stopBitType);

#endif

