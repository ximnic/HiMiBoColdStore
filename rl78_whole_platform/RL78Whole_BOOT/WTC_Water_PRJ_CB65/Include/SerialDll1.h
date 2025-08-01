/******************** (C) COPYRIGHT ********************************************
* File Name          : SerialDll.h
* Author             : Henry.feng
* Version            : V1.0.1
* Date               : 2012-11-20
* Description        : SerialDll£º
********************************************************************************/
#ifndef _SERIALDLL_H
#define _SERIALDLL_H

#include "mytypedefine.h"

#ifndef SERIALDLL_GLOBAL
#define SERIALDLL_EXT extern
#else
#define SERIALDLL_EXT
#endif

typedef enum{
  COMSTS_INIT      = 0,    //
  COMSTS_TXWAIT    = 1,    //
  COMSTS_TX485CTL  = 2,    //
  COMSTS_TXD       = 3,    //
  COMSTS_RX485CTL  = 4,    //
  COMSTS_RXWAIT    = 5,    //
  COMSTS_RXD       = 6,    //
  COMSTS_ARBITRATE = 7,    //
  COMSTS_DEFAULT   = 8     //
} TSerDllSts;

typedef struct
{
  const u16 SerTC_FramOverTime; //
  const u16 SerTC_CharOverTime; //
  const u16 SerTC_ResponseTime; //
  const u16 SerTC_485DEEnTime;  //
  const u16 SerTC_T2ms;     //
} TSerTimeConst;

typedef enum{
  RECVFRAMSTS_NONE = 0,    //
  RECVFRAMSTS_BUSY = 1,    //
  RECVFRAMSTS_CMPT = 2     //
} TRecvFramSts;

typedef struct
{
  const u8 TxBufSize;   //
  const u8 RxBufSize;   //
  u8 * const pTxBuffer;
  u8 * const pRxBuffer;
} TSerTRXBufConst;

typedef struct
{
    void (*SetWaitTime)(const u16 XXms);
    u16 (*GetWaitTime)(void);

    void (*SetIC487TXState)(const FunctionalState NewState);
} TSerAppFunc;

typedef struct
{
    void (*Uart_Config)(void);
    void (*Uart_StartRecv)(void);
    void (*Uart_StopRecv)(void);
    void (*Uart_StartTrans)(const u8 firstdata);
    void (*Uart_SendData)(const u8 data);
    void (*Uart_DisableTxINT)(void);
} TSerPhyFunc;

typedef struct
{
  const TSerTimeConst TimeCst;
  const TSerTRXBufConst TRxBufCst;
  
  TSerDllSts SerComSts;
  u8 FrameSize;               //
  u8 FrameCharPos;            //
  u8 FrameCharPosOld;         //
  FlagStatus TranReq;         //
  FlagStatus TranCmplt;       //
  TRecvFramSts RecvFramSts;   //
  FlagStatus IsFrameNG_1dot5; //

  FlagStatus IsRecvParityErr; //

  TSerAppFunc SerApp;
  TSerPhyFunc SerPhy;
} TSerDllData;

void SerDll1_Init(TSerDllData * SerDllx);
void SerDll1_Run(TSerDllData * const SerDllx);

void SerDll1_TranInterrupt(TSerDllData * const SerDllx);
void SerDll1_RecvInterrupt(TSerDllData * const SerDllx, const u8 recvdata);
void SerDll_TranInterrupt(TSerDllData * const SerDllx);

void SerDll1_ClrTranData(TSerDllData * SerDllx); //
void SerDll1_ClrRecvData(TSerDllData * SerDllx); //

#endif

