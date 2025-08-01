/******************** (C) COPYRIGHT ********************************************
* File Name          : SerialDll.c
* Author             : Henry.feng
* Version            : V1.0.1
* Date               : 2012-11-20
* Description        : SerialDll：
********************************************************************************/
#define SERIALDLL_GLOBAL
#include "r_cg_macrodriver.h"
#include "SerialDll1.h"
#include "string.h"

/**********************************************************
Description:
Input:      
Output:     None
Return:     None
**********************************************************/
void SerDll1_Init(TSerDllData * SerDllx)  // ---ok
{
  SerDllx->SerPhy.Uart_Config();
    
  SerDll1_ClrTranData(SerDllx);
  SerDll1_ClrRecvData(SerDllx);

    SerDllx->SerComSts = COMSTS_INIT;
}

/**********************************************************
Description:
Input:      
Output:     
Return:     
**********************************************************/
void SerDll1_Run(TSerDllData * const SerDllx)
{
  TSerDllSts _SerComSts = SerDllx->SerComSts;
  
  switch(_SerComSts)
  {
  case COMSTS_INIT:
    SerDll1_Init(SerDllx);
    SerDllx->RecvFramSts = RECVFRAMSTS_NONE;
    SerDllx->TranCmplt = SET;
    SerDllx->SerApp.SetWaitTime(SerDllx->TimeCst.SerTC_FramOverTime);
    _SerComSts = COMSTS_RX485CTL;
    break;
  case COMSTS_RX485CTL:
    if(0 == SerDllx->SerApp.GetWaitTime())                      //
    {
      if (RESET != SerDllx->TranReq)
      {
        SerDllx->TranCmplt = RESET;
        _SerComSts = COMSTS_TXWAIT;
        SerDllx->TranReq = RESET;
      }
      else
      {
        SerDllx->SerApp.SetIC487TXState(DISABLE);
        SerDllx->SerApp.SetWaitTime(0);                           //
        _SerComSts = COMSTS_RXWAIT;
      }
    }
    break;
  case COMSTS_RXWAIT:
    SerDllx->SerApp.SetIC487TXState(DISABLE);                   //
    if(0 == SerDllx->SerApp.GetWaitTime()) 
    {
      if (RESET != SerDllx->TranReq)
      {
        SerDllx->TranCmplt = RESET;
        _SerComSts = COMSTS_TXWAIT;
        SerDllx->TranReq = RESET;
      }
      else
      {
        SerDll1_ClrRecvData(SerDllx);                            //
        SerDllx->RecvFramSts = RECVFRAMSTS_NONE;
        SerDllx->SerPhy.Uart_StartRecv();

        _SerComSts = COMSTS_RXD;
      }
    }
    break;

  case COMSTS_RXD:
    if(RESET != SerDllx->TranReq)
    {
      SerDllx->TranCmplt = RESET;
        _SerComSts = COMSTS_TXWAIT;
      SerDllx->TranReq = RESET;
    }
    else if(0 != SerDllx->FrameCharPos)          //
    {
      SerDllx->RecvFramSts = RECVFRAMSTS_BUSY;

      if(0 == SerDllx->FrameCharPosOld && (SerDllx->SerApp.GetWaitTime() + SerDllx->TimeCst.SerTC_CharOverTime) < SerDllx->TimeCst.SerTC_FramOverTime) //
      {
        SerDllx->FrameCharPosOld = SerDllx->FrameCharPos;
      }
      
      if(0 == SerDllx->SerApp.GetWaitTime())     //
      {
        SerDllx->SerPhy.Uart_StopRecv();

        //
        if(SerDllx->FrameCharPos >= 6)
        {
          u16 tempTime = SerDllx->TimeCst.SerTC_FramOverTime + SerDllx->TimeCst.SerTC_485DEEnTime;
          if(SerDllx->TimeCst.SerTC_ResponseTime > tempTime) 
            SerDllx->SerApp.SetWaitTime(SerDllx->TimeCst.SerTC_ResponseTime - tempTime);
          else
            SerDllx->SerApp.SetWaitTime(0); //0 ms
          SerDllx->FrameSize = SerDllx->FrameCharPos;
          
          SerDllx->IsFrameNG_1dot5 = SerDllx->FrameCharPosOld != SerDllx->FrameCharPos ? SET : RESET;
          SerDllx->RecvFramSts = RECVFRAMSTS_CMPT;
          SerDllx->FrameCharPos = 0;
          _SerComSts = COMSTS_ARBITRATE;
        }
        else  //
        {
          //SerDll1_ClrRecvData(SerDllx);                //
          SerDllx->RecvFramSts = RECVFRAMSTS_NONE;
          SerDllx->SerPhy.Uart_StartRecv();
        }
      }
    }
    break;
  case COMSTS_ARBITRATE:
    //
    if(RECVFRAMSTS_NONE == SerDllx->RecvFramSts)
    {
      if(RESET != SerDllx->TranReq)
      {
        SerDllx->TranCmplt = RESET;
          _SerComSts = COMSTS_TXWAIT;
        SerDllx->TranReq = RESET;
      }
      else
      { 
        SerDllx->SerApp.SetWaitTime(0);
        SerDllx->SerApp.SetIC487TXState(DISABLE);
        
        //SerDll_ClrRecvData(SerDllx);                            //清除接收缓冲区 0
        SerDllx->RecvFramSts = RECVFRAMSTS_NONE;
        SerDllx->SerPhy.Uart_StartRecv();

        _SerComSts = COMSTS_RXD;
      }
    }
    break;
  case COMSTS_TXWAIT:
    if(0 == SerDllx->SerApp.GetWaitTime())    //
    {
      SerDllx->SerPhy.Uart_StopRecv();
      SerDllx->SerApp.SetIC487TXState(ENABLE);
      SerDllx->SerApp.SetWaitTime(SerDllx->TimeCst.SerTC_485DEEnTime);
      _SerComSts = COMSTS_TX485CTL;
    }
    break;
  case COMSTS_TX485CTL:
      SerDllx->SerApp.SetIC487TXState(ENABLE); //
    if(0 == SerDllx->SerApp.GetWaitTime())   //
    {
      SerDllx->FrameCharPos = 1;
      SerDllx->SerPhy.Uart_StartTrans(SerDllx->TRxBufCst.pTxBuffer[0]);
      SerDllx->SerApp.SetWaitTime(SerDllx->TimeCst.SerTC_FramOverTime); 

      _SerComSts = COMSTS_TXD;
    }
    break;

  case COMSTS_TXD:
      if(0 == SerDllx->SerApp.GetWaitTime())                       //
    {
      SerDllx->SerPhy.Uart_DisableTxINT();
      _SerComSts = COMSTS_INIT;
    }
    else if(SerDllx->FrameCharPos > SerDllx->FrameSize)
    {
      SerDllx->SerPhy.Uart_DisableTxINT();
      SerDllx->SerApp.SetWaitTime(SerDllx->TimeCst.SerTC_CharOverTime + SerDllx->TimeCst.SerTC_T2ms);  //发送完毕485延时2ms切换为接收态的时间 0
      SerDll1_ClrTranData(SerDllx);                             //清除发送缓冲区 0

      SerDllx->TranCmplt = SET;
      _SerComSts = COMSTS_RX485CTL;
    }
    break;
  case COMSTS_DEFAULT: _SerComSts = COMSTS_INIT;
  }
  SerDllx->SerComSts = _SerComSts;
}

/**********************************************************
Description:
Input:      
Output:     None
Return:     None
**********************************************************/
void SerDll1_TranInterrupt(TSerDllData * const SerDllx)
{
  if(SerDllx->FrameCharPos < SerDllx->FrameSize)
  {
    SerDllx->SerPhy.Uart_SendData(SerDllx->TRxBufCst.pTxBuffer[SerDllx->FrameCharPos]);
    SerDllx->FrameCharPos++;
    SerDllx->SerApp.SetWaitTime(SerDllx->TimeCst.SerTC_FramOverTime);
  }
  else 
  {
    SerDllx->FrameCharPos++;
    SerDllx->SerPhy.Uart_DisableTxINT();
  }
}


/**********************************************************
Description:
Input:     
Output:     None
Return:     None
**********************************************************/
void SerDll_TranInterrupt(TSerDllData * const SerDllx)
{
  if(SerDllx->FrameCharPos < SerDllx->FrameSize)
  {
    SerDllx->SerPhy.Uart_SendData(SerDllx->TRxBufCst.pTxBuffer[SerDllx->FrameCharPos++]);
    SerDllx->SerApp.SetWaitTime(SerDllx->TimeCst.SerTC_FramOverTime);
  }
  else 
  {
    SerDllx->FrameCharPos++;
    SerDllx->SerPhy.Uart_DisableTxINT();
  }
}

/**********************************************************
Description:
Input:      
Output:     None
Return:     None
**********************************************************/
void SerDll1_RecvInterrupt(TSerDllData * const SerDllx, const u8 recvdata)  // ---ok
{
  if(SerDllx->FrameCharPos < SerDllx->TRxBufCst.RxBufSize) SerDllx->TRxBufCst.pRxBuffer[SerDllx->FrameCharPos++] = recvdata;

  SerDllx->SerApp.SetWaitTime(SerDllx->TimeCst.SerTC_FramOverTime); 
}

/**********************************************************
Description:
Input:     
Output:     None
Return:     None
**********************************************************/
void SerDll1_ClrTranData(TSerDllData * SerDllx)
{
   //void* memset(void* dst, int ch, unsigned int size); //
  memset(SerDllx->TRxBufCst.pTxBuffer, 0, SerDllx->TRxBufCst.TxBufSize);

  SerDllx->FrameCharPos    = 0;
  SerDllx->FrameCharPosOld = 0;
}

/**********************************************************
Description:
Input:      
Output:     None
Return:     None
**********************************************************/
void SerDll1_ClrRecvData(TSerDllData * SerDllx) 
{
  memset(SerDllx->TRxBufCst.pRxBuffer, 0, SerDllx->TRxBufCst.RxBufSize);
  SerDllx->FrameCharPos    = 0;
  SerDllx->FrameCharPosOld = 0;
}

