#include "ModbusCommDrv.h"
#include "Mytypedefine.h"
#include "r_cg_serial.h"
#include "PortDefine.h"
#include "PCCom.h"

//COM1模块变量定义 0  

UartCfg_type COM1_Cfg;
UartCfg_type *pCOM1_CfgTCB = &COM1_Cfg;

UartRevTCB_type  COM1_RevTCB;
UartRevTCB_type  *pCOM1_RevTCB = &COM1_RevTCB;

UartSendTCB_type COM1_SendTCB;
UartSendTCB_type *pCOM1_SendTCB = &COM1_SendTCB;

 u8  COM1_RevQBuf[COM1_Q_REV_BUF_SIZE];
 u8  COM1_RevBuf[COM1_REV_BUF_SIZE];
 u8  COM1_SendBuf[COM1_SEND_BUF_SIZE];

//////////////////////////////////////////////////////////add Com0

UartCfg_type       COM0_Cfg;
UartCfg_type       *pCOM0_CfgTCB = &COM0_Cfg;

UartRevTCB_type  COM0_RevTCB;
UartRevTCB_type  *pCOM0_RevTCB = &COM0_RevTCB;

UartSendTCB_type COM0_SendTCB;
UartSendTCB_type *pCOM0_SendTCB = &COM0_SendTCB;

u8  COM0_RevQBuf[COM1_Q_REV_BUF_SIZE];
u8  COM0_RevBuf[COM1_REV_BUF_SIZE];
u8  COM0_SendBuf[COM1_SEND_BUF_SIZE];

void UartWriteByteToQueue(void *pRevTCB, u8 data);

void UartCfgInit( u8 comStatus,
                    UartRevTCB_type*  comRevTcb,
                    UartSendTCB_type* comSendTcb,
                    void*  pUartCfg)
{
    UartCfg_type* pThis = (UartCfg_type*) pUartCfg;
  UartTCB_Reg();
  pThis->Timer = 0;
    pThis->p_RevTCB = comRevTcb;  
    pThis->p_SendTCB = comSendTcb;
    //UartInit(pThis);
}


void UartTCB_Reg(void)
{
    //COM1接收队列 0
    pCOM1_RevTCB->UartRevQBufSize =   COM1_Q_REV_BUF_SIZE;
    pCOM1_RevTCB->UartQBufStart   =   COM1_RevQBuf;
    pCOM1_RevTCB->UartQBufIn      =   COM1_RevQBuf;
    pCOM1_RevTCB->UartQBufOut     =   COM1_RevQBuf;
    pCOM1_RevTCB->UartQBufEnd     =   COM1_RevQBuf + COM1_Q_REV_BUF_SIZE - 1;
    pCOM1_RevTCB->UartSem         =   0;

    //COM1接收缓存TCB注册 0
    pCOM1_RevTCB->UartRevBufStart =   COM1_RevBuf;
    pCOM1_RevTCB->UartRevBufSize  =   COM1_REV_BUF_SIZE;
    pCOM1_RevTCB->UartRevNum      =   0;
 
    //COM1发送缓存TCB注册 0
    pCOM1_SendTCB->UartSendBufStart =  COM1_SendBuf;
    pCOM1_SendTCB->UartSendBufOut   =  COM1_SendBuf;
    pCOM1_SendTCB->UartSendNum      =  0;
    pCOM1_SendTCB->UartSendBufSize  =  COM1_SEND_BUF_SIZE;

    //完成在串口参数数据结构中的赋值 0
    pCOM1_CfgTCB->p_RevTCB          =  pCOM1_RevTCB;
    pCOM1_CfgTCB->p_SendTCB         =  pCOM1_SendTCB;

    //COM0接收队列 0
    pCOM0_RevTCB->UartRevQBufSize =   COM0_Q_REV_BUF_SIZE;
    pCOM0_RevTCB->UartQBufStart   =   COM0_RevQBuf;
    pCOM0_RevTCB->UartQBufIn      =   COM0_RevQBuf;
    pCOM0_RevTCB->UartQBufOut     =   COM0_RevQBuf;
    pCOM0_RevTCB->UartQBufEnd     =   COM0_RevQBuf + COM0_Q_REV_BUF_SIZE - 1;
    pCOM0_RevTCB->UartSem         =   0;

    //COM0接收缓存TCB注册 0
    pCOM0_RevTCB->UartRevBufStart =   COM0_RevBuf;
    pCOM0_RevTCB->UartRevBufSize  =   COM0_REV_BUF_SIZE;
    pCOM0_RevTCB->UartRevNum      =   0;
 
    //COM0发送缓存TCB注册 0
    pCOM0_SendTCB->UartSendBufStart =  COM0_SendBuf;
    pCOM0_SendTCB->UartSendBufOut   =  COM0_SendBuf;
    pCOM0_SendTCB->UartSendNum      =  0;
    pCOM0_SendTCB->UartSendBufSize  =  COM0_SEND_BUF_SIZE;

    //完成在串口参数数据结构中的赋值 0
    pCOM0_CfgTCB->p_RevTCB          =  pCOM0_RevTCB;
    pCOM0_CfgTCB->p_SendTCB         =  pCOM0_SendTCB;
}


//复位Uart接收设备控制块 0
void UartRevTCBRst(void *pMbCfg,u8 ComTypeState)
{
    UartCfg_type *p_this = (UartCfg_type *)pMbCfg;
    if(ComTypeState==0)
    {
      p_this->p_RevTCB->UartQBufIn   = COM0_RevQBuf;
      p_this->p_RevTCB->UartQBufOut  = COM0_RevQBuf;
      p_this->p_RevTCB->UartRevBufStart = COM0_RevBuf;
      p_this->p_RevTCB->UartSem      = 0;
      p_this->p_RevTCB->UartRevNum   = 0;
    }
    else
    {
      p_this->p_RevTCB->UartQBufIn   = COM1_RevQBuf;
      p_this->p_RevTCB->UartQBufOut  = COM1_RevQBuf;
      p_this->p_RevTCB->UartRevBufStart = COM1_RevBuf;
      p_this->p_RevTCB->UartSem      = 0;
      p_this->p_RevTCB->UartRevNum   = 0;
    }
}

//复位Uart发送控制块 0
void UartSendTCBRst(void *pMbCfg,u8 ComTypeState)
{
  UartCfg_type *p_this = (UartCfg_type *)pMbCfg;
    if(ComTypeState==0)
    {
        p_this->p_SendTCB->UartSendNum = 0;
      p_this->p_SendTCB->UartSendBufOut = COM0_SendBuf;
    }
    else
    {
        p_this->p_SendTCB->UartSendNum = 0;
      p_this->p_SendTCB->UartSendBufOut = COM1_SendBuf;
    }
  
}

//写入直接到接收队列中 0
void UartWriteByteToQueue(void *pRevTCB, u8 data)
{
    UartRevTCB_type *p_this = (UartRevTCB_type *)pRevTCB;

    if (p_this->UartQBufIn > p_this->UartQBufEnd)
    {
    p_this->UartQBufIn = p_this->UartQBufStart;
    }

    *(p_this->UartQBufIn) = data;

    if (p_this->UartSem < p_this->UartRevQBufSize)
    {
    p_this->UartSem++;
    p_this->UartQBufIn++;
    }
}

//读取接收队列中的数据到接收缓冲区中  0
void UartReadQueueToRevBuf(void *pRevTCB)
{
    UartRevTCB_type *p_this = (UartRevTCB_type *)pRevTCB;

    if (p_this->UartSem > 0)
    {
        *(p_this->UartRevBufStart + p_this->UartRevNum) = *(p_this->UartQBufOut); 
        p_this->UartQBufOut++;

        if (p_this->UartQBufOut >= (p_this->UartQBufStart + p_this->UartRevQBufSize))
        {
            p_this->UartQBufOut = p_this->UartQBufStart;
        }

        p_this->UartRevNum++;
    
      if (p_this->UartRevNum >= p_this->UartRevBufSize - 1)
      {
        p_this->UartRevNum = (u8)p_this->UartRevBufSize - 1;
      }
      p_this->UartSem--;
    }
}

void UartSndBegin(void* pComCfg,u8 ComTypeState)
{
    UartCfg_type* p_this = (UartCfg_type*) pComCfg;

    if(ComTypeState==0)
    {
        TXD0 = *(p_this->p_SendTCB->UartSendBufOut);
    }
    else
    {
      IN_OUT_DRIVER = 1;
      TXD1 = *(p_this->p_SendTCB->UartSendBufOut);

    }
}


