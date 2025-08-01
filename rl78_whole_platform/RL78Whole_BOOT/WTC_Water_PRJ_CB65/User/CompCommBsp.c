#include "r_cg_macrodriver.h"
#include "CompCommBsp.h"
#include "mytypedefine.h"
#include "r_cg_serial.H"
#include "ChINVCompDriver.h"
#include "SerialDll1.h"
#include "Portdefine.h"

#define UARTEN 0

void INVCompCom_NVIC_Config(void);

/**********************************************************
Description:PC通讯驱动-MCU配置  RS485结构
Input:      None
Output:     None
Return:     None
**********************************************************/
void INVCompCom_Uart_Config(void)
{
  #if UARTEN == 0
  R_UART2_Create();
  #else
  R_UART1_Create();
  IN_OUT_DRIVER = 0;
  #endif
}

void INVCompCom_NVIC_Config(void)
{
  
}

/**********************************************************
Description:
Input:      None
Output:     None
Return:     None
**********************************************************/
void INVCompCom_Uart_StartRecv(void)
{
  #if UARTEN == 0
  R_UART2_Start();
  #else
  R_UART1_Start();
  IN_OUT_DRIVER = 0;
  #endif
}

/**********************************************************
Description:PC通讯驱动-停止接收
Input:      None
Output:     None
Return:     None
**********************************************************/
void INVCompCom_Uart_StopRecv(void)
{
  #if UARTEN == 0
  R_UART2_Stop();
  #else
  R_UART1_Stop();
  #endif
}

/**********************************************************
Description:
Output:     None
Return:     None
**********************************************************/
void INVCompCom_Uart_StartTrans(const u8 firstdata)
{
  #if UARTEN == 0
  R_UART2_Start();
  TXD2 = firstdata;
  #else
  R_UART1_Start();
  TXD1 = firstdata;
  IN_OUT_DRIVER = 1;
  #endif
}

/**********************************************************
Description:
Output:     None
Return:     None
**********************************************************/
void INVCompCom_Uart_SendData(const u8 data)
{
  #if UARTEN == 0
  TXD2 = data;
  #else
  TXD1 = data;
  IN_OUT_DRIVER = 1;
  #endif
}

/**********************************************************
Description:PC通讯驱动-停止发送
Input:      None
Output:     None
Return:     None
**********************************************************/
void INVCompCom_Uart_DisableTxINT(void)
{
  #if UARTEN == 0
  R_UART2_Stop();
  #else
  R_UART1_Stop();
  #endif
}

void INVCompCom_SetIC487TXState(const FunctionalState NewState)
{
  #if UARTEN == 0
  R_UART2_Start();
  #else
  IN_OUT_DRIVER = 1;
  R_UART1_Start();
  #endif
}

