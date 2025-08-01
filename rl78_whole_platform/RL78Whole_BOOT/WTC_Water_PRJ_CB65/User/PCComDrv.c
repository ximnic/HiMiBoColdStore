/******************** (C) COPYRIGHT ********************************************
* File Name          : PCComDrv.c
* Author             : Henry.feng
* Version            : V1.0.0
* Date               : 2011-08-17
* Description        :  
********************************************************************************/
#include "r_cg_macrodriver.h"
#include "PCComDrv.h"
#include "PCCom.h"
#include "r_cg_serial.h"
#include "PortDefine.h"

#define UARTEN 0

/**********************************************************
Description:
Input:      None
Output:     None
Return:     None
**********************************************************/
void PCCom_Uart_Config(void)
{
  #if UARTEN == 1
    R_UART2_Create();
    IN_OUT_DRIVER = 0;
  #else
    R_UART1_Create();
    IN_OUT_DRIVER = 0;
  #endif
}

/**********************************************************
Description:
Input:      None
Output:     None
Return:     None
**********************************************************/
void PCCom_Uart_StartRecv(void)
{
  #if UARTEN == 1
    R_UART2_Start();
    IN_OUT_DRIVER = 0;
  #else
    R_UART1_Start();
    IN_OUT_DRIVER = 0;
  #endif
}

/**********************************************************
Description:
Input:      None
Output:     None
Return:     None
**********************************************************/
void PCCom_Uart_StopRecv(void)
{
  #if UARTEN == 1
  R_UART2_Stop();
  IN_OUT_DRIVER = 1;
  #else
  R_UART1_Stop();
  IN_OUT_DRIVER = 1;
  #endif
}

/**********************************************************
Description:
Output:     None
Return:     None
**********************************************************/
void PCCom_Uart_StartTrans(const u8 firstdata)
{
  #if UARTEN == 1
  R_UART2_Start();
  IN_OUT_DRIVER = 1;
  TXD2 = firstdata;
  #else
  R_UART1_Start();
  IN_OUT_DRIVER = 1;
  TXD1 = firstdata;
  #endif
}

/**********************************************************
Description:
Output:     None
Return:     None
**********************************************************/
void PCCom_Uart_SendData(const u8 data)
{
  #if UARTEN == 1
  TXD2 = data;
  #else
  TXD1 = data;
  #endif
}

/**********************************************************
Description:
Input:      None
Output:     None
Return:     None
**********************************************************/
void PCCom_Uart_DisableTxINT(void)
{
  #if UARTEN == 1
  R_UART2_Stop();
  #else
  R_UART1_Stop();
  #endif
}

/**********************************************************
Description:
Input:      
Output:     None
Return:     None
**********************************************************/
void PCCom_SetIC487TXState(const FunctionalState NewState)
{
  #if UARTEN == 1
  R_UART2_Start();
  IN_OUT_DRIVER = 1;
  #else
  R_UART1_Start();
  IN_OUT_DRIVER = 1;
  #endif
}

