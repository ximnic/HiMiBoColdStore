/***********************************************************************************************************************
* DISCLAIMER
* This software is supplied by Renesas Electronics Corporation and is only intended for use with Renesas products.
* No other uses are authorized. This software is owned by Renesas Electronics Corporation and is protected under all
* applicable laws, including copyright laws. 
* THIS SOFTWARE IS PROVIDED "AS IS" AND RENESAS MAKES NO WARRANTIESREGARDING THIS SOFTWARE, WHETHER EXPRESS, IMPLIED
* OR STATUTORY, INCLUDING BUT NOT LIMITED TO WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND
* NON-INFRINGEMENT.  ALL SUCH WARRANTIES ARE EXPRESSLY DISCLAIMED.TO THE MAXIMUM EXTENT PERMITTED NOT PROHIBITED BY
* LAW, NEITHER RENESAS ELECTRONICS CORPORATION NOR ANY OF ITS AFFILIATED COMPANIES SHALL BE LIABLE FOR ANY DIRECT,
* INDIRECT, SPECIAL, INCIDENTAL OR CONSEQUENTIAL DAMAGES FOR ANY REASON RELATED TO THIS SOFTWARE, EVEN IF RENESAS OR
* ITS AFFILIATES HAVE BEEN ADVISED OF THE POSSIBILITY OF SUCH DAMAGES.
* Renesas reserves the right, without notice, to make changes to this software and to discontinue the availability 
* of this software. By using this software, you agree to the additional terms and conditions found by accessing the 
* following link:
* http://www.renesas.com/disclaimer
*
* Copyright (C) 2011, 2017 Renesas Electronics Corporation. All rights reserved.
***********************************************************************************************************************/

/***********************************************************************************************************************
* File Name    : r_cg_serial_user.c
* Version      : CodeGenerator for RL78/G13 V2.04.00.03 [05 May 2017]
* Device(s)    : R5F100LJ
* Tool-Chain   : CA78K0R
* Description  : This file implements device driver for Serial module.
* Creation Date: 2021-07-11
***********************************************************************************************************************/

/***********************************************************************************************************************
Pragma directive
***********************************************************************************************************************/
#pragma interrupt INTST0 r_uart0_interrupt_send
#pragma interrupt INTSR0 r_uart0_interrupt_receive
#pragma interrupt INTST1 r_uart1_interrupt_send
#pragma interrupt INTSR1 r_uart1_interrupt_receive
#pragma interrupt INTST2 r_uart2_interrupt_send
#pragma interrupt INTSR2 r_uart2_interrupt_receive
/* Start user code for pragma. Do not edit comment generated here */
/* End user code. Do not edit comment generated here */

/***********************************************************************************************************************
Includes
***********************************************************************************************************************/
#include "r_cg_macrodriver.h"
#include "r_cg_serial.h"
/* Start user code for include. Do not edit comment generated here */
/* End user code. Do not edit comment generated here */
#include "r_cg_userdefine.h"
#include "r_cg_userdefine.h"
#include "PCComDrv.h"
#include "PCCom.h"
#include "LineCommDriver.h"
#include "ModbusCommDrv.h"
#include "ChInvCompDriver.h"
#include "Portdefine.H"

#define UARTEN 0
/***********************************************************************************************************************
Global variables and functions
***********************************************************************************************************************/

/* Start user code for global. Do not edit comment generated here */
/* End user code. Do not edit comment generated here */

/***********************************************************************************************************************
* Function Name: r_uart0_interrupt_receive
* Description  : This function is INTSR0 interrupt service routine.
* Arguments    : None
* Return Value : None
***********************************************************************************************************************/

__interrupt static void r_uart0_interrupt_receive(void)
{
  u8 err_type, rx_data;
  LineComm.TimerMsEn = 1;
  
  err_type = (u8)(SSR01 & 0x0007U);
  SIR01 = (uint16_t)err_type;
    
    if(CommTypeLine_RTU)
    {
    if(0 != err_type)           //有接收错误   0
    {
      UartRevTCBRst(pCOM0_CfgTCB,0);
    }
    else
    {
      UartWriteByteToQueue(pCOM0_RevTCB, RXD0);
      pCOM0_CfgTCB->Timer = 0;
    }
  }
    else
    {
        if (0 != err_type)           //有接收错误   0
      {
        LineComm.TimerMs++;
      }
      else
      {
        rx_data = RXD0;
        
        if (LineComm.RcvCnt < RCV_LENGTH1)
        {
          *(LineComm.RcvBuf + LineComm.RcvCnt) = rx_data;
          LineComm.RcvCnt++;
          LineComm.TimerMs = 0;  
        }
      }
    }
  
}

/***********************************************************************************************************************
* Function Name: r_uart0_interrupt_send
* Description  : This function is INTST0 interrupt service routine.
* Arguments    : None
* Return Value : None
***********************************************************************************************************************/
__interrupt static void r_uart0_interrupt_send(void)
{
    if(CommTypeLine_RTU)
    {
    pCOM0_SendTCB->UartSendBufOut++;
    if ((pCOM0_SendTCB->UartSendBufOut - pCOM0_SendTCB->UartSendBufStart) < pCOM0_SendTCB->UartSendNum)
      TXD0 = *(pCOM0_SendTCB->UartSendBufOut);
    else
      UartSendTCBRst(pCOM0_CfgTCB,0);
    pCOM0_CfgTCB->Timer = 0;
  }
    else
    {
        LineComm.TimerMsEn = 1;  

        if (LineComm.SndIdx <= LineComm.SndCnt - 1)
        {
            TXD0 = LineComm.SendBuf[LineComm.SndIdx];
            LineComm.SndIdx++;
            LineComm.TimerMs = 0;
        }
    }
}


/***********************************************************************************************************************
* Function Name: r_uart1_interrupt_receive
* Description  : This function is INTSR1 interrupt service routine.
* Arguments    : None
* Return Value : None
***********************************************************************************************************************/
__interrupt static void r_uart1_interrupt_receive(void)
{
  volatile u8 err_type;

  err_type = (u8)(SSR03 & 0x0007U);
  SIR03 = (u16)err_type;
  
  if (CommType == 1)
  {
    if(0 != err_type)           //有接收错误 0
    {
      //UartRcvEn();
      UartRevTCBRst(pCOM1_CfgTCB,1);
    }
    else
    {
      UartWriteByteToQueue(pCOM1_RevTCB, RXD1);
      pCOM1_CfgTCB->Timer = 0;
    }
  }
  else
  {
    if(0 != err_type)           //有接收错误 0
    {
      PCCom.IsRecvParityErr = SET;
    }
    else
    {
      SerDll1_RecvInterrupt(&PCCom, RXD1);
    }
  }

}

/***********************************************************************************************************************
* Function Name: r_uart1_interrupt_send
* Description  : This function is INTST1 interrupt service routine.
* Arguments    : None
* Return Value : None
***********************************************************************************************************************/
__interrupt static void r_uart1_interrupt_send(void)
{
  if (CommType == 1)
  {
    pCOM1_SendTCB->UartSendBufOut++;
    if ((pCOM1_SendTCB->UartSendBufOut - pCOM1_SendTCB->UartSendBufStart) < pCOM1_SendTCB->UartSendNum)
      TXD1 = *(pCOM1_SendTCB->UartSendBufOut);
    else
      UartSendTCBRst(pCOM1_CfgTCB,1);
    pCOM1_CfgTCB->Timer = 0;
  }
  else
  {
    SerDll_TranInterrupt(&PCCom);
  }
  
}

/***********************************************************************************************************************
* Function Name: r_uart2_interrupt_receive
* Description  : This function is INTSR2 interrupt service routine.
* Arguments    : None
* Return Value : None
***********************************************************************************************************************/
__interrupt static void r_uart2_interrupt_receive(void)
{ 
  //SSR03
  //SIR03
  volatile u8 err_type;
  
  err_type = (u8)(SIR11 & 0x0007U);
  SIR11 = (u16)err_type;
  
  if(0 != err_type)           //有接收错误 0
  {
    INVCompCom.IsRecvParityErr = SET;
  }
  else
  {
    SerDll1_RecvInterrupt(&INVCompCom, RXD2);
  }
}

/***********************************************************************************************************************
* Function Name: r_uart2_interrupt_send
* Description  : This function is INTST2 interrupt service routine.
* Arguments    : None
* Return Value : None
***********************************************************************************************************************/
__interrupt static void r_uart2_interrupt_send(void)
{
  //TXD1
  SerDll_TranInterrupt(&INVCompCom);
  
  //if (LED2)
  //  LED2 = 0;
  //else
  //  LED2 = 1;
}

/* Start user code for adding. Do not edit comment generated here */
/* End user code. Do not edit comment generated here */
