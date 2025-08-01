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
* File Name    : r_cg_timer_user.c
* Version      : CodeGenerator for RL78/G13 V2.04.00.03 [05 May 2017]
* Device(s)    : R5F100LJ
* Tool-Chain   : CA78K0R
* Description  : This file implements device driver for TAU module.
* Creation Date: 2021-07-11
***********************************************************************************************************************/

/***********************************************************************************************************************
Pragma directive
***********************************************************************************************************************/
#pragma interrupt INTTM00 r_tau0_channel0_interrupt
#pragma interrupt INTTM01 r_tau0_channel1_interrupt
/* Start user code for pragma. Do not edit comment generated here */
/* End user code. Do not edit comment generated here */

/***********************************************************************************************************************
Includes
***********************************************************************************************************************/
#include "r_cg_macrodriver.h"
#include "r_cg_timer.h"
/* Start user code for include. Do not edit comment generated here */
/* End user code. Do not edit comment generated here */
#include "r_cg_userdefine.h"
#include "mytypedefine.h"
#include "SysTimer.h"
#include "SimSerialTimer.H"
#include "LineCommDriver.h"
#include "Modbus_Rtu.h"
#include "PortDefine.h"
#include "DCPump.h"
/***********************************************************************************************************************
Global variables and functions
***********************************************************************************************************************/
/* Start user code for global. Do not edit comment generated here */
/* End user code. Do not edit comment generated here */

/***********************************************************************************************************************
* Function Name: r_tau0_channel0_interrupt
* Description  : This function is INTTM00 interrupt service routine.
* Arguments    : None
* Return Value : None
***********************************************************************************************************************/
__interrupt static void r_tau0_channel0_interrupt(void)
{
  /* Start user code. Do not edit comment generated here */
  static u8 tmr2ms = 0, tmr25ms = 0, tmr32ms = 0;
  static const u16 ms2mask[10] = {0x0000,0x8080,0x0808,0x4040,0x0404,0x2020,0x0202,0x1010,0x0101,0x0000};

  if(0 == tmr25ms) {
    Tmr25msFlg = 1;
    tmr25ms = 25 ms - 1;
    } 
  else tmr25ms--;
  
  //---tmr32ms,
  if(0 == tmr32ms) 
  {
    Tick_32ms_Flg = 1; 
    tmr32ms = 32 ms - 1;
  } 
  else
    tmr32ms--;

  //---tmr2ms,只负责标记,不负责清除Flg标志,为什么是2ms？
    if(0 == tmr2ms ) 
    {
      /*Tick_2ms_Flg  = 0;*/ 
    Tmr2msFlg = 1;
      tmr2ms  =  2 ms - 1; //最大是9
    }
    else
      Tick_2ms_Flg |= ms2mask[tmr2ms--];  //--在tmr2ms运行在(1,8)区间时,保证一次只有两个标志置位, 
                        //--这样可以使各个等待标志事件错开,使事件可以在不同时间片运行。 
  if (LineComm.TimerMsEn)
    LineComm.TimerMs++;
  else
    LineComm.TimerMs = 0;

    if( pCOM1_CfgTCB->Timer<0xFFFF)
        pCOM1_CfgTCB->Timer++;
   else
         pCOM1_CfgTCB->Timer=0;
    
   if( pCOM0_CfgTCB->Timer<0xFFFF)
        pCOM0_CfgTCB->Timer++;
   else
         pCOM0_CfgTCB->Timer=0;
  
  //! @sp4 2. 维护16个快速定时器 
    if(0 != FastTimerBuffer[ 0]) FastTimerBuffer[ 0]--;
    if(0 != FastTimerBuffer[ 1]) FastTimerBuffer[ 1]--;
    if(0 != FastTimerBuffer[ 2]) FastTimerBuffer[ 2]--;
    if(0 != FastTimerBuffer[ 3]) FastTimerBuffer[ 3]--;
    if(0 != FastTimerBuffer[ 4]) FastTimerBuffer[ 4]--;
    if(0 != FastTimerBuffer[ 5]) FastTimerBuffer[ 5]--;
    if(0 != FastTimerBuffer[ 6]) FastTimerBuffer[ 6]--;
    if(0 != FastTimerBuffer[ 7]) FastTimerBuffer[ 7]--;
    if(0 != FastTimerBuffer[ 8]) FastTimerBuffer[ 8]--;
    if(0 != FastTimerBuffer[ 9]) FastTimerBuffer[ 9]--;
    if(0 != FastTimerBuffer[10]) FastTimerBuffer[10]--;
    if(0 != FastTimerBuffer[11]) FastTimerBuffer[11]--;
    if(0 != FastTimerBuffer[12]) FastTimerBuffer[12]--;
    if(0 != FastTimerBuffer[13]) FastTimerBuffer[13]--;
    if(0 != FastTimerBuffer[14]) FastTimerBuffer[14]--;
    if(0 != FastTimerBuffer[15]) FastTimerBuffer[15]--;
}

/***********************************************************************************************************************
* Function Name: r_tau0_channel1_interrupt
* Description  : This function is INTTM01 interrupt service routine.
* Arguments    : None
* Return Value : None
***********************************************************************************************************************/
__interrupt static void r_tau0_channel1_interrupt(void)
{
  static u16 Period;
  
  if (Period >= 100)
  {
    Period = 0;
  }
  else
  {
    Period++;
  }
  
  if (Period >= PumpDuty)
  {
    ///DC_PUMP = 0; 
  }
  else
  {
    ///DC_PUMP = 1; 
  }
}

/* Start user code for adding. Do not edit comment generated here */
/* End user code. Do not edit comment generated here */
