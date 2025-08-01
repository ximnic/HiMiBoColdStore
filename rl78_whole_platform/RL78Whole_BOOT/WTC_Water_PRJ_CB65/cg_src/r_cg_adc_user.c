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
* File Name    : r_cg_adc_user.c
* Version      : CodeGenerator for RL78/G13 V2.04.00.03 [05 May 2017]
* Device(s)    : R5F100LJ
* Tool-Chain   : CA78K0R
* Description  : This file implements device driver for ADC module.
* Creation Date: 2021-07-11
***********************************************************************************************************************/

/***********************************************************************************************************************
Pragma directive
***********************************************************************************************************************/
#pragma interrupt INTAD r_adc_interrupt
/* Start user code for pragma. Do not edit comment generated here */
/* End user code. Do not edit comment generated here */

/***********************************************************************************************************************
Includes
***********************************************************************************************************************/
#include "r_cg_macrodriver.h"
#include "r_cg_adc.h"
/* Start user code for include. Do not edit comment generated here */
/* End user code. Do not edit comment generated here */
#include "r_cg_userdefine.h"
#include "Sensors.h"
#include "mytypedefine.h"
#include "SysTimer.h"
#include "OtherLoadControl.h"
#include "Sensors.h"

typedef enum
{
  SWITCH = 0,
  CONVERT = 1,
} ADC_E;

//const u8 switchChannel[10] = {2, 1, 0, 3, 5, 4, 6, 7, 19, 18}; 
const u8 switchChannel[10] = {0, 1, 2, 3, 4, 5, 6, 7, 18, 19}; 

/***********************************************************************************************************************
Global variables and functions
***********************************************************************************************************************/
/* Start user code for global. Do not edit comment generated here */
/* End user code. Do not edit comment generated here */
static ADC_E AdcState;
/***********************************************************************************************************************
* Function Name: r_adc_interrupt
* Description  : This function is INTAD interrupt service routine.
* Arguments    : None
* Return Value : None
***********************************************************************************************************************/
__interrupt static void r_adc_interrupt(void)
{
  /* Start user code. Do not edit comment generated here */
  //Sensors[ChannelIdx].SamplADVal = (u16)(ADCR >> 6);
  AdcState = SWITCH;
  /* End user code. Do not edit comment generated here */
}

/* Start user code for adding. Do not edit comment generated here */

/*数组排序00*/
void bubbleSort(u16 *arr, int n)
{
  int i, j, temp;
  for (i = 0; i < n - 1; i++)
  {
    for (j = 0; j < n - i - 1; j++)
    {
      if (arr[j] > arr[j + 1])
      {
        // 交换 arr[j] 和 arr[j+1]
        temp = arr[j];
        arr[j] = arr[j + 1];
        arr[j + 1] = temp;
      }
    }
  }
}

#define FilterAllNum    32

void ADC_Run(void)
{
  static u8 ChannelIdx = 0;
  static u8 Avcount = 0;
  static u16 AvBuf[FilterAllNum];

  if (AdcState == SWITCH)
  {
    AvBuf[Avcount] = (u16)(ADCR >> 6);
    Avcount++;
    if(Avcount >= FilterAllNum)
    {
      Avcount = 0;

      bubbleSort(AvBuf, FilterAllNum);
      Sensors[ChannelIdx].SamplADVal = (AvBuf[FilterAllNum / 2] + AvBuf[FilterAllNum / 2 + 1]) / 2;
      //SensorRun(Sensors+ChannelIdx);
      SensorRun(&Sensors[ChannelIdx]);

      if (ChannelIdx >= (SNS_COUNT - 1))
        ChannelIdx = 0;
      else
        ChannelIdx++;
    }

    R_ADC_Stop();
    R_ADC_Set_OperationOff();

    ADS = switchChannel[ChannelIdx];
    //SwitchChannel(ChannelIdx);
    AdcState = CONVERT;
  }
  else if (AdcState == CONVERT)
  {
    R_ADC_Start();
    R_ADC_Set_OperationOn();
    //while (ADCS != 1);
  }

  TSensorReplace(); 
}


/* End user code. Do not edit comment generated here */

