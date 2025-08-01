/***********************************************************************************************************************
* DISCLAIMER
* This software is supplied by Renesas Electronics Corporation and is only intended for use with Renesas products.
* No other uses are authorized. This software is owned by Renesas Electronics Corporation and is protected under all
* applicable laws, including copyright laws.
* THIS SOFTWARE IS PROVIDED "AS IS" AND RENESAS MAKES NO WARRANTIES REGARDING THIS SOFTWARE, WHETHER EXPRESS, IMPLIED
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
* Copyright (C) 2011, 2020 Renesas Electronics Corporation. All rights reserved.
***********************************************************************************************************************/

/***********************************************************************************************************************
* File Name    : r_main.c
* Version      : CodeGenerator for RL78/G13 V2.05.05.01 [25 Nov 2020]
* Device(s)    : R5F100LE
* Tool-Chain   : CA78K0R
* Description  : This file implements main function.
* Creation Date: 2021/6/28
***********************************************************************************************************************/

/***********************************************************************************************************************
Pragma directive
***********************************************************************************************************************/
/* Start user code for pragma. Do not edit comment generated here */
/* End user code. Do not edit comment generated here */

/***********************************************************************************************************************
Includes
***********************************************************************************************************************/
#include "boot_macrodriver.h"
#include "boot_cgc.h"
#include "boot_pfdl.h"
#include "boot_wdt.h"
/* Start user code for include. Do not edit comment generated here */
#include "fsl.h"
#include "pfdl.h"
#include "Flash.h"
#include "boot_fsl_api.h"
/* End user code. Do not edit comment generated here */
#include "boot_userdefine.h"

/***********************************************************************************************************************
Global variables and functions
***********************************************************************************************************************/
/* Start user code for global. Do not edit comment generated here */
void Boot_Systeminit(void);
/* End user code. Do not edit comment generated here */
void Boot_MAIN_UserInit(void);

/***********************************************************************************************************************
* Function Name: main
* Description  : This function implements main function.
* Arguments    : None
* Return Value : None
***********************************************************************************************************************/
void boot_main(void)
{
  pfdl_status_t pfdl_ret;
  uint8_t sum;
  uint8_t run_boot = 0;
  __far fsl_descriptor_t descriptor_pstr = {0x01, 0x20, 00};
  __far uint32_t src;
  __far uint32_t dst;
  uint32_t fw_len;
  uint32_t file_len;
  uint16_t checksumByApp;
  uint16_t checksumByFlash;
  uint8_t app_block;
  fsl_u08 fsl_ret;
  fsl_write_t fsl_write;
  uint8_t updata_message[UPDATA_MSG_SIZE];
  volatile uint8_t wbuf[256];
  volatile uint16_t wc;
  uint8_t i;
  uint32_t idx;

  DI();
  Boot_Systeminit();

  Boot_MAIN_UserInit();
  /* Start user code. Do not edit comment generated here */
  Boot_FSL_Create();
  Boot_FDL_Create();
  Boot_FDL_Open();
  pfdl_ret = Boot_FDL_Read(UPDATA_MSG_ADDR, updata_message, UPDATA_MSG_SIZE);
  Boot_FDL_Close();
  /*
  for (i = 0; i < UPDATA_MSG_SIZE; i++)
    updata_message[1] = 0xEE;

  Boot_FDL_Open();
  pfdl_ret = Boot_FDL_Erase(UPDATA_MSG_ADDR >> 10);

  if(PFDL_OK==pfdl_ret)
  {
  pfdl_ret = Boot_FDL_Write(UPDATA_MSG_ADDR,updata_message,UPDATA_MSG_SIZE);
  if (pfdl_ret == PFDL_OK)
  {
    run_boot = 1U;
  }
  }
  Boot_FDL_Close();
  */
  if(PFDL_OK == pfdl_ret)
  {
    if(0xAA == updata_message[0] && 0x55 == updata_message[9])
    {
      sum = updata_message[0] + updata_message[1] + updata_message[2] + updata_message[3]
            + updata_message[4] + updata_message[5] + updata_message[6] + updata_message[7];

      if(sum == updata_message[8])
      {
        file_len = (uint32_t)(updata_message[2]);
        file_len = (file_len << 8) | (uint32_t)(updata_message[3]);
        file_len = (file_len << 8) | (uint32_t)(updata_message[4]);
        file_len = (file_len << 8) | (uint32_t)(updata_message[5]);
        file_len = file_len - 0x2000;
        //checksumByApp = ((uint16_t)updata_message[6] << 8) + (uint16_t)updata_message[7];

        if(0x01 == updata_message[1])
        {
          //for (i = 0; i < UPDATA_MSG_SIZE; i++)
          //  updata_message[1] = 0xEE;

          //Boot_FDL_Open();
          //pfdl_ret = Boot_FDL_Erase((UPDATA_MSG_ADDR >> 10));

          run_boot = 1U;
          /*
            if(PFDL_OK==pfdl_ret)
          {
            pfdl_ret = Boot_FDL_Write(UPDATA_MSG_ADDR,updata_message,UPDATA_MSG_SIZE);
            if (pfdl_ret == PFDL_OK)
            {
                run_boot = 1U;
            }
          }
          Boot_FDL_Close();*/
        }
      }
    }
  }

  if(1U == run_boot)
  {
    Boot_FSL_Open();

    fsl_ret = Boot_FSL_Erase(APP_START_BLOCK, APP_BLOCK_NUM);

    if (FSL_OK == fsl_ret)
    {
      src = (__far uint32_t)FW_START_ADDR + 0x2000;
      dst = (__far uint32_t)APP_START_ADDR;
      fw_len = 0;

      while(fw_len < (file_len / 0x100 + 1) * 0x100)
      {
        Boot_WDT_Restart();
        fsl_ret = Boot_FSL_Read(src, wbuf, 256);
        if(FSL_OK != fsl_ret)
        {
          while(1);
        }
        //for(wc=0;wc<256;wc++)
        //{
        //  wbuf[wc]= *(src++);
        //}

        fsl_ret = Boot_FSL_Write(dst, wbuf, 64);
        if(FSL_OK != fsl_ret)
        {
          while(1);
        }
        fw_len += 0x100;
        dst += 0x100;
        src += 0x100;
      }
    }
    else
    {
      Boot_FSL_Close();
      while(1);
    }

    Boot_FSL_Close();

    updata_message[1] = 0;
    Boot_FDL_Open();
    pfdl_ret = Boot_FDL_Erase(UPDATA_MSG_BlockID);
    /*
      if(PFDL_OK==pfdl_ret)
    {
      pfdl_ret = Boot_FDL_Write(UPDATA_MSG_ADDR,updata_message,UPDATA_MSG_SIZE);
    }
    */
    Boot_FDL_Close();
  }
  /* End user code. Do not edit comment generated here */
}

/***********************************************************************************************************************
* Function Name: Boot_MAIN_UserInit
* Description  : This function adds user code before implementing main function.
* Arguments    : None
* Return Value : None
***********************************************************************************************************************/
void Boot_MAIN_UserInit(void)
{
  /* Start user code. Do not edit comment generated here */
  EI();
  /* End user code. Do not edit comment generated here */
}

/* Start user code for adding. Do not edit comment generated here */
/* End user code. Do not edit comment generated here */
