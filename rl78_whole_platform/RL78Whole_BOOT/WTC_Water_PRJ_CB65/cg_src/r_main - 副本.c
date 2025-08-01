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
* File Name    : r_main.c
* Version      : CodeGenerator for RL78/G13 V2.04.00.03 [05 May 2017]
* Device(s)    : R5F100LJ
* Tool-Chain   : CA78K0R
* Description  : This file implements main function.
* Creation Date: 2021-07-11
***********************************************************************************************************************/

/***********************************************************************************************************************
Pragma directive
***********************************************************************************************************************/
/* Start user code for pragma. Do not edit comment generated here */
/* End user code. Do not edit comment generated here */

/***********************************************************************************************************************
Includes
***********************************************************************************************************************/
#include "r_cg_macrodriver.h"
#include "r_cg_cgc.h"
#include "r_cg_port.h"
#include "r_cg_serial.h"
#include "r_cg_adc.h"
#include "r_cg_timer.h"
#include "r_cg_wdt.h"
/* Start user code for include. Do not edit comment generated here */
/* End user code. Do not edit comment generated here */
#include "r_cg_userdefine.h"
#include "EeValue1.h"
#include "AppConfig.h"
#include "PCCom.h"
#include "Sensors.h"
#include "DIO.h"
#include "SysTimer.h"
#include "BitIO.h"
#include "OutdoorProxy.h"
#include "IndoorProxy.h"
#include "MDMAKE.h"
#include "AppConfig.h"
#include "ErrorManager.h"
#include "FanControl.h"
#include "resourcemap.h"
#include "FuzzyProtect.h"
#include "InvCompLmtManager.h"
#include "RunStsmk.h"
#include "OtherLoadControl.h"
#include "EEV_Control.h"
#include "PmvDriver.h"
#include "MacroDefine.h"
#include "seev_control.h"
#include "Heater.h"
#include "Pump.h"
#include "WaterFlow.h"
#include "WinterDefrostCheck.h"
#include "LineCommDriver.h"
#include "IndoorErrorManager.h"
#include "Modbus_Rtu.h"
#include "PCBTest.h"
#include "CoilSwControl.h"
#include "r_cg_adc.h"
#include "PCCom.h"
#include "r_cg_userdefine.h"
#include "TM1650.h"
#include "JudgeTerminalType.H"
#include "SV_Control.h"
#include "DCPump.h"
#include "Portdefine.h"
#include "EeValue1.h"
#include "Modbus_Rtu.h"
#include  "User_SysLock_Lg.h"
#include "RS_Normal.h"
#include "NumProcess.h"

/***********************************************************************************************************************
Global variables and functions
***********************************************************************************************************************/
/* Start user code for global. Do not edit comment generated here */
/* End user code. Do not edit comment generated here */
void R_MAIN_UserInit(void);



static void task_2ms_run(void const *arg);
static void task_25ms_run(void const *arg);


void task_2ms_run (void const *arg)
{
  ADC_Run();
  //SENSOR_Run();
  RefreshSWIO();
  RefreshBswIO();
  RSC_RefreshFastPort();
  if (!SwType.SwTest)
    PmvDriver();
}

void task_25ms_run(void const *arg)
{
  //while(1)
  //{
    static u8 SecCnt;
    u16 sum;
    u8 idx;
        static u8 HuiDaPasswordChange;
    TMR_Run();       //OK
    //WatchDog_Feed();
    
  #if MaskAllError == 0
    ErrorManager();
  #endif
    PowerRelayControl();
    if (!SwType.SwTest)
    {
      RunFuzzyProtect();
      IndoorProxy_Run(); //OK
      RunSts_Run();      //OK
      SV2_ControlSL();
      CHi_ControlSL();
      CH2_ControlSL();
      SV_Control();
      //LockControl_SL();
      LEV_CONTROL_SL();
      FanControlSL();
      RSC_RefreshPort();
      SEEV_Control();
      CoilSwControl();
      IndooorRun();
      PumpControl();
      DcPumpRun();
      HeatPumpControl();
      CheckWaterFlow();
      HeaterRun();
      WaterHeaterRun();
      JudgeTerminalType();
      CheckTwoHigh();
      CheckWinterDefrost();
      CheckHeatTeioDiffHigh();
      CheckCoolTeioDiffHigh();
      CheckCoolTwoLow();
      //CheckDefrostSw();
      SysLock_TimeRun(&SysLockData);
            NormalColdStateCheck();
      PreHeat_Run();
            GetMonitorData();
             //LOCK
      if(SysLock_GetLockState(&SysLockData)==2)
      {
          LineCmdOnOff = 0;
          IU.IDs[0]._TurnOnCmd = RESET;

      }

            if(Errors.Affected.System > 0)     
          {
            XCT_CancelManualVal(&INVComp);
          }

            
      if (SecCnt >= 40)
      {
        SecCnt = 0;
                if(HuiDaPasswordChange)
                {
          if(SysLock_GetLockState(&SysLockData)==0)
          {
                        E2Data.Variables.password1=255;
              E2Data.Variables.password2=255;
            HuiDaWriteableParam[25]=255;
            HuiDaWriteableParam[26]=255;
            //SaveE2DataFlg=1;

          }
                    else
          {
            HuiDaWriteableParam[25]=0;
            HuiDaWriteableParam[26]=0;
          }
          HuiDaPasswordChange--;
                }
      //  DispProcess();
        if (FalshParam)
        {
          SaveE2Data1();
          FalshParam = 0;
        }
        else if (SaveE2DataFlg)
        {
          SaveE2DataFlg = 0;  
                    if(CheckLockData==3)
          {
            CheckLockData=0;
            SysLock_CheckPasswordData(&SysLockData, E2Data.Variables.password1,
                          E2Data.Variables.password2,
                          E2Data.Variables.LockDay);  
            if(SysLock_GetLockState(&SysLockData)==0)
            {
              E2Data.Variables.password1=255;
              E2Data.Variables.password2=255;
              HuiDaWriteableParam[25]=255;
              HuiDaWriteableParam[26]=255;
              HuiDaPasswordChange=4;

            }
                        else
            {
              HuiDaWriteableParam[25]=0;
              HuiDaWriteableParam[26]=0;
              HuiDaPasswordChange=4;

            }
          }
          SaveE2Data();     
          ModbusParamUpdata();  
                    HuiDaParamInit();
          LineCommParamInit();
        }
        else if (SaveE2ParamFlg)
        {
          SaveParam();
          SaveE2ParamFlg = 0;
          ModbusParamUpdata();
                    HuiDaParamInit();
          LineCommParamInit();
        }
                else if(SysLock_GetTimeSaveFlag(&SysLockData))
        {
          SaveLockData();
          SysLock_ClearTimeSaveFlag(&SysLockData);
        }
                else if(SysPreHeat.TimeSaveFlag)
                {
                     SysPreHeat.TimeSaveFlag=0;
                     SavePreHeatTimeData();
                     
                }
                
      }
      else
        SecCnt++;
      
            if(SoftTest_FanData)
             {
                 XCT_Update(&DCFan1, XCT_GetCMD(&DCFan1));
         XCT_Update(&DCFan2, XCT_GetCMD(&DCFan2));
             }
            if(SoftTest_INVData)
                 XCT_Update(&INVComp, INVComp_GetCommVal(&INVComp));  //
      #if SoftTest || YanZhengTest
      {   //INV fan simulation
        //#include "FanDriver.h"
        #include "CHINVCompDriver.h"
        XCT_Update(&INVComp, INVComp_GetCommVal(&INVComp)); //
        XCT_Update(&DCFan1, XCT_GetCMD(&DCFan1));
        XCT_Update(&DCFan2, XCT_GetCMD(&DCFan2));
      }
      #endif
    }
    else
    {
      PCBTestRun();
    }
    //osDelay(2);
  //}
}


/***********************************************************************************************************************
* Function Name: main
* Description  : This function implements main function.
* Arguments    : None
* Return Value : None
***********************************************************************************************************************/
u8 test[10]={1,2,3,4,5,6,7,8,9,10};
void main(void)
{
  u8 Cnt = 0;
  static u16 KeyCnt;
  DI();
    R_Systeminit();
    R_MAIN_UserInit();
  App_Config();
  DcPumpInit();
  //TM1650Init(0x00,0x00,0x00,0x01);
  //TM1650Init(0x00,0x00,0x00,0x01);
  //TM1650Init(0x00,0x00,0x00,0x01);
  //TM1650Init(0x00,0x00,0x00,0x01);
  R_TAU0_Channel0_Start();
  R_TAU0_Channel1_Start();
    /* Start user code. Do not edit comment generated here */
    while (1U)
    {
    R_WDT_Restart();
    INVCompCom_Run();

          if(CommTypeLine_RTU==0)
        LineCommProcess();
        else
            MbSlvServe(pCOM0_CfgTCB,0);
        WaitReSet();
    if (CommType == 0)
      PCCom_Run();  //PC Communication Run
    else
      MbSlvServe(pCOM1_CfgTCB,1);
    
    if (Tmr2msFlg)
    {
      Tmr2msFlg = 0;
      task_2ms_run(NULL);
    }
    
    if (Tmr25msFlg)
    {
      Tmr25msFlg = 0;
      task_25ms_run(NULL);
    }
    }
    /* End user code. Do not edit comment generated here */
}

/***********************************************************************************************************************
* Function Name: R_MAIN_UserInit
* Description  : This function adds user code before implementing main function.
* Arguments    : None
* Return Value : None
***********************************************************************************************************************/
void R_MAIN_UserInit(void)
{
    /* Start user code. Do not edit comment generated here */
    EI();
    /* End user code. Do not edit comment generated here */
}

/* Start user code for adding. Do not edit comment generated here */
/* End user code. Do not edit comment generated here */

