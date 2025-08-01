/******************** (C) COPYRIGHT ********************************************
* File Name          : PCComDrv.h
* Author             : Henry.feng
* Version            : V1.0.0
* Date               : 2011-08-17
* Description        :  
********************************************************************************/
#ifndef PCCOMDRV_INCLUDE_H
#define PCCOMDRV_INCLUDE_H

#include "mytypedefine.h"

extern void PCCom_Uart_Config(void);
extern void PCCom_Uart_StartRecv(void); 
extern void PCCom_Uart_StopRecv(void); 
extern void PCCom_Uart_StartTrans(const u8 firstdata); 
extern void PCCom_Uart_SendData(const u8 data); 
extern void PCCom_Uart_DisableTxINT(void); 
extern void PCCom_SetIC487TXState(const FunctionalState NewState);
extern void PCCom_NVIC_Config(void);

#endif

