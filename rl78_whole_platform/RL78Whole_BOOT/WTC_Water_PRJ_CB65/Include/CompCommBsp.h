




#ifndef COMP_COMM_BSP_H
#define COMP_COMM_BSP_H


#include "mytypedefine.h"


extern void INVCompCom_Uart_Config(void);
extern void INVCompCom_Uart_StartRecv(void); 
extern void INVCompCom_Uart_StopRecv(void); 
extern void INVCompCom_Uart_StartTrans(const u8 firstdata); 
extern void INVCompCom_Uart_SendData(const u8 data); 
extern void INVCompCom_Uart_DisableTxINT(void); 
extern void INVCompCom_SetIC487TXState(const FunctionalState NewState);

#endif
