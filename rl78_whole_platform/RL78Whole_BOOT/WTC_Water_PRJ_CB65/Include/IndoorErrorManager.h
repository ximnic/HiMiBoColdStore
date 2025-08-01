#ifndef ERROR_MANAGER_H
#define ERROR_MANAGER_H

#include "mytypedefine.h"

typedef struct
{
  //u16 fault_Twi     :1; 
  u16 fault_Tindoor   :1; 
  //u16 fault_Two     :1; 
  u16 fault_TidrFanout   :1; 
  
  u16 fault_Tem     :1;
  u16 fault_Ttank   :1;
  u16 fault_E2Rom   :1;
  u16 fault_Flow    :1;
  u16 fault_CoolDiffHigh :1;
  u16 fault_HeatDiffHigh :1;
  u16 fault_LowPs   :1;
  
  //u16 fault_Defrost :1; 
  u16 fault_TidrLow :1; 
  
  //u16 fault_TwoHigh :1; 
  u16 fault_TidrEmHigh :1; 
  
  u16 fault_ComErr  :1;
  u16 fault_LinComErr :1;
} IdrFault_t;
extern IdrFault_t IdrFault;

typedef struct
{
  u8 StoreDoorWarn;
  u8 TidrTmprSetWarn;
}WarningFlg_t;
extern WarningFlg_t WarningFlg;

extern u8 GetIdrFault(u8 idrAddr);
extern void CheckDefrostSw(void);
//extern void CheckTwoHigh(void); 
void CheckTidrEmHigh(void); 
extern void CheckHeatTeioDiffHigh(void);
extern void CheckCoolTeioDiffHigh(void);

//extern void CheckCoolTwoLow(void); 
void CheckCoolTindoorLow(void);
void CheckStoreDoor(void); 
u8 GetWarningCode(void);

#endif

