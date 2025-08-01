#ifndef BITIO_INCLUDE_H
#define BITIO_INCLUDE_H

#include "mytypedefine.h"

#if 0
typedef struct
{
  u8 BswIsTrp:1;        //SW1-1: P13.7
  u8 BswIsAcDblFan: 1;  //SW2-2: P12.1
  u8 BswHP2: 1;         //SW2-3: P6.3
  u8 BswHP3: 1;         //SW2-4: P1.5
  u8 BswFanType : 1;    //SW2-1: P12.2
  u8 BswWv4Type : 1;    //SW1-2: P12.3
  u8 BswWaterEn :1;     //SW1-4: P4.1
  u8 BswRefrigerantType:1; //SW1-3: P12.4
    
  u8 SwLp : 1;
  u8 SwHp : 1;
  //u8 SwFlow : 1; 
  u8 StoreDoorState:1; /* 库门的状态 */
  u8 SwCp    : 1;
  u8 SwOnOff : 1;
  u8 SwTest  : 1;
  u8 Res     : 2;
} SW_Type;
#endif
typedef struct
{
  u8 BswIsTrp;        //SW1-1: P13.7
  u8 BswIsAcDblFan;   //SW2-2: P12.1
  u8 BswHP2;          //SW2-3: P6.3
  u8 BswHP3;          //SW2-4: P1.5
  u8 BswFanType;      //SW2-1: P12.2
  u8 BswWv4Type;      //SW1-2: P12.3
  u8 BswWaterEn;      //SW1-4: P4.1
  u8 BswRefrigerantType; //SW1-3: P12.4
    
  u8 SwLp;
  u8 SwHp;
  //u8 SwFlow; 
  u8 StoreDoorState; /* 库门的状态 */
  u8 SwCp;
  u8 SwOnOff;
  u8 SwTest;
  //u8 Res;
} SW_Type;

extern void RefreshBswIO(void);
extern void RefreshSWIO(void);
extern SW_Type SwType;

#endif

