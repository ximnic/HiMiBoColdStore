#ifndef FAN_DRIVER_INCLUDE
#define FAN_DRIVER_INCLUDE

#include "mytypedefine.h"
#include  "Executor.h"

//
#define FANTYPE_DC     0    	     //
#define FANTYPE_AC     1    	     //
#define FANTYPE_NC     255			 	 //< 



typedef struct
{
    ExecutorDerived;
    uint8_t Error;    //< 
} TFan;

typedef struct
{
    uint16_t PulseEdge;
    uint8_t  Valid:4;
    uint8_t  DiverState:4;
    uint8_t  PulseState_old:4;
    uint8_t  PulseState_pre:4;
    int16_t  FanDuty;
    uint16_t Timer;
    uint16_t PulseCounter;
} TFan_Private;

extern u8 fanLevel;

extern TFan DCFan1;

extern u16 Duty;

extern void SetDCFan1Level(u8 level);
extern u8 GetDCFan1Level(void);

extern void TIM5_IRQHandler(void);

#endif
