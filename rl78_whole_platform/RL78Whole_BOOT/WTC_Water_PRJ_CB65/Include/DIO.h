#ifndef DIGITAL_OUTPUT_INCLUDE
#define DIGITAL_OUTPUT_INCLUDE

#include  "Executor.h"

typedef struct Executor1 TRelay;

extern TRelay OutAcFan1;
extern TRelay OutAcFan2;
extern TRelay WV4;  
extern TRelay BtmHeater; 
extern TRelay EVI;
extern TRelay LIQ_SV; 
extern TRelay CrankHeater;
extern TRelay DrainWaterHeat; 
extern TRelay IdrACFan; 

///extern TRelay SVA_1;
///extern TRelay SVB;
//extern TRelay CHi;   
//extern TRelay CH2;   

///extern TRelay Pump;
///extern TRelay Heater;

///extern TRelay WaterHeater;
///extern TRelay HEATPUMP_1; 

extern void TRelayInit(void);

#endif

