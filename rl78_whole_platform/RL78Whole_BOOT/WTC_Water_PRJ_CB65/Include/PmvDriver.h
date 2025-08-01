#ifndef PMV_DRIVER_H
#define PMV_DRIVER_H

#include "mytypedefine.h"

#define PMV_CNT  2

#define FLG_INIT 0XFF

typedef enum
{
  INIT     = 0, 
  READY    = 1, 
  INC_DIR  = 2,
  DEC_DIR  = 3, 
  FINISH   = 4, 
} ActState_e;

typedef enum
{
  BEGIN    = 0, 
  CLOSING  = 1, 
  OPENING  = 2,
  COMPLETE = 3, 
} ResetState_e;

typedef struct
{
  u16 CurVal;       
  u16 AutoCmd;      
  u16 ManualCmd;      
  u16 Cmd;        
} ctrlVar_t;


typedef struct
{
  u16 Param_MaxPos;             
  u16 Param_HoldWidth;          
  u16 Param_RstShutdownStep;  
  u16 Param_RstInitPos;     
  u8  Param_StepWidth;   
  u8  Param_MaxPulse;       
  u8  Param_MaxStepCount;       
  u8  Param_Type:1;     
} pmvParam_t;

typedef struct 
{
  u16 privateStepTimer;           
  u8  privateStepCounter;         
  u8  privateCurStep:4;           
  ActState_e  privateActionState;     
  ResetState_e privateResetState;   
  
  void (*stepAction[8])();        
  void (*shutdown)();         
} pmvControl_t;

typedef struct
{
  ctrlVar_t* tctrlVar;    
  pmvParam_t* tPmvInitParamVar;
  const pmvControl_t* tPrivateVar;  
} pmv_t;

extern pmv_t Pmv[PMV_CNT];

#if PMV_CNT == 1
  #define PMV1 Pmv[0]
#endif

#if PMV_CNT == 2
  #define PMV1 Pmv[0]
  #define PMV2 Pmv[1]
#endif

#if PMV_CNT == 3
  #define PMV1 Pmv[0]
  #define PMV2 Pmv[1]
  #define PMV3 Pmv[2]
#endif

#if PMV_CNT == 4
  #define PMV1 Pmv[0]
  #define PMV2 Pmv[1]
  #define PMV3 Pmv[2]
  #define PMV4 Pmv[3]
#endif

#if PMV_CNT == 5
  #define PMV1 Pmv[0]
  #define PMV2 Pmv[1]
  #define PMV3 Pmv[2]
  #define PMV4 Pmv[3]
  #define PMV5 Pmv[4]
#endif  

extern u8 PmvActionForbiden;
extern u8 DisableOtherAction;
extern void PmvParamInit(pmv_t* pmv, pmvParam_t* pmvParam);
extern void PmvParamDeInit(pmv_t* pmv);
extern void PmvDriver(void);
extern void PmvAllShutOff(void);
extern u16 GetCurVal(pmv_t* pmv);
extern u16 GetAutoVal(pmv_t* pmv);
extern BOOL SetAutoVal(pmv_t* pmv, u16 val);
extern BOOL SetManualVal(pmv_t* pmv, u16 val);
extern void BeginReset(pmv_t* pmv, u16 shutdownStep, u16 initPos);
extern BOOL IsResetFinish(pmv_t* pmv);

#endif

