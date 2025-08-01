#ifndef EXECUTOR_INCLUDE_H
#define EXECUTOR_INCLUDE_H

#include "MyTypeDefine.h"
#include "SysTimer.h"
//#include "ResourceMap.h"

#define ExecutorDerived   \
    void (*Init)(void);            \
    u16 (*Driver)(void);           \
    void* Private;                 \
    u16 Current;                   \
    u16 Cmd;                       \
    u16 Cmd_Auto;                  \
    u16 Cmd_PC

typedef struct Executor
{
    ExecutorDerived;
} Executor;

#define ExecutorInitData(obj) {obj##_Init,0,0,0,0,0,NoManualWord}
#define ExecutorInitRes(obj)

#define ExecutorDerived1   \
    u16 Current;                   \
    u16 Cmd;                       \
    u16 Cmd_Auto;                  \
    u16 Cmd_PC
  
typedef struct Executor1
{
    ExecutorDerived1;
} Executor1;

#define Executor1InitData() {0,0,0,NoManualWord}

#define NoManualWord 0x8000
//#ifndef HoldPortWord
#define HoldPortWord      0xffff         
//#endif

#define MaxManualTime              (u16)4*3600    

#define XCT_SetManualVal(obj,val)  {(obj)->Cmd_PC = val;}
#define XCT_CancelManualVal(obj)   {(obj)->Cmd_PC = NoManualWord;}

#define XCT_SetAutoVal(obj,val)    {(obj)->Cmd_Auto = (val);} 
//#define XCT_SetAutoVal(obj,val)    (obj)->Cmd_Auto=(val) 
#define XCT_IncAutoVal(obj,dval)   {(obj)->Cmd_Auto += (s16)(dval);}
#define XCT_Open(obj)              {(obj)->Cmd_Auto = 0xffff;}
#define XCT_Close(obj)             {(obj)->Cmd_Auto = 0;}

#define XCT_IsAuto(obj)            ((obj)->Cmd_PC == NoManualWord)
#define XCT_IsManual(obj)          ((obj)->Cmd_PC != NoManualWord)

#define XCT_GetCMD(obj)            (obj)->Cmd
#define XCT_GetCurVal(obj)         (obj)->Current
#define XCT_GetAutoVal(obj)        (obj)->Cmd_Auto

#define XCT_IsOpened(obj)          (XCT_GetCurVal(obj) != 0)
#define XCT_IsClosed(obj)          (XCT_GetCurVal(obj) == 0)

#define XCT_Update(obj,newval)     (obj)->Current=newval

#define CreatObj1(obj, type, interface, RSCID) \
  void obj##_Init(void); \
  void type##_Init(type*);                      \
  type obj = interface##InitData(); \
  void obj##_Init(void){ if(RSCID<DioRSCMapSize)RSCMaps1[RSCID]=(Executor1*)&obj;}
  
#define CreateObj(obj,type,interface,RSCID)              \
    void obj##_Init(void);                        \
    void type##_Init(type*);                      \
    type obj = interface##InitData(obj);                 \
    void obj##_Init(void){interface##InitRes(obj);type##_Init(&obj);if(RSCID<MaxRSCMapSize)RSCMaps[RSCID]=(Executor*)&obj;}

#define CreateObjWithDriver(obj,type,interface,RSCID)          \
    void obj##_Init(void);                              \
    void type##_Init(type*);                            \
    u16 obj##_Driver(void);                             \
    u16 type##_Driver(type*);                           \
    type obj = interface##InitData(obj);                       \
    u16 obj##_Driver(void){return type##_Driver(&obj);} \
    void obj##_Init(void)                               \
    {                                                          \
        obj.Driver=obj##_Driver;                               \
        interface##InitRes(obj);                               \
        type##_Init(&obj);                                     \
        if(RSCID<MaxRSCMapSize)RSCMaps[RSCID]=(Executor*)&obj; \
    }

#define CreateObjWithPrivate(obj,type,interface,RSCID)         \
    void obj##_Init(void);                              \
    void type##_Init(type*);                            \
    type obj = interface##InitData(obj);                       \
    type##_Private obj##_Private=type##_PrivateInitData;\
    void obj##_Init(void){obj.Private=&obj##_Private;interface##InitRes(obj);type##_Init(&obj);if(RSCID<MaxRSCMapSize)RSCMaps[RSCID]=(Executor*)&obj;}

#define CreateObjWithPrivateDriver(obj,type,interface,RSCID)\
    void obj##_Init(void);                              \
    void type##_Init(type*);                            \
    u16 obj##_Driver(void);                             \
    u16 type##_Driver(type*);                           \
    type obj = interface##InitData(obj);                       \
    type##_Private obj##_Private=type##_PrivateInitData;\
    u16 obj##_Driver(void){return type##_Driver(&obj);} \
    void obj##_Init(void){obj.Private=&obj##_Private;obj.Driver=obj##_Driver;interface##InitRes(obj);type##_Init(&obj);if(RSCID<MaxRSCMapSize)RSCMaps[RSCID]=(Executor*)&obj;}
#define CreateObjWithDriverPrivate(obj,type,interface,RSCID) CreateObjWithPrivateDriver(obj,type,interface,RSCID)

#endif

