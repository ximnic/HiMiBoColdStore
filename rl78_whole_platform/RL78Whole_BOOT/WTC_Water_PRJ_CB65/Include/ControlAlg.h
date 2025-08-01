#ifndef CONTROLALGO_INCLUDE
#define CONTROLALGO_INCLUDE
//#include <stdint.h>
#include "mytypedefine.h"

typedef struct
{
    struct
    {
        s16 Range_Min;     // 
        s16 Range_Max;     // 
        s16 DeadRange_Min; // 
        s16 DeadRange_Max; // 
    } Err,DErr;
    u16 Cd_Mul;          // Kp
    u16 Cd_Div;     // Kd
    u16 Gain_Mul;        // Gain 
  u16 Gain_Div;       // Gain 
} TPIDConfig;

/* FuzzyÀ„∑®≈‰÷√Ω·ππ */
typedef struct
{
    s16 MinErrStep;       // Err
    s16 MaxErrStep;       // Err
    s16 MinDErrStep;      // DErr
    s16 MaxDErrStep;      // DErr
    u8 IsACS:1;          // Anticentrosymmetric  
    u8 StepLength;       // 
    const s16* pTable;    // Fuzzy
    u16 Gain_Mul;        // Gain 
  u16 Gain_Div;         // Gain 

}  TFuzzyConfig;

typedef struct
{
    s32 (*GetControlValue)(void);
} TNormalConfig;

typedef union
{
    TPIDConfig PID;
    TFuzzyConfig Fuzzy;
    TNormalConfig Normal;
} TAlgConfig;

typedef struct
{                               
    s16 IsReset;            // 
    s16 Err;
    s16 DErrCorrection;     // 
    s16 MinValue;           // 
    s16 MaxValue;           // 
    u16 Gain_Mul;          // 
    u16 Gain_Div;          // 
  u16 Cd_Mul;
  u16 Cd_Div;
} TObjParam;

typedef struct
{
    s16 IsReset;            // 
    s16 CurrentPos;         // 
    s16 MinPos;             // 
    s16 MaxPos;             // 
} TActParam;

struct _TActuator;
typedef struct _TActuator TActuator;
struct _TActuator
{
    void (*const Init)(void);

    void (*const AddNewObj)(u8 id,u8 sel_rule);

    void (*const ConfigObj)(u8 id,u8 type,TAlgConfig *pConfig); 

    void (*const SetDErrDelay)(u8 id,u8 delay, s16 *buffer);
    
    void (*const SetObjState)(u8 id,u8 enabled);                    
    
    void (*const ResetObj)(u8 id); 
  
    void (*const Reset)(void);

    s16 (*const Restart)(void);
    
    s16 (*const DoObj)(u8 id);
    
    s16 (*const DoNext)(void);      

    s16 (*const DoAll)(void);
    
    s16 (*const GetFinal)(void);            
                                             
    const void* pBuf[2];           
    u16  FinalID;             
    s16   FinalResult;         
};

#define CreateActuator(actuator,obj_count)                           \
    void actuator##_Init(void);                               \
    void actuator##_AddNewObj(u8,u8);               \
    void actuator##_ConfigObj(u8,u8,TAlgConfig*);   \
    void actuator##_GetObjParam(u8,TObjParam*);          \
    void actuator##_GetActParam(TActParam*);                  \
    void actuator##_ConfigObj(u8 id,u8 type,TAlgConfig *pConfig); \
    void actuator##_SetDErrDelay(u8 id,u8 delay,s16 *buf);    \
    void actuator##_SetObjState(u8 id,u8 enabled);                \
    void actuator##_ResetObj(u8 id);                     \
    void actuator##_Reset(void);                              \
    s16 actuator##_Restart(void);                         \
    s16 actuator##_DoObj(u8 id);                     \
    s16 actuator##_DoAll(void);                           \
    s16 actuator##_DoNext(void);                          \
    s16  actuator##_GetFinal(void);                       \
    static const struct                                              \
    {                                                                \
        u8      Size;                \
        u8      Res1;                   \
        u16     Res2;               \
        void (*const GetObjParam)(u8 id,TObjParam*);            \
        void (*const GetActParam)(TActParam*);                       \
    } actuator##_ConstData = {                                       \
       (u8)obj_count, (u8)0, (u16)0,                                              \
       actuator##_GetObjParam,       \
       actuator##_GetActParam };      \
    static u32 actuator##_buf[obj_count*9+2];                   \
    static TActuator actuator = {                                    \
        actuator##_Init,                           \
        actuator##_AddNewObj,     /*  */                  \
        actuator##_ConfigObj,     /*  */            \
        actuator##_SetDErrDelay,  /*  */                  \
        actuator##_SetObjState,   /*  */            \
        actuator##_ResetObj,      /*  */    \
        actuator##_Reset,         /*  */              \
        actuator##_Restart,       /*  */                \
        actuator##_DoObj,         /*  */          \
        actuator##_DoNext,        /*  */        \
        actuator##_DoAll,         /*  */          \
        actuator##_GetFinal,      /*  */            \
       {&actuator##_ConstData,    /* (ROM) */           \
        actuator##_buf},          /* (RAM) */           \
        0,0};                     /*  */    \
    void CA_AddNewObj(TActuator*,u8,u8);                   \
    void CA_ConfigObj(TActuator*,u8,u8,TAlgConfig*);       \
    void CA_SetDErrDelay(TActuator*,u8,u8,s16*);       \
    void CA_SetObjState(TActuator*,u8,u8);                 \
    void CA_ResetObj(TActuator*,u8);                            \
    void CA_Reset(TActuator*);                                       \
    s16 CA_Restart(TActuator*);                                  \
    s16 CA_DoObj(TActuator*,u8);                            \
    s16 CA_DoNext(TActuator*);                                   \
    s16 CA_DoAll(TActuator*);                                    \
    s16 CA_GetFinal(TActuator *pActuator);                       \
    static void actuator##_AddNewObj(u8 i,u8 s)            \
    {                                                                \
        CA_AddNewObj(&actuator,i,s);                                 \
    }                                                                \
    static void actuator##_ConfigObj(u8 i,u8 t,TAlgConfig *p){CA_ConfigObj(&actuator,i,t,p);}    \
    static void actuator##_SetDErrDelay(u8 i,u8 d,s16 *p){CA_SetDErrDelay(&actuator,i,d,p);} \
    static void actuator##_SetObjState(u8 id,u8 enabled){CA_SetObjState(&actuator,id,enabled);}  \
    static void actuator##_ResetObj(u8 id){CA_ResetObj(&actuator,id);}                                \
    static void actuator##_Reset(void){CA_Reset(&actuator);}                                               \
    static s16 actuator##_Restart(void){return CA_Restart(&actuator);}                                 \
    static s16 actuator##_DoObj(u8 id){return CA_DoObj(&actuator,id);}                            \
    static s16 actuator##_DoAll(void){return CA_DoAll(&actuator);}                                     \
    static s16 actuator##_DoNext(void){return CA_DoNext(&actuator);}                                   \
    static s16 actuator##_GetFinal(void){return CA_GetFinal(&actuator);}
    
/* */
#define CA_INVALID_VALUE  0x8000

#define CA_ALONE          0   //< 
#define CA_SEL_INC        1   //< 
#define CA_SEL_DEC        2   //< 

#define CA_TYPE_PID       0   //< 
#define CA_TYPE_FUZZY     1   //< 
#define CA_TYPE_NORMAL    2   //< 

#define FuzzyIDPredefined(id) ((const s16*)id)
//#define CAP_SatTemp       0   // 
#define CAP_TdHigh1        0   // 
#define CAP_IOVL1          1   // 
//#define LEV_SH            3   // 
//#define LEV_PsHigh        4   // 
//#define LEV_TdHigh        5   // 
//#define LEV_SC            6   // 

#define ErrHistoryBufferSize(delay) delay+2

#endif

