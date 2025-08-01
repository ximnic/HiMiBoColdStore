#ifndef CH_INVCOMP_DRIVER_H
#define CH_INVCOMP_DRIVER_H

#include "mytypedefine.h"
#include "Executor.h"
#include "ResourceMap.h"
#include "SerialDll1.h"
//#include "OutdoorProxy.h"

typedef enum
{
  INV_INIT,
  INV_NORMAL,
  INV_MIDDLE,
  INV_FAST,
  INV_MID_FAST,
  INV_DEFROST,
  INV_HIGH,
} InvSPEED;

typedef union
{
  u8 Byte[3];
  struct
  {
    u8 IpmVoltageLow: 1;        //直流母线电压过低    36
    u8 IpmVoltageHigh: 1;       //直流母线电压过高    36
    u8 CT1_Err: 1;              //驱动调试数据---改成交流输入电流保护 H7
    u8 IpmErr: 1;               //IPM模块异常     31
    u8 PFC_Err: 1;              //驱动调试数据---改成PFC异常          51
    u8 CompUpFail: 1;           //压缩机启动失败     34
    u8 IpmxxErr: 1;             //压缩机欠相       36
    u8 IpmRstErr: 1;            //驱动模块复位      33

    u8 IpmCurrentErr: 1;        //压缩机电流过流     35
    u8 PFC_TempHigh: 1;         //驱动调试数据----改成PFC模块温度过高     52
    u8 IpmCurrentCheckErr: 1;   //电流检测电路故障    35
    u8 IpmLoseStepErr: 1;       //失步          34
    u8 PFC_SensorErr: 1;        //驱动调试数据---改成PFC模块温度传感器故障   53
    u8 ComErr: 1;               //通讯故障0
    u8 IpmTempHighErr: 1;       //IPM模块温度过高   39
    u8 IpmTempAdcErr: 1;        //IPM模块温度传感器故障  37

    u8 EepromError: 1;          //预留----EEPROM故障0
    u8 BattError: 1;            //充电回路故障0
    u8 IpmTDriveErr3: 1;        //驱动调试数据0
    u8 AcVoltageErr: 1;         //交流输入电压异常    36
    u8 IpmTDriveErr: 1;         //驱动调试数据0
    u8 Reserved13: 1;           //预留0
    u8 Reserved14: 1;           //模块电流高,限制频率0
    u8 Reserved15: 1;           //模块电压高,限制频率0
  } Flag;
} TCompError;

typedef struct
{
  ExecutorDerived;
  u8  StartAllowed;
  u8  UpSpeed;
  u8  DownSpeed;
  u8  PFC_cmd;
  s16 Speed_Com;
  u16 MinRPS;
  u16 MaxRPS;

  TCompError Error;         //<压机故障标志 0
  u8 ErrorRecord;           //压缩机故障,反馈到监控软件上 0
  u8  PowerType;            //电源类型 0
  u8  PFC_State;            //PFC状态 0
  u8  RpsLimitorDownState;  //限频状态 0
  u8  RpsLimitorDownType;   //限频类型 0

  u16 DCCurrent;            //<压机母线电流,0.1A
  u16 ACCurrent;
  u16 DCVoltage;            //<压机母线电压,0.1A
  u16 ACVoltage;            //<压机输入电压,0.1V
  s16 Tempture;             //模块温度 0
} TINVComp;

typedef struct
{
  ExecutorDerived1;
  u8 Error;
} TDCFan;

extern TDCFan DCFan1;
extern TDCFan DCFan2;
extern TDCFan IdrFan1; 
extern TDCFan IdrFan2; 

//查询当前压缩机升频速率 0
extern InvSPEED GetCompIncSpeed(void);
//查询当前压缩机降频速率 0
extern InvSPEED GetCompDecSpeed(void);
//设置压缩机升频速率 0
extern void SetCompIncSpeed(InvSPEED speed);
//设置压缩机降频速率 0
extern void SetCompDecSpeed(InvSPEED speed);
extern u8 IsInvCompHoldOrFallProtect(void);

extern void TDCFanInit(void);
extern void SetDCFan2Level(u8 level);
extern void SetDCFan1Level(u8 level);
extern u8 GetDCFan1Level(void);
extern u8 GetDCFan2Level(void);

extern TINVComp INVComp;
extern TSerDllData INVCompCom;
extern u8 INVCompComNotOK;

#define INVComp_GetCommVal(obj)     (obj)->Speed_Com
#define INVComp_SetCommVal(obj,val) (obj)->Speed_Com = (val)
#define INVComp_IncCommVal(obj,val) (obj)->Speed_Com += (s16)(val)

//频率通信处理 0
extern void INVCompCom_Run(void);

#endif


