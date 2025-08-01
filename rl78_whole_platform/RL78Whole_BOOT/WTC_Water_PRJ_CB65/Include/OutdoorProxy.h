/******************** (C) COPYRIGHT ********************************************
* File Name          : OutdoorProxy.h
* Author             : Henry.feng
* Version            : V1.0.0
* Date               : 2011-08-17
* Description        :  
********************************************************************************/
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef OUTDOORPROXY_INCLUDE_H
#define OUTDOORPROXY_INCLUDE_H

#ifndef OUTDOORPROXY_GLOBAL
#define OUTDOOR_EXT extern
#else
#define OUTDOOR_EXT
#endif

#include "mytypedefine.h"
#include "CHINVCompDriver.h"


typedef enum{
  TYP_MS_BRDCST1_IU_A0H   = 0xA0,  //线控器同步广播帧A0
  TYP_MS_BRDCST1_IU_A1H   = 0xA1,  //主设备广播1室内机 0
  TYP_MS_BRDCST2_IU_A2H   = 0xA2,  //主设备广播2室内机 0

  TYP_MS_BRDCST1_OU_A5H   = 0xA5,  //主设备广播1室外机 0
  TYP_MS_BRDCST2_OU_A6H   = 0xA6,  //主设备广播2室外机 0

  TYP_MS_BRDCST_ALL_AFH   = 0xAF,
  TYP_MS_UNICAST_SL_55H   = 0x55,  //主设备对从设备点播 0
  TYP_MS_UNICAST_OU_56H   = 0x56,  //主设备对室外机控制点播 0

  TYP_IU_ECHO1_01H        = 0x01,  //室内机应答1
  TYP_IU_ECHO2_02H        = 0x02,  //室内机应答2

  TYP_OU_ECHO1_11H        = 0x11,  //室外机应答1
  TYP_OU_ECHO2_12H        = 0x12,  //室外机应答2

  TYP_CU_ECHO1_31H        = 0x31,  //集中转接板(集中开关、周定时、PC)应答帧 0
  TYP_PC_ECHO1_CAH        = 0xCA,  //PC辅助测试帧 0
  
  TYP_EE_ECHO1_03H        = 0x03,  //EEPROM数据回复帧 0
  TYP_EE_ECHO1_B3H        = 0xB3,  //查询EEPROM帧 0
  TYP_EE_ECHO1_B6H        = 0xB6,  //设定EEPROM帧 0
  TYP_EE_ECHO1_B8H        = 0xB8,  //加载默认EEPROM帧 0
  
  TYP_CU_UnLock_C8H       = 0xC8,  //解密数据包 0
  TYPE_MS_PAUSE_CBH       = 0xCB,  //主设备暂停 0
  
  TYP_CC_ECHO1_C1H        = 0xC1,  //指令帧1
  TYP_CC_ECHO2_C2H        = 0xC2,  //指令帧2
  
  TYP_PCB_TEST_58H        = 0x58,  //PCB测试帧 0
} PCComFrameType;

typedef enum{
  ParaOD_Component_INV1      = 1000,
  ParaOD_Component_INV2      = 1001,
  ParaOD_Component_INV3      = 1002,
  ParaOD_Component_INV4      = 1003,
  ParaOD_Component_COMP1     = 1004,
  ParaOD_Component_COMP2     = 1005,
  ParaOD_Component_COMP3     = 1006,
  ParaOD_Component_COMP4     = 1007,
  ParaOD_Component_FAN1      = 1008,
  ParaOD_Component_FAN2      = 1009,
  ParaOD_Component_LEVA1       = 1010,
  ParaOD_Component_LEVA2       = 1011,
  ParaOD_Component_LEVB        = 1012,
  ParaOD_Component_RSVRVD_1013 = 1013,
  ParaOD_Component_RSVRVD_1014 = 1014,
  ParaOD_Component_SV0       = 1015,
  ParaOD_Component_SV1       = 1016,
  ParaOD_Component_SV2       = 1017,
  ParaOD_Component_SV3       = 1018,
  ParaOD_Component_SV4       = 1019,
  ParaOD_Component_SV5       = 1020,
  ParaOD_Component_SV6       = 1021,
  ParaOD_Component_SV7       = 1022,
  ParaOD_Component_SV8       = 1023,
  ParaOD_Component_SV9       = 1024,
  ParaOD_Component_SV10      = 1025,
  ParaOD_Component_SV11      = 1026,
  ParaOD_Component_SV12      = 1027,
  ParaOD_Component_SV13      = 1028,
  ParaOD_Component_SV14      = 1029,
  ParaOD_Component_SV15      = 1030,
  ParaOD_Component_CHI       = 1031,
  ParaOD_Component_CH1       = 1032,
  ParaOD_Component_CH2       = 1033,
  ParaOD_Component_CHA       = 1034,
  ParaOD_Component_OILRET    = 1035,
  ParaOD_Component_DEFST     = 1036,

  ParaOD_Component_CancelAll = 1999,
} T0xCAParaID;      

typedef enum
{
  USE_INVCOMP = 0,
  USE_FIXCOMP = 1,
} CompType;

typedef enum
{
  USE_PD,
  USE_PS,
  USE_TCM,
  USE_TDEF,
} PdType;

typedef enum
{
  WV4_ON_HEAT = 1, 
  WV4_OFF_HEAT = 0, 
} WV4Type;

typedef enum
{
  R410a,
  R32,
} RefrigerantType;

typedef enum
{
  USE_HEATWATER,
  NOUSE_HEATWATER
} HeatWaterType;

typedef enum
{
  NOTSURE = 0,
  SEPARATE = 1, 
  ENTIRETY = 2,
} eWaterModulerType;

typedef enum
{
  DCFAN = 0,
  ACFAN = 1
} FanType;

enum 
{
  Capacity2HP  = 2,
  Capacity3HP  = 3,
  Capacity5HP  = 5,
  Capacity6HP  = 6,
};

typedef struct
{
  u8 Hp;
  u8 IsTrple;   
  u8 IsAcDblFan;
  FanType FanType;
  WV4Type WV4Type;
  PdType   PdType;
  PdType   PsType;
  CompType CompType;
  RefrigerantType RefrigerantType;
  HeatWaterType HeatWaterType;
  eWaterModulerType WaterModulerType;
} OutdoorType;


OUTDOOR_EXT s16 FormalPs;
OUTDOOR_EXT u8 PsState;
OUTDOOR_EXT u8 DisableOffForDfrst;  //OK
OUTDOOR_EXT u8 HEAT_DEF_REQ_MS; 
OUTDOOR_EXT u8 ParamRecover;
OUTDOOR_EXT u8 OILRET_REQ_MS;
OUTDOOR_EXT OutdoorType OutdoorAttribute;
OUTDOOR_EXT void OutdoorAttributeInit(void);
OUTDOOR_EXT u32 INVOnOffTime;
OUTDOOR_EXT u8 WV4Cmd;
OUTDOOR_EXT void OutdoorInfoGather(void);
OUTDOOR_EXT void UnpackCC_ECHO1_C1H(const u8 *pBuf);
OUTDOOR_EXT u8 PackOU_ECHO2_12H(u8 *pBuf, const u8 slid, const u8 ParStartAddr, const u8 ParCnt) ;   //打包-室外机应答2
OUTDOOR_EXT u8 PackMS_BRDCST1_OU_A5H(u8 *pBuf);  //打包-主设备广播1室外机,返回帧长度 0
OUTDOOR_EXT u8 PackECHO_EE_03H(u8 *pBuf);      //打包-EE ECHO
OUTDOOR_EXT void UnPackEE_ECHO1_B3H(const u8 *pBuf);   //解包,回复EEPROM数据 0
OUTDOOR_EXT void UnPackEE_ECHO1_B6H(const u8 *pBuf);   //解包,接收来自EEPROM的数据帧 0
OUTDOOR_EXT void UnpackPC_ECHO1_CAH(const u8 *pBuf);   //PC辅助测试帧 0
OUTDOOR_EXT void UnpackCC_ECHO2_C2H(const u8 *pBuf);   
OUTDOOR_EXT u8 PackTYP_MS_UNICAST_SL_55H(u8 *pBuf, const u8 slid); //打包-主设备对从设备点播,返回帧长度 0
unsigned char CheckPasswordData(unsigned char idx,unsigned char Data);
extern u8 ManucontralState;

#endif

