/******************** (C) COPYRIGHT ********************************************
* File Name          : IndoorProxy.h
* Author             : Henry.feng
* Version            : V1.0.0
* Date               : 2011-08-17
* Description        :  
********************************************************************************/
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef INDOORPROXY_INCLUDE_H
#define INDOORPROXY_INCLUDE_H

#ifndef INDOORPROXY_GLOBAL
#define INDOOR_EXT extern
#else
#define INDOOR_EXT
#endif

#include "mytypedefine.h"

typedef enum
{
  //MDCMD_AUTO = 0, 
  MDCMD_COOL = 1,
  MDCMD_HEAT = 4,
  MDCMD_HEAT2 = 5,
} ModeCmdType;

typedef enum
{
  COOL_HEAT2_CMD = 0,
  COOL_CMD = 1,
  HEAT2_CMD = 2,
  AUTO_CMD = 3, 
  HEAT_CMD = 4,
  HEAT_HEAT2_CMD = 6,
  SPA_CMD = 7, 
} TrpleModeCmdType;

#define IDMAXCNT (1)  // 与室内机地址对应,[0]不使用0
#define ID_OFF_SEC  30

#define NoneForceCtlIDEXV ((u16)0x8000)

#define W_PER_HP     ((u16)2500) //1HP = 2500W

typedef struct
{
//-----通讯计数相关--------
  u16 _ComCnt;              //通讯计数  0
  FlagStatus  _Exist;       //这个很重要  0

//-----通讯内容from内机--------
  FlagStatus  _TurnOnCmd;   //开关机 0
  ///ModeCmdType _ColdStoreModeCmd;     
  ModeCmdType _ModeCmd;     //设定模式 0
  TrpleModeCmdType _TrpModeCmd; //三联供 0
  
  u8  _OldTurnOnCmd;
  ModeCmdType _OldModeCmd;
  s16 _OldTaiCmd;
  s16 _ThermoOffTempHeat;
  
  s16 _TaiCmd;                //设定温度 0
  
  s16 _TtankCmd;              //设定热水温度 0
  s16 _TaiCmdForDefrost;      //设定温度-ForDefrost
  s16 _Tai;
  
  //s16 _Tei;                 //细管温度/回水温度 0
  s16 _Tindoor;               //库内温度,0
  
  s16 _Teo;                   //粗管温度/出水温度  0
  s16 _Ttank;                 //水箱温度 0
  s16 _Tliq;                  //液管温度 0

  FlagStatus _DefrostSw;      //防冻低压开关 0
  FlagStatus _FanCoilSw;      //风盘联动开关 0
  FlagStatus _WaterFlowSw;    //水流开关 0
  FlagStatus _AntiFrostOrHighT; //防冻结/防过热 0
  
  //输出量0
  FlagStatus _Pump;          //水泵 00
  FlagStatus _WV2A;          //二通阀A 0
  FlagStatus _WV2B;          //二通阀B 0
  FlagStatus _Heater;        //电加热 0
  FlagStatus _WaterHeater;   //电加热 0
  FlagStatus _TerminalPump;  //末端水泵 0
  FlagStatus _IdrFan;        //内交流风机,0
  FlagStatus _DrainWaterHeat; //滴水排水电加热带,0
  
  //错误量记录 0
  FlagStatus _TeiErrFlg;
  FlagStatus _TeoErrFlg;
  FlagStatus _TtankErrFlg;
  FlagStatus _TliqErrFlg;
  FlagStatus _CommErr;
  
  //附属信息 0
  FlagStatus _WiFiFlg;
  FlagStatus _DefrostFlg;
  FlagStatus _OilRetFlg;
  FlagStatus _IsHeaterEnable;
  
  u8 _IUType;           //水利模块机型 0
  u8 _IUTerminal;       //水利模块末端类型 0
  
  u8 _ThermoOn; 
  u8 _Scode;    
  
  //内机故障 0
  u8 _ErrCode;
  u8 _XkErrCode;
  
  //内机版本号0
  u8 _SoftVer;
  
  ModeType _DVMode;     //驱动模式,驱动模式和运转模式的区别 0
  ModeType _OpMode;     //运转模式 0
} TIDS;

typedef struct
{
  TIDS IDs[IDMAXCNT];     // 与室内机地址对应,[0]不使用 0
} TINDOOR;

INDOOR_EXT TINDOOR IU;

INDOOR_EXT s16 TwiCorrect;
INDOOR_EXT s16 TwoCorrect;

INDOOR_EXT u8 IUctl_OilRetFlg;
INDOOR_EXT u8 LineCmdOnOff;
INDOOR_EXT FlagStatus DisableIUThermoOff;

void IndoorProxy_Run(void);
void MI_DeInitPara(TIDS * const pID);   //初始化室内机的参数为默认值 0
extern void IndoorInit(void);
extern void IndooorRun(void);
extern void UnPackIndoorCmdC1(u8* pBuf);

extern u8 IsIndoorOn(void);             //
extern u8 IsAllIndoorErrorAndOff(void);
extern void Unpack_ECHO1_01H(const u8 *pBuf);   //解包-室内机应答1
//extern void Unpack_ECHO2_02H(const u8 *pBuf);   //解包-室内机应答2
extern u8 PackIU_ECHO2_02H(u8 *pBuf, const u8 ID_id);    //打包-室内机应答2


extern void UnPackEE_IdrECHO1_B3H(const u8 *pBuf);
extern void UnPackEE_IdrECHO1_B6H(const u8 *pBuf);
extern u8 PackIdrECHO_EE_03H(u8 *pBuf) ;

#endif

