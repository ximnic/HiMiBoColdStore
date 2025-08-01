#ifndef EE_VALUE1_H
#define EE_VALUE1_H

#include "mytypedefine.h"

typedef struct
{
  u8 Bit0 : 1;
  u8 Bit1 : 1;
  u8 Bit2 : 1;
  u8 Bit3 : 1;
  u8 Bit4 : 1;
  u8 Reserved : 3;
} IdxType;


typedef struct
{
  u16 StartIdx;
  u16 ReadingIdx;
  u16 Cnt;
  u8  SendReq;
  u8  Source;
} eepTcbType;

extern eepTcbType EepTCB;
extern eepTcbType IdrEepTCB;

typedef struct
{
  //启动/停机 0
  /* s8, orig,Leo */ u8 HeatTeoStartTemprDiff;     //0制热出水启动温度  0
  /* s8, orig,Leo */ u8 HeatTeiStartTemprDiff;     //1制热回水启动温度  0
  /* s8, orig,Leo */ u8 CoolTeiStartTemprDiff;     //2制冷回水启动温度 0
  /* s8, orig,Leo */ u8 HeatWaterStartTemprDiff;   //3热水启动温度  0
  /* s8, orig,Leo */ u8 CoolHeatStopTemprDiff;     //4制冷制热停机温差  0
  /* s8, orig,Leo */ u8 HeatWaterStopTemprDiff;    //5热水停机温差  0
  // 空调到温停机模式  0
  u8 rev6;
  u8 ShutOffMode;         //6 到温停机模式  0-到温停机/ 1-智能模式  /2-到温保持 0
  /* s8, orig,Leo */ u8 ShutOffTempr;        //7 智能模式 设定温度0
  u8 ModeTypeSelect;      //8 制冷、制热、制冷&制热 0
  u8 RunMode;             //9 是否静音模式 0

  //功能性  0
  u8 HeatInOutWaterSelect;          //10 出回水温度选择 0
  u8 PumpStopType;                  //11 水泵到温停机类型 0
  u8 PumpStopMini;                  //12 水泵间歇模式停机保持时间 0
  u8 COPTestIdx;                    //13 能效测试是否启用 0
  u8 WaterFlowCheckDelayMin;        //14水流开关延时 0
  u8 FpSwEnable;                    //15风盘使能 0
  u8 CompOverloadCheckEn;           //16压缩机过载使能 0
  u8 IsEvi;                         //17
  /* s8, orig,Leo */ u8 CoolTwoi_DiffHigh;             //18
  /* s8, orig,Leo */ u8 HeatTwoi_DiffHigh;             //19
  u8 HeaterEnable;                  //20水路辅热使能 0
  u8 HeatStartTempr;                //21制热水路启动Tao
  u8 WaterHeaterEnable;             //22制热水使能 0
  /* s8, orig,Leo */ u8 WaterSterilizedTempr;          //23制热水杀菌温度 0
  u8 WaterSterilizedPeriod;         //24制热水杀菌周期 0
  u8 WaterSterilizedKeepMin;        //25制热水杀菌保持时间  0
  u8 IsAutoRestart;                 //26自动设定温度使能 0
  u8 HeatSetTemprType;              //27制热设定温度类型 (0:低温, 1:高温)0
  u8 HeatSetTemprIdx;               //28制热曲线索引(0:自定义, 1~8 对应表格1~8)0
  u8 CoolSetTemprType;              //29制冷设定温度类型 (0:低温, 1:高温)0
  u8 CoolSetTemprIdx;               //30制冷曲线索引(0:自定义, 1~8 对应表格1~8)0
  u8 DcPumpCoolRunTarget;           //31直流水泵制冷目标值 0
  u8 DcPumpHeatRunTarget;           //32直流水泵制热目标值 0
  u8 DcPumpStartupPercent;          //33直流水泵启动阶段百分比 0
  u8 DcPumpDeforstPercent;          //34直流水泵化霜阶段百分比 0
  u8 DcPumpOilRetPercent;           //35直流水泵回油阶段百分比 0
  u8 DcPumpStandbyPercent;          //36直流水泵待机阶段百分比 0
  u8 DcPumpMaxPercent;              //37直流水泵最大百分比 0
  u8 DcPumpMinPercent;              //38直流水泵最小百分比 00
  u8 DcPumpStopPercent;             //39
  //u8 OpenSeevTao;                 //40
  u8 DcPumpEnableUseShow;           //40
  
  /* orig,Leo
  u8 EepVersion;                    //41
  u16 CheckSum;                     //42,43
  */

  u8 TmrINVTotalOnDefSet; //41,蒸发器除霜,压缩机运行累计超过45分钟(可调),append,Leo
  u8 DefA_1_TeSet;        //42,蒸发器除霜,蒸发温度Te(由低压压力换算)≤-3度(可调),(实际应用-10),append,Leo
  u8 CoolDefrostReadyRps; //43,append,Leo
  u8 CoolDefrostRps;      //44,append,Leo
  u8 CoolDefrostMEEVPls;  //45,append,Leo
  u8 CoolDefrostExitTdef; //46,append,Leo
  u8 CoolDefrostEndTime; //47,append,Leo
  u8 rev48; //48,append,Leo
  u8 rev49; //49,append,Leo
  u8 rev50; //50,append,Leo

  //append,Leo
  u8 EepVersion;                      //51
  u16 CheckSum;                       //52,53
} E2Param_t;

typedef union
{
  E2Param_t IndoorParamValue;
  //u8 IndoorParamBuf[44]; //orig,Leo
  u8 IndoorParamBuf[55]; //append,Leo
//}   E2Param_u; //orig,Leo
}   E2Param_u_old; //append,Leo

typedef struct
{
  //启动/停机 0
  /* s8, orig,Leo */ u8 HeatTeoStartTemprDiff;     //0制热出水启动温度  0
  /* s8, orig,Leo */ u8 HeatTeiStartTemprDiff;     //1制热回水启动温度  0
  /* s8, orig,Leo */ u8 CoolTeiStartTemprDiff;     //2制冷回水启动温度 0
  /* s8, orig,Leo */ u8 HeatWaterStartTemprDiff;   //3热水启动温度  0
  /* s8, orig,Leo */ u8 CoolHeatStopTemprDiff;     //4制冷制热停机温差  0
  /* s8, orig,Leo */ u8 HeatWaterStopTemprDiff;    //5热水停机温差  0
  // 空调到温停机模式  0
  u8 ShutOffMode;         //6 到温停机模式  0-到温停机/ 1-智能模式  /2-到温保持 0
  /* s8, orig,Leo */ u8 ShutOffTempr;        //7 智能模式 设定温度0
  u8 ModeTypeSelect;      //8 制冷、制热、制冷&制热 0
  u8 RunMode;             //9 是否静音模式 0

  //功能性  0
  u8 HeatInOutWaterSelect;          //10 出回水温度选择 0
  u8 PumpStopType;                  //11 水泵到温停机类型 0
  u8 PumpStopMini;                  //12 水泵间歇模式停机保持时间 0
  u8 COPTestIdx;                    //13 能效测试是否启用 0
  u8 WaterFlowCheckDelayMin;        //14水流开关延时 0
  u8 FpSwEnable;                    //15风盘使能 0
  u8 CompOverloadCheckEn;           //16压缩机过载使能 0
  u8 IsEvi;                         //17
  /* s8, orig,Leo */ u8 CoolTwoi_DiffHigh;             //18
  /* s8, orig,Leo */ u8 HeatTwoi_DiffHigh;             //19
  u8 HeaterEnable;                  //20水路辅热使能 0
  u8 HeatStartTempr;                //21制热水路启动Tao
  u8 WaterHeaterEnable;             //22制热水使能 0
  /* s8, orig,Leo */ u8 WaterSterilizedTempr;          //23制热水杀菌温度 0
  u8 WaterSterilizedPeriod;         //24制热水杀菌周期 0
  u8 WaterSterilizedKeepMin;        //25制热水杀菌保持时间  0
  u8 IsAutoRestart;                 //26自动设定温度使能 0
  u8 HeatSetTemprType;              //27制热设定温度类型 (0:低温, 1:高温)0
  u8 HeatSetTemprIdx;               //28制热曲线索引(0:自定义, 1~8 对应表格1~8)0
  u8 CoolSetTemprType;              //29制冷设定温度类型 (0:低温, 1:高温)0
  u8 CoolSetTemprIdx;               //30制冷曲线索引(0:自定义, 1~8 对应表格1~8)0
  u8 DcPumpCoolRunTarget;           //31直流水泵制冷目标值 0
  u8 DcPumpHeatRunTarget;           //32直流水泵制热目标值 0
  u8 DcPumpStartupPercent;          //33直流水泵启动阶段百分比 0
  u8 DcPumpDeforstPercent;          //34直流水泵化霜阶段百分比 0
  u8 DcPumpOilRetPercent;           //35直流水泵回油阶段百分比 0
  u8 DcPumpStandbyPercent;          //36直流水泵待机阶段百分比 0
  u8 DcPumpMaxPercent;              //37直流水泵最大百分比 0
  u8 DcPumpMinPercent;              //38直流水泵最小百分比 00
  u8 DcPumpStopPercent;             //39
  //u8 OpenSeevTao;                 //40
  u8 DcPumpEnableUseShow;           //40
  
  /* orig,Leo
  u8 EepVersion;                    //41
  u16 CheckSum;                     //42,43
  */

  u8 TmrINVTotalOnDefSet; //41,蒸发器除霜,压缩机运行累计超过45分钟(可调),append,Leo
  u8 DefA_1_TeSet;        //42,蒸发器除霜,蒸发温度Te(由低压压力换算)≤-3度(可调),(实际应用-10),append,Leo
  u8 CoolDefrostReadyRps; //43,append,Leo
  u8 CoolDefrostRps;      //44,append,Leo
  u8 CoolDefrostMEEVPls;  //45,append,Leo
  u8 CoolDefrostExitTdef; //46,append,Leo
  u8 CoolDefrostEndTime; //47,append,Leo
  u8 rev48; //48,append,Leo
  u8 rev49; //49,append,Leo
  u8 rev50; //50,append,Leo
  u8 rev51; //51,append,Leo
  u8 rev52; //52,append,Leo
  u8 rev53; //53,append,Leo
  u8 rev54; //54,append,Leo
  u8 rev55; //55,append,Leo
  u8 rev56; //56,append,Leo

  //append,Leo
  u8 EepVersion;                      //57
  u16 CheckSum;                       //58,59
//} E2Param_t; //orig,Leo
} E2Param_type; //orig,Leo


typedef union
{
  E2Param_type IndoorParamValue;
  //u8 IndoorParamBuf[44]; //orig,Leo
  //u8 IndoorParamBuf[55]; //append,Leo
  u8 IndoorParamBuf[60]; //append,Leo
//}   E2Param_u; //orig,Leo
}   E2Param_u_t; //append,Leo


extern union EeType
{
  struct
  {
    u16 EepromVersion;    //eeprom Version 0-1
    u8  Flag[4];          //"htpp" 2-5
    u8  HP;               //外机HP 6

    u8  StandbyHour;    //机组首次上电保持小时数 默认6小时 7
    //压缩机正常运行各转速范围  0
    u8  CoolMaxRps;     //0度制冷压机最大频率  8
    u8  CoolMinRps;     //0度制冷压机最小频率  9
    u8  HeatPmvMul;     //制冷静音最大频率     10
    u8  HeatMaxRps;     //0制热压机最大频率    11
    u8  HeatMinRps;     //0制热压机最小频率    12
    u8  HeatPmvDiv;     //制热静音最大频率     13

    //调频点 ——共选两路 0
    u8  CompJumpRpsMax[4];   //14-17
    u8  CompJumpRpsMin[4];   //18-21

    u8  LimitVolt;           //限频低电压   22
    u8  LimetVoltRps;        //低电压限最高频   23;

    //制冷启动相关 0
    u8 CoolSoftRps;           //制冷软启动频率,单位rps   24
    u8 CoolSoftPls;           //制冷软启动基准开度        25
    u8 CoolSoftRunSec;        //制冷软启动运行时间        26

    //制热启动相关 0
    u8 HeatSoftRps;           //制热软启动频率,单位rps   27
    u8 HeatSoftPls;           //制热软启动基准开度        28
    u8 HeatSoftRunSec;        //制热软启动运行时间        29

    //初始计算相关 0
    u8 HeatSoftPls1;        //制热软启动开度1     30
    u8 HeatSoftPls2;        //制热软启动开度2     31

    //关机相关 0
    u8 InvOffRps;           //关机保持频率   32
    u8 InvOffKeepSec;       //关机保持时间   33

    //通常运行相关 0
    s8 WaterOutCorrect;     //出水温度校正/℃  34
    s8 WaterInCorrect;      //回水温度校正/℃  35
    u8 CoolCtrlPeriod;      //制冷运行周期/s  36
    u8 HeatCtrlPeriod;      //制热运行周期/s  37
    //通常制冷EEV控制相关 0
    u8 CoolEEVMinPls[2];    //制冷通常EEV最小开度  38-39
    u8 HeatSoftPls3;        //制热主EEV初始开度  40
    u8 CoolEEVShsTargetForPs; //制冷EEV目标(压力)吸气过热度  41
    u8 CoolEEVShsMax;       //制冷主EEV的SHS目标范围Max  42
    u8 CoolEEVInitTarget;   //制冷EEV初始目标过热度   43
    s8 CoolEEVKdCrct[4];    //制冷Kd修正 + 10  44-45
    u8 CoolEEVCtrlPeriod;   //制冷EEV调节周期/s 46

    //通常制热EEV控制相关 0
    u8 HeatEEVMinPls[4];          //制热通常EEV最小开度  51-52
    u8 StartupMinPls;             //制热EEV补偿开度  53
    s8 HeatShsHeatingForPs[3];    //制热目标过热度A组 InvRps  > 65  54-56
    s8 HeatShsHeatingForTdef[3];  //制热目标过热度B组 InvRps ≤ 65  57-59
    u8 HeatEEVCtrlPeriod;         //制热EEV调节周期  60
    u8 EEVOffPLS;                 //制冷制热关机,故障停机EEV开度 * 2  61
    u8 HeatOdrPmvMin;             //制热Td过低一定控制的Td目标值 62
    u8 HeatOdrPmvMax;             //制热Td过高一定控制的Td目标值 63

    //制冷SEEV调节相关 0
    u8 HeatSeevMaxPls3;     //Td > 100 PLS 64
    u8 HeatSeevMaxPls2;     //Td > 90 PLS  65

    //制热SEEV调节相关 0
    u8 HeatSeevStardPls;    //制热SEEV初始调节  66
    s8 HeatSeevStartTd;     //制热过冷电子膨胀阀Td运行开始条件/℃  67
    s8 HeatSeevStopTd;      //制热过冷电子膨胀阀Td运行结束条件/℃  68
    u8 HeatSeevMaxPls1;     //Td > 80 PLS  69
    s8 HeatSeevTdTarget;    //制热SEEV Td过高控制目标值  70
    u8 HeatSeevTdMin;       //制热SEEV Td过高最小开度--71  71
    u8 HeatSeevCtrlPeriod;  //制热SEEV调节周期  72

    //风机相关 0
    u8 UpFanSpeed[10];                  //上风机档位对应的风速   73-82
    u8 DownFanSpeed[10];                //下风机档位对应的风速   83-92
    u8 CoolStartupFan[3];               //制冷软启动对应风速     93-95
    u8 HeatStartupFan[2];               //制热软启动对应风速     96-97

    //u8 TeoHighTemp;                     //出水温度过高保护点  98, orig,Leo
    u8 TidrHighTempr;                     //库温过高保护点  98, append,Leo

    s8 CoolFanUpPd[4];                  //制冷风速上升Pd调整点   99-102
    s8 CoolFanDownPd[3];                //制冷风速下降Pd调整点   103-105
    u8 UseColdStart;                    //106

    s8 CoolFanUpTcm[4];                 //制冷风速上升Tcm调整点  107-110
    s8 CoolFanDownTcm[4];               //制冷风速下降Tcm调整点  111-114

    //s8 HeatFanUpSH[4];         //制热风机SH上升调整点,未使用  115-118
    //s8 HeatFanDownSH[3];       //制热风机SH下降调整点,未使用122  119-121
    s8 NoUseData[3];
    u8 PressureHighSize;         // 高压量程 118
    u8 PressureLowSize;          //低压传感器最大量程 119
    u8 UsePressureHigh;          //选配使用高压传感器 120
    u8 UsePressureLow;           //选配使用低压传感器 121

    s8 HeatFanTdefCdt;           //制热风机从1-0档Tdef条件       122
    u8 FanSpeedKeepSec;          //风速停留时间/s   123

    //回油相关 0
    u8  OilReturnActiveRps;   //回油激活频率   124
    u16 OilReturnEntryMinute; //回油持续时间   125-126
    u8  OilReturnTimeClrRps;  //回油时间清除压缩机最小运行频率  127
    u8  OilReturnTimeClrMin;  //回油清除压缩机最小连续运行时间 128
    u8  OilReturnReadyRps;    //回油准备进入频率  129

    u8  CoolOilRetRps;        //制冷回油频率   130
    u8  CoolOilEEVPls;        //制冷回油EEV开度  131
    s8  CoolOilQutTd;         //制冷回油退出Td温度 132
    s8  CoolOilQutTcm;        //制冷回油退出Tcm  133
    s8  CoolOilQutPd;         //制冷回油退出Pd   134
    u8  CoolOilKeepMinMin;    //制冷回油最短持续时间/Min 135
    u8  CoolOilKeepMinMax;    //制冷回油最长持续时间/Min 136

    u8  HeatOilRetRps;        //制热回油频率  137
    u8  HeatOilEEVPls;        //制热回油EEV开度 138
    s8  HeatOilQutTd;         //制热回油退出Td温度 139
    s8  HeatOilQutTdef;       //制热回油退出Tdef+50 140
    u8  HeatOilKeepMinMin;    //制热回油最短持续时间/Min 141
    u8  HeatOilKeepMinMax;    //制热回油最长持续时间/Min 142

    //除霜相关 0
    u8 DefrostCdt1SumaryMin;  //除霜条件1累积运行时间/Min  143
    u8 DefrostCdt2SumaryMin;  //除霜条件2累积运行时间/Min  144
    //s8 DefrostJudgeC[2];    //除霜判断C值   145
    u8 DefrostIcmFanOff;      //除霜风机关闭电流条件 0
    s8 DefrostTcmFanOff;      //除霜风机关闭Tcm条件  0
    u8 DefrostIcmFanOn;       //除霜风机开启电流条件 146
    s8 DefrostTcmFanOn;       //除霜风机开启Tcm条件 147
    u8 DefrostEevPls;         //除霜电子膨胀阀开度  148
    u8 DefrostReadyRps;       //除霜准备进入频率   149
    u8 DefrostRps;            //除霜频率  150
    s8 DefrostQutTdef[2];     //除霜退出Tdef判断  151-152
    u8 DefrostCdt0SumaryMin;  //除霜条件0累积运行时间 153
    s8 DefrostEnterTdef;      //除霜最短运行时间 154
    u8 DefrostMinMax;         //除霜最长运行时间 155

    //系统保护相关 0
    s8 TdLmtTar;              //排气温度过高限频点  156
    s8 TdProtectTar;          //排气温度过高保护点  157
    u8 VoltLowProtectTar;     //低压过低保护值      158

    s8 CoolTdLowActiveTar;    //排气过低保护值制冷 159
    s8 HeatTdLowActiveTar;    //排气过低保护值制热 160

    s8 HeatTcmLmtTar;         //制热压缩机液管温度限频点 161
    s8 HeatTcmProtectTar;     //制热压缩机液管温度保护点 162
    s8 CoolTcmLmtTar;         //制冷压缩机Tcm限频点 163
    s8 CoolTcmProtectTar;     //制冷压缩机Tcm保护点 164

    u8 NouseData;               //166
    u8 Use_PreHeatTime;         //预热间隔时间小时 167
    u8 Use_PreHeatFun;          //是否使用预热功能   168

    s8 DefrostMode;             //定频压缩机排气温度过高保护 168
    u8 UpSpeed;                 //升频速度参数调整 169

    s8  InvTemprLmtTar;         //驱动模块温度限频点 169
    s8  InvTemprProtectTar;     //驱动模块温度保护点 170

    u8  CoolACAmpLimitTar;      //制冷压缩机输入测电流限频值 171
    u8  HeatACAmpLimitTar;      //制热压缩机输入测电流限频值 172
    u8  CoolACAmpProtectTar;    //制冷压缩机输入测电流保护值 173
    u8  HeatACAmpProtectTar;    //制热压缩机输入侧电流保护值 174

    u8  CoolInvAmpLimitTar;     //制冷压缩机电流限频值 175
    u8  HeatInvAmpLimitTar;     //制热压缩机电流限频值 176
    u8  CoolInvAmpProtectTar;   //制冷压缩机电流保护值 177
    u8  HeatInvAmpProtectTar;   //制热压缩机电流保护值 178

    s8  CoolPsLowLimitTar;      //制冷低压限频值 + 100  179
    s8  HeatPsLowLimitTar;      //制热低压限频值 + 100  180

    //COP测试相关 0
    u8 CoolCopRps[4];           //制冷COP 频率0
    u8 CoolCopEEV[4];           //制冷COP EEV
    u8 CoolCopSEEV[4];          //制冷COP SEEV

    u8 HeatCopRps[12];          //制热COP 频率0
    u8 HeatCopEEV[12];          //制热COP EEV
    u8 HeatCopSEEV[12];         //制热COP SEEV

    u8 HeatCopFanLevel[12];     //制热风机COP
    u8 password1;
    u8 password2;
    u8 LockDay;
    s8 HeatPsLowOffset;         //低压过低修正值 0
    s8 DschargeHighSet;         //电子膨胀阀开启条件 0
    u8 InvCompID;

    u8 HeatMinPls;              //制热最低开度0
    u8 Pls2Offset;              //预留  226-249

    u8 HeatINV_List[4][6];      //00制热频率表00
    u8 CoolINV_List[4][4];      //00制冷频率表00

    u8 HeatEEVOpenMax;          //00制热初开上限百分比0000
    u8 HeatEEVOpenMin;          //00制热初开下限百分比 00
    u8 HeatEEVPara[3];          //00制热初开放大系数0000
    u8 HeatEEVChangeTemp[2];    //00制热初开转换  000
    u8 HeatOnlyEEVRunPara;      //00关辅阀初开放大00
    u8 HeatSeevCanOpenTemp;     //00制热允许开辅阀环温  00

    u8 CoolEEVOpenMax;          //00制冷初开上限百分比0000
    u8 CoolEEVOpenMin;          //00制冷初开下限百分比 00
    u8 CoolEEVPara;             //00制冷初开放大00
    u8 CoolEEVOpenTao;          //00制冷初开趋势环00
    u8 Heat_INV_PowerFul_Add;   //00制热强劲模式频率增加比例00
    u8 Heat_INV_ECO_Reduce;     //00制热节能模式频率减少比例00
    u8 Cool_INV_PowerFul_Add;   //00制冷强劲模式频率增加比例00
    u8 Cool_INV_ECO_Reduce;     //00制冷节能模式频率减少比例00
    u16 ChkSum;                 //校验  250-251
  } Variables;
  u8 Array[254 + 57];
} E2Data;

typedef struct
{
  u8 PowerMem;
  u8 ModeIndex;
  u8 CoolTemprSetMem;
  u8 CoolModeSetMem;
  u8 Heat1TemprSetMem;
  u8 Heat1ModeSetMem;
  u8 Heat2TemprSetMem;
  u8 Heat2ModeSetMem;
  u8 TripleModeMem;
  u8 Reserved[6];
  u8 Version;
  u16 CheckSum;
} E2Data_t;

typedef union
{
  E2Data_t IndoorDataValue;
  u8 IndoorDataBuf[18];
} E2Data_u;

typedef struct
{
  //u8 Password1;
  //u8 Password2;
  //u8 LockDay;
  u8 Version;
  u16 LockHourRun;
  u16 CheckSum;
} E2Data_LockPassword;

typedef union
{
  E2Data_LockPassword LockData;
  E2Data_LockPassword LockData2;

  u8 LockDataBuf[10];
} E2Data_LockData;

typedef struct
{
  u8 Version;
  u8 Year;
  u8 Month;
  u8 Day;
  u8 Hour;
  u8 Minute;
  u16 CheckSum;

} E2Data_LineTimeRun;

typedef union
{
  E2Data_LineTimeRun E2_Date;
  E2Data_LineTimeRun E2_Date2;
  u8 LineTimeRunBuf[16];
} E2Data_PreHeatTimeRun;


typedef struct
{
  u16 StartAddr;
  u16 DataBlock;
  u16 writeSize;
  u8 *buf;
} EeAppTCB_t;

extern EeAppTCB_t ParamTCB;
extern union EeType E2Data;
//extern E2Param_u E2Param;
extern E2Param_u_t E2Param; //append,Leo
extern E2Data_u E2Data1;
extern u8 FalshParam;
extern E2Data_LockData  E2LockData;

extern E2Data_PreHeatTimeRun  E2Data_PreHeatTimeData;

extern void SaveParam(void);
extern void SaveE2Data(void);
extern void SaveE2Data1(void);
extern void RecoverParam(void);

extern u8 PCBEepromErr;
extern void InitE2Data(void);
extern void SavePreHeatTimeData(void);
extern void SaveLockData(void);

#endif

