#ifndef SENSORS_H
#define SENSORS_H

#include "mytypedefine.h"

#define SNS_COUNT 10
#define AvePoint 0
#define BubPoint 1
#define DewPoint 2

typedef struct
{
  u8  num;
  s16 DataVal;
  s16 s16LastDataVal;
  u16 TimeCnt;
  u16 FinalADVal;
  u16 SamplADVal;
  //u8  FailureFlg:1;
  u8  FailureFlg; 
  //u8  Type:3;
  u8  Type; 
  
  u8 isReplaceEn;
  u8 WarnFlg;
  u8 isRev; 
} TSensor;

extern TSensor Sensors[SNS_COUNT];
extern void SENSOR_Run(void);
extern void SENSOR_Init(/*TSensor * const SENSORx, const u16 failure_set_time, const u16 failure_clr_time*/);
extern void SensorRun(TSensor * SENSORx);
void TSensorReplace(void);

#define SNSIDX_Td       0

#if 0 
//#define SNSIDX_Tcm    1  
//#define SNSIDX_Tdef   2  
//#define SNSIDX_Tdef   1  
#define SNSIDX_TidrDef  1  
#define SNSIDX_Tcm      2  

#define SNSIDX_Ts       3
#define SNSIDX_Tao      4

//#define SNSIDX_Tin    5 
#define SNSIDX_Tindoor  5

//#define SNSIDX_Tout       6     
#define SNSIDX_TidrFanout   6 

//#define SNSIDX_Tliq   7 
#define SNSIDX_TidrEm   7 

#define SNSIDX_Pd       8
#define SNSIDX_Ps       9
#endif

#define SNSIDX_TH1  0
#define SNSIDX_TH2  1
#define SNSIDX_TH3  2
#define SNSIDX_TH4  3
#define SNSIDX_TH5  4
#define SNSIDX_TH6  5
#define SNSIDX_TH7  6
#define SNSIDX_TH8  7
#define SNSIDX_TH9  8
#define SNSIDX_TH10 9

#if 0 
#define SNS_Td       Sensors[SNSIDX_Td]
#define SNS_Tcm      Sensors[SNSIDX_Tcm]
//#define SNS_Tdef   Sensors[SNSIDX_Tdef] 
#define SNS_TidrDef  Sensors[SNSIDX_TidrDef] 

#define SNS_Ts       Sensors[SNSIDX_Ts]
#define SNS_Tao      Sensors[SNSIDX_Tao]

//#define SNS_Tin    Sensors[SNSIDX_Tin]  
#define SNS_Tindoor  Sensors[SNSIDX_Tindoor] 

//#define SNS_Tout       Sensors[SNSIDX_Tout] 
#define SNS_TidrFanout   Sensors[SNSIDX_TidrFanout] 

//#define SNS_Tliq   Sensors[SNSIDX_Tliq]  
#define SNS_TidrEm   Sensors[SNSIDX_TidrEm] 

#define SNS_Pd       Sensors[SNSIDX_Pd]
#define SNS_Ttank    Sensors[SNSIDX_Pd]

#define SNS_Ps       Sensors[SNSIDX_Ps]
#endif

#define SNS_ToutDef      Sensors[SNSIDX_TH1]
//#define SNS_TidrDef    Sensors[SNSIDX_TH2] 
#define SNS_Tcm          Sensors[SNSIDX_TH2] //可选,0
#define SNS_Td           Sensors[SNSIDX_TH3] 
#define SNS_Ts           Sensors[SNSIDX_TH4]
#define SNS_Tindoor      Sensors[SNSIDX_TH5]
#define SNS_Tao          Sensors[SNSIDX_TH6]
#define SNS_TidrFanout   Sensors[SNSIDX_TH7] //可选,0
#define SNS_TidrEm       Sensors[SNSIDX_TH8] //可选,0
#define SNS_Ps           Sensors[SNSIDX_TH9]
#define SNS_Pd           Sensors[SNSIDX_TH10]

//#define MyTdef     Sensors[SNSIDX_Tdef].DataVal 
//#define MyTidrDef  SNS_TidrDef.DataVal 
#define MyToutDef    SNS_ToutDef.DataVal 
#define MyTcm        SNS_Tcm.DataVal
#define MyTd         SNS_Td.DataVal
#define MyTs         SNS_Ts.DataVal
//#define MyTei      Sensors[SNSIDX_Tin].DataVal 
#define MyTindoor    SNS_Tindoor.DataVal 
#define MyTao        SNS_Tao.DataVal
//#define MyTeo      Sensors[SNSIDX_Tout].DataVal  
#define MyTidrFanout SNS_TidrFanout.DataVal  
//#define MyTliq     Sensors[SNSIDX_Tliq].DataVal
#define MyTidrEm     SNS_TidrEm.DataVal  
#define MyPs         SNS_Ps.DataVal
#define MyPd         SNS_Pd.DataVal
#define MyTtank      SNS_Pd.DataVal

//extern s16 MyPd;
extern s16 MyPd_t;
extern s16 MyPs_t;

#endif

