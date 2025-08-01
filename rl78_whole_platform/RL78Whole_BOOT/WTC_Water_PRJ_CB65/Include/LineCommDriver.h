#ifndef LINE_COMM_DRIVER_H
#define LINE_COMM_DRIVER_H

#include "mytypedefine.h"


#define RCV_LENGTH1  70
//#define SND_LENGTH1  100

typedef enum
{
  COM_IDLE1,
  COM_INIT1,
  REV1,
  PROCESS1,
  BEGINSEND1,
  SEND1
} commStatus;

typedef struct
{
  commStatus Status;
  u16 TimerMs;
  u8  TimerMsEn;
  u16 ErrCnt;
  u8  RcvCnt;
  u8 SndCnt;
  u8 RcvIdx;
  u8 SndIdx;
  u8* RcvBuf;
  u8* SendBuf;
  u8  Error;
} TLineComm;

typedef union           //
{
  u8 Para[16];          //
  struct  P_BYTE          //
  {               //
    //byte 0
    u8 bWithFanMode:1;      //
    u8 bWithCoolMode:1;     //
    u8 bWithHeatMode:1;     //
    u8 bWithDryMode:1;      //
    u8 bWithAutoMode:1;     //
    u8 FanSpeedType:3;      //
    
    //byte 1
    u8 bDispRoomTemp:1;     //
    u8 bWithAutoFan:1;      //
    u8 SleepType:2;       //
    u8 LRSwingType:2;     //
    u8 UDSwingType:2;       //
    
    //byte 2
    u8 bWithAirFresh:1;     
    u8 bPM25Disp:1;         
    u8 bHumDisp:1;          
    u8 bHumSet:1;           
    u8 bWithHumInc:1;   
    u8 bWithClean:1;        
    u8 bWithFangmei:1;      
    u8 bPTCCanSet:1;        
    
    //byte 3
    u8 ECOType:2;       
    u8 bCelsiusK:1;      
    u8 TempChange:1;        
    u8 HumSetStep:2;        
    u8 TempSetStep:2;       
    
    //byte 4
    u8 HeatMaxLimit:6;      
    u8 bDualTimer:1;        
    u8 bWithMasterSet:1;    
    
    //byte 5
    u8 CoolMinLimit:5;      
    u8 bWithHealth:1;     
    u8 bWithQuiet:1;      
    u8 bWithTurbo:1;      
    
    //byte 6
    u8 ReadParaNum;         
    
    //byte 7
    u8 CoolInitTemprSet : 7;  
    u8 CoolInitSetEnable: 1;  
    
    //byte 8
    u8 Heat2MaxLimit:6;     
    u8 bReserv1: 1;
    u8 bWithHeat2Mode:1;      
    
    //byte 9
    u8 Reserv5 : 3;
    u8 IsCycTimerEnable : 1;
    u8 IsRTC_Enable : 1;
    u8 IsRmtCtrlDisable : 1;
    u8 CycTimerCnt : 2;
    
    //byte 10
    u8 Reserv6 : 3;       
    u8 ErrDispWhenOff:1;
    u8 AssisTmprDispWhenOff:1;
    u8 AssisTmprDisp : 3;
    
    //byte 11
    u8 Heat1SetTempMinVal : 6;
    u8 Reserve7 : 2;
    
    //byte 12
    u8 Heat2SetTempMinVal : 6;
    u8 ParamLevelEn : 1;
    u8 Reserve8 : 1;
    
    //byte 13
    u8 CoolMaxLimit : 6;
    u8 HeaterWaterEn: 1;  //专用==三联供是否存在 0
    u8 Reserve9 : 1;
    
    //byte 14
    u8 Heat1InitTemprSet : 7;
    u8 Heat1InitSetEnable: 1;
    
    //byte 15
    u8 Heat2InitTemprSet : 7;
    u8 Heat2InitSetEnable: 1;
  }P_BYTE;                                  
}SETPARATYPE; 

extern SETPARATYPE  SetPara;

extern u8 SaveE2DataFlg;
extern u8 SaveE2ParamFlg;
extern u8 DisableCmdUpdata;
extern u8 CheckLockData;
//extern u16 HuiDaWriteableParam[127]; 
extern u16 HuiDaWriteableParam[]; 

extern void HuiDaParamInit(void);
extern void LineCommParamInit(void);
extern void LineCommParamInitForHuida(void);
extern TLineComm LineComm;
extern void LineCommReg(void);
extern void LineCom_Uart_Config(void);
extern void LineCommProcess(void);
void Setbaudrate(u16 baudrate);
void Uart1RcvEn(void);
void Uart1SndEn(void);
extern s8 LineCommFrameCRCCheck(u8* buf, u8 rcvCnt);

#endif

