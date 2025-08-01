#ifndef OTHERLOAD_CONTROL_H
#define OTHERLOAD_CONTROL_H

#include "mytypedefine.h"
#include "SysTimer.h"

extern void EVI_Control(void); 
extern void DrainWater_Control(void); 
extern void CHi_ControlSL(void);
extern void CH2_ControlSL(void);
extern void PowerRelayControl(void);
extern void SetFanCmd(u8 level);
extern u8 GetFanLevel(void);

#if 1
typedef struct
{
  u32 TimeCount;
    u8 Time1;
    u8 FirstPower;
    
    u8 Line_Year;
    u8 Line_Month;
    u8 Line_Day;
    u8 Line_Hour;
    
    u16 PreHeatState;

    u32 E2_Hour;
    u32 Now_Hour;
    u8 TimeSaveFlag;
    u8 LineStateOk;
} PreHeatData;

extern PreHeatData SysPreHeat;
extern void PreHeat_Run(void);
#endif

typedef struct LED_S
{
  u8 u8No;
  u8 u8Sts;
  u8 u8BlinkNum;
  u16 u16BlinkPeriodMS;
  //u8 fgBlinkEn;
  //u8 fgFlashEn;
  //u8 u8BlinkTimTick;
  //u8 u8BlinkPeriod;
  //u8 u8FlashTick;
  void (*init)(void);
  void (*on)(void);
  void (*off)(void);
  void (*reverse)(void);
  void (*setBlink)(u8 u8BlinkNum);
  void (*blinkSrv)(void);
  //void (*blinkSoft)(u8 cnt );
  //void (*flash)(u8 u8FlashTime);
}led_t;
extern led_t *pDgLed4;
void dgLed4Init(void);

extern TTMR *TMR_DrainWater;
u16 getPercent(u16 src, u8 per);

#endif

