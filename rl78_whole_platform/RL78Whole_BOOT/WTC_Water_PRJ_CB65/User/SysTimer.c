/******************** (C) COPYRIGHT *********************************
* File Name          : Timer.c
* Author             : Henry.feng
* Version            : V1.0.1
* Date               : 2011-08-12
* Description        :
*********************************************************************/

#define TIMER_GLOBAL
#include "r_cg_macrodriver.h"
#include "mytypedefine.h"
#include "SysTimer.h"

const u16 TimerPattern[] = {TMR_100MS_TCOUNTER, TMR_1SEC_TCOUNTER, TMR_1MIN_TCOUNTER, TMR_1MIN_TCOUNTER};//定制软件定时器类型(定时单位) 0

typedef struct
{
  u16 Counter;
  u16 Value;
} TMRBASE;

static TMRBASE TimerBase[TMR_TYPE_COUNT] = {{0, 0}, {0, 0}, {0, 0}};
static TMRBASE TimerBase_Short[TMR_TYPE_COUNT] = {{0, 0}, {0, 0}, {0, 0}}; //基准定时专用结构：一般结构和缩时结构0

static TTMR TimerBuff[TMR_MAXNUM];

/**********************************************************
Description:系统定时器中断服务程序0
Input:      None
Output:     None
Return:     None
**********************************************************/


/**********************************************************
Description:所有软件定时器对象初始化0
Input:      None
Output:     None
Return:     None
**********************************************************/
void TMR_Init(void)
{
  TTMR *TMRx;
  //只对50个TMRx进行初始化操作0
  for(TMRx = TimerBuff; TMRx < (TimerBuff + TMR_MAXNUM ); TMRx++)
  {
    TMRx->Value       = 0;
    TMRx->State       = TMR_STATE_UNUSED;  //TMR_STATE_PAUSED, TMR_STATE_RUNNING
    TMRx->Type        = TMR_TYPE0;  //初始都选择TMR_TYPE0,也就是TMR_100MS
    TMRx->Dir         = TMR_DIR_DEC;
  }
}

/**********************************************************
Description:获取软件定时器,同时设定属性0
Input:      定时器类型/加(减)计数/缩时使(失)能/运行状态/定时时间0
Output:     None
Return:     定时器对象0
**********************************************************/
TTMR *TMR_Get(const TimerType Type, const TimerDir Dir, const TimerState State, const u32 Value)
{
  TTMR *TMRx;
  if(TMR_STATE_UNUSED != State)
  {
    for(TMRx = TimerBuff; TMRx < (TimerBuff + TMR_MAXNUM); TMRx++)
    {
      if(TMR_STATE_UNUSED == TMRx->State)
      {
        TMRx->Type        = Type;
        TMRx->Dir         = Dir;
        TMRx->State       = State;
        TMRx->Value       = Value ;
        return TMRx;
      }
    }
  }
  return (TTMR *)TMR_NULL;
}

/**********************************************************

**********************************************************/
TTMR *TMR_Free(TTMR *const TMRx)
{
  if(TMRx >= TimerBuff && TMRx < (TimerBuff + TMR_MAXNUM) && TMR_STATE_UNUSED != TMRx->State)
  {
    TMRx->Value       = 0;
    TMRx->State       = TMR_STATE_UNUSED;
    TMRx->Type        = TMR_100MS;
    TMRx->Dir         = TMR_DIR_DEC;
  }
  return (TTMR *)TMR_NULL;
}

/**********************************************************
Description:设定定时器计数值
Input:      定时器对象/计数值
Output:     None
Return:     None
**********************************************************/
void TMR_SetVal(TTMR *const TMRx, const u32 Value)
{
  if(TMRx >= TimerBuff && TMRx < (TimerBuff + TMR_MAXNUM) && TMR_STATE_UNUSED != TMRx->State) TMRx->Value = Value;
}

/**********************************************************
Description:查询定时器计数值
Input:      定时器对象
Output:     None
Return:     计数值
**********************************************************/
u32 TMR_GetVal(TTMR *const TMRx)
{
  if(TMRx >= TimerBuff && TMRx < (TimerBuff + TMR_MAXNUM) && TMR_STATE_UNUSED != TMRx->State) return TMRx->Value;
  return (u32)0;
}

/**********************************************************
Description:启动定时器
Input:      定时器对象
Output:     None
Return:     None
**********************************************************/
void TMR_Start(TTMR *const TMRx)
{
  if(TMRx >= TimerBuff && TMRx < (TimerBuff + TMR_MAXNUM) && TMR_STATE_UNUSED != TMRx->State) TMRx->State = TMR_STATE_RUNNING;
}

/**********************************************************
Description:停止定时器
Input:      定时器对象
Output:     None
Return:     None
**********************************************************/
void TMR_Stop(TTMR *const TMRx)
{
  if(TMRx >= TimerBuff && TMRx < (TimerBuff + TMR_MAXNUM) && TMR_STATE_UNUSED != TMRx->State) TMRx->State = TMR_STATE_STOPPED;
}

/**********************************************************
Description:查询
Input:      None
Output:     None
Return:     已使用的定时器个数
**********************************************************/
u16 TMR_GetUsingCnt(void)
{
  u16 k = 0;
  TTMR *TMRx;
  for(TMRx = TimerBuff; TMRx < (TimerBuff + TMR_MAXNUM); TMRx++)
  {
    if(TMR_STATE_UNUSED != TMRx->State) k++;
  }
  return k;
}

/**********************************************************
Description:软件定时器运行函数
Input:      None
Output:     None
Return:     None
**********************************************************/
void TMR_Run(void)
{
  u16 idx;
  TTMR *TMRx;
  //----1sec flg---------------------
  static u8 tmr1sec;

  if(0 != tmr1sec)
  {
    Tick_1sec_Flg = 0;
    tmr1sec--;
  }
  else
  {
    Tick_1sec_Flg = 1;
    tmr1sec = 40 * 1 - 1;
  }
  //----1sec flg---------------------
  //
  for(idx = 0; idx < TMR_TYPE_COUNT; ++idx)
  {
    if(TimerPattern[idx] != 0)
    {
      //
      TimerBase[idx].Counter++;
      if(TimerBase[idx].Counter >= TimerPattern[idx])
      {
        TimerBase[idx].Counter = 0;
        TimerBase[idx].Value = 1;
      }
      else TimerBase[idx].Value = 0;

      //
      /*
          if(DISABLE != TMR_ShortFlag)
          {
              TimerBase_Short[idx].Counter += TMR_SHORT_RATE;
              if(TimerBase_Short[idx].Counter >= TimerPattern[idx])
              {
                  TimerBase_Short[idx].Value = TimerBase_Short[idx].Counter / TimerPattern[idx];
                  TimerBase_Short[idx].Counter -= TimerBase_Short[idx].Value * TimerPattern[idx];
              }
              else TimerBase_Short[idx].Value = 0;
          }
          else */
      {
        TimerBase_Short[idx].Counter = 0;
        TimerBase_Short[idx].Value = 0;
      }
    }
  }

  //
  for(TMRx = TimerBuff; TMRx < (TimerBuff + TMR_MAXNUM); TMRx++)
  {
    if(TMRx->State == TMR_STATE_RUNNING && TimerPattern[TMRx->Type] != 0)   //
    {
      if(TimerBase[TMRx->Type].Value != 0)
      {
        //
        if(TMRx->Dir == TMR_DIR_DEC)
        {
          //
          if(TMRx->Value > TimerBase[TMRx->Type].Value) TMRx->Value -= TimerBase[TMRx->Type].Value;
          else TMRx->Value = 0;
        }
        else
        {
          //
          if(TMRx->Value < UINT32_MAX - TimerBase[TMRx->Type].Value) TMRx->Value += TimerBase[TMRx->Type].Value;
          else TMRx->Value = UINT32_MAX;
        }
      }
    }
  }
}

