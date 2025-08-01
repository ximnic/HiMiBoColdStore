/******************** (C) COPYRIGHT *********************************
* File Name          : Timer.h
* Author             : Henry.feng
* Version            : V1.0.1
* Date               : 2011-08-12
* Description        : 软件定时器管理
*********************************************************************/

#ifndef TIMER_INCLUDE_H
#define TIMER_INCLUDE_H

#ifndef TIMER_GLOBAL
#define TIMER_EXT extern
#else
#define TIMER_EXT
#endif

#include "mytypedefine.h"

/* 系统定时器中断服务程序宏定义(MCU移植时修改)-----------------------------*/  
#define SYSTIMER_INTERVAL (200u)  //200us

#define BEGIN_SYSTIMER_INTERRUPT void TIM14_IRQHandler(void) {         //系统定时器中断服务程序 0
#define SYSTIM_ClearITFlag() (TIM14->SR = (uint16_t)~TIM_IT_Update) //清除硬件定时器中断flag
#define END_SYSTIMER_INTERRUPT }

#define ms  * (1000 / SYSTIMER_INTERVAL)
#define seconds * 1
#define TMR_NULL (0u)

/* Timer Flag区--------------------------------------------------------------*/  
// 定义25ms主循环定时标志、任务中的1sec定时标志和16个2ms定时标志(用于周期要求严格的情况,误差小于1次主循环时间)0
// Timer Flag区的时钟的计时都是固定的,分为32ms、2ms和1sec三档 0
TIMER_EXT struct LOOPTMRTYPE
{
  u16 _32ms   :1;
  u16 _1sec   :1;
  u16 _24ms   :1;
  u16 _2msFlg :1;
  u16 _Undef  :12;
  u16 _2ms;                             //16个1ms定时器标志位  0
} SoftTmrFlag;

#define Tick_32ms_Flg SoftTmrFlag._32ms   //32ms定时标志 0
#define Tick_1sec_Flg SoftTmrFlag._1sec   //任务中的1sec定时标志,自动维护 0
#define Tmr25msFlg    SoftTmrFlag._24ms
#define Tmr2msFlg     SoftTmrFlag._2msFlg
#define Tick_2ms_Flg  SoftTmrFlag._2ms    //与下面的#define对应 0


#define TICK_2MS_MASK_ADC       (u16)(1<<0)  //---ADC
#define TICK_2MS_MASK_DLED      (u16)(1<<1)  //---DigitlLED
#define TICK_2MS_MASK_RSC1      (u16)(1<<2)  //---ResourceMap1
#define TICK_2MS_MASK_RSC2      (u16)(1<<3)  //---ResourceMap2
#define TICK_2MS_MASK_PCBTest   (u16)(1<<4)  //---该定时器标志尚未使用 0
#define TICK_2MS_MASK_05        (u16)(1<<5)
#define TICK_2MS_MASK_06        (u16)(1<<6)
#define TICK_2MS_MASK_07        (u16)(1<<7)
#define TICK_2MS_MASK_08        (u16)(1<<8)
#define TICK_2MS_MASK_09        (u16)(1<<9)
#define TICK_2MS_MASK_10        (u16)(1<<10)
#define TICK_2MS_MASK_11        (u16)(1<<11)
#define TICK_2MS_MASK_12        (u16)(1<<12)
#define TICK_2MS_MASK_13        (u16)(1<<13)
#define TICK_2MS_MASK_14        (u16)(1<<14)
#define TICK_2MS_MASK_15        (u16)(1<<15)

#define Get2msTimerFlag(tmrflg_idx) ((Tick_2ms_Flg & tmrflg_idx)?SET:RESET)
#define Clr2msTimerFlag(tmrflg_idx) (Tick_2ms_Flg &= ~tmrflg_idx)
/* Timer Flag区[End]---------------------------------------------------------*/

/* Fast Timer区--------------------------------------------------------------*/
// 定义10个ms定时器,定时时基：Systimer周期---200us；定时最大时间：65535*200/1000 = 13107ms = 13.1sec
//该处的定时器是一个递减的结构,每200us减一 0
TIMER_EXT u16 FastTimerBuffer[16];

#define FAST_TIMER_IDX0  ( 0u)
#define FAST_TIMER_IDX1  ( 1u)
#define FAST_TIMER_IDX2  ( 2u)
#define FAST_TIMER_IDX3  ( 3u)
#define FAST_TIMER_IDX4  ( 4u)
#define FAST_TIMER_IDX5  ( 5u)
#define FAST_TIMER_IDX6  ( 6u)
#define FAST_TIMER_IDX7  ( 7u)
#define FAST_TIMER_IDX8  ( 8u)
#define FAST_TIMER_IDX9  ( 9u)
#define FAST_TIMER_IDX10 (10u)
#define FAST_TIMER_IDX11 (11u)
#define FAST_TIMER_IDX12 (12u)
#define FAST_TIMER_IDX13 (13u)
#define FAST_TIMER_IDX14 (14u)
#define FAST_TIMER_IDX15 (15u)

#define SetFastTmrVal(id, val) (FastTimerBuffer[id] = val) //设定毫秒定时器计数值0
#define GetFastTmrVal(id)      (FastTimerBuffer[id])       //查询毫秒定时器计数值0
/* Fast Timer区[End]---------------------------------------------------------*/  

/* 通用 Timer区(单位：100 ms、1 second、1 min等)------------------------------*/  
// 定义通用定时器poll,可获取、释放、启动、停止定时器,可缩时0

#define TMR_MAXNUM        54u    //定时器个数0
#define TMR_TYPE_COUNT     3u    //定时器的种类(更改需同时更改TimerPattern[TMR_TYPE_COUNT]的定时单位、TimerType定义) 0
#define TMR_SHORT_RATE    60u    //缩时比例 0

//定时器状态0
typedef enum{
    TMR_STATE_UNUSED  = 0u,   //未使用 0
    TMR_STATE_STOPPED = 1u,   //停止 0
    TMR_STATE_RUNNING = 2u    //正在计数 00
} TimerState;

//定时器递增还是递减计时 0
typedef enum{
    TMR_DIR_DEC = 0u,
    TMR_DIR_INC = 1u
} TimerDir;
 
//定时器类型 0
typedef enum{        //自己定制：按照需要定义定时器的种类,并改成有意义的名称 0
    TMR_TYPE0 = 0u,
    TMR_TYPE1 = 1u,
    TMR_TYPE2 = 2u
} TimerType;

#define TMR_100MS TMR_TYPE0                 //最大定时时间0xffffffff/100ms = 119304hrs = 4971days = 13.6years
#define TMR_1SEC  TMR_TYPE1                 //最大定时时间0xffffffff/1s    = 1193040hrs= 49710days = 136years
#define TMR_1MIN  TMR_TYPE2                 //最大定时时间0xffffffff/1min = 8160years

#define TMR_100MS_TCOUNTER (100ul / 25)     //主循环每25ms运行1次updateTimer()
#define TMR_1SEC_TCOUNTER  (1000ul / 25)    //主循环每25ms运行1次updateTimer()
#define TMR_1MIN_TCOUNTER  (60000ul / 25)   //主循环每25ms运行1次updateTimer()

typedef struct
{
  u32 Value;
  u8 State       :  2; //  0＝idle, 1＝used and pause, 2=used and running
  u8 Type        :  4; //  type：0..7
  u8 Dir         :  1; //  inc/dec counter：0=decrease, 1=increase
} TTMR;

/* Exported functions ------------------------------------------------------- */

extern TTMR * TMR_Get(const TimerType Type, const TimerDir Dir, const TimerState State, const u32 Value); //获取定时器0
extern TTMR * TMR_Free(TTMR * const TMRx);                   

void TMR_SetVal(TTMR * const TMRx, const u32 Value);  
u32  TMR_GetVal(TTMR * const TMRx);                  
void TMR_Start(TTMR * const TMRx);                    
void TMR_Stop(TTMR * const TMRx);                     
u16 TMR_GetUsingCnt(void);                            

void TMR_Init(void);
void TMR_Run(void);   

#endif

