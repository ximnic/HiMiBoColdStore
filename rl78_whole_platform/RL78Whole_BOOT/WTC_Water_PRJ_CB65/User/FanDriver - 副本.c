
#include "mytypedefine.h"
#include "FanDriver.h"
#include "PortDefine.h"
#include "r_cg_timer.h"
#include "ControlAlg.h"
#include "MacroDefine.h"
#include "mdmake.h"
#include "myenumtypesdefine.h"
#include "ErrorManager.h"
#include "RunStsMk.h"
#include "EEValue1.h"
#include "Executor.h"
#include "ResourceMap.h"
#include "FanPidCal.h"
#include "OutdoorProxy.h"

#if SoftTest
#define EnableFanError   0
#else
#define EnableFanError   0
#endif


#define Stop2LowSpeed  250
#define Low2MidSpeed   550
#define Mid2HighSpeed  750

u16 Duty = 0;
u16 FanSpeed = 0;
u8 fanLevel = 0;
static u8  FanErr = 0;
#define SetError(FanError)   FanErr = 0xff;
#define ResetError(FanError) FanErr = 0;

#define FAN_MAXDUTY               15000    
#define FAN_MINDUTY               3000    
#define FAN_STARTDUTY             9000    
#define FanFeedbackSampleInterval 2500L   
#define FAN_PWMFREQ               3000    //PWM频率,Hz
#define Fan_SetPWMDuty(duty)      FAN1_DUTY = duty

#define TFan_PrivateInitData {0,0,0,0,0,0,0,0} 

CreateObjWithPrivateDriver(DCFan1,TFan,Executor,RSCID_DCFan1);

//
#define FANSTATE_RESET   0
#define FANSTATE_STOP    1
#define FANSTATE_START   2
#define FANSTATE_RUN     3
#define FANSTATE_DOWN    4

static void TFan_Init(TFan* pFan)
{
  
}

//采集脉冲信息00
void TIM5_IRQHandler(void)
{
    TFan_Private *pFP = (TFan_Private*)DCFan1.Private;
    u8 fp = (u8)FAN1_FEEDBACK;
    
    //反馈脉冲采样,采样间隔1/3ms=333.3333us
    if(pFP->PulseState_pre == fp)
    {
        //采集脉冲变化的边沿,只有两次一致才进行计数0
        if(pFP->PulseState_old != fp)
        {
            pFP->PulseState_old = fp;
            pFP->PulseCounter++;
        }
    }
    else pFP->PulseState_pre = fp;
    
    //2.5sec更新一次,下降沿和上升沿总数就是风机转速RPM
    //转速反馈信号规格：0
    //  每转脉冲个数 ：n = 12 
    //  脉冲宽度(s)：T = (0.8~1.2)*60/n/r(r为风机转速,RPM)0
    //  占空比(%)  ：d = 30~70
    //  每t秒钟脉冲个数：N = r*n*t/60
    //  每秒钟的转速：   r = N*60/n*t = N*60/12*t = N*5/t,
    //if(pFP->Timer >= ((u32)FanFeedbackSampleInterval*FAN_PWMFREQ/1000))
    if (pFP->Timer >= 12500)  //2.5sec
  { 
        pFP->PulseEdge = pFP->PulseCounter;   //每分钟转速0
        pFP->Valid = 0x0f;                    //
        pFP->PulseCounter = 0;
        pFP->Timer = 0;
        XCT_Update(&DCFan1,pFP->PulseEdge);  //更新每分钟转速, 如果这里用脉冲且没有接电机,则可能转速为0
        FanSpeed = pFP->PulseEdge;
    }
    else pFP->Timer++;
}

static u16 TFan_Driver(TFan* pFan)
{
  static s16 Err;
  static s16 FormalErr = 0;
    static u16 sec3,err_delay,err_sec;
    TFan_Private *pFP = (TFan_Private*)DCFan1.Private;
    s16 temp,dErr;
    s16 fanspeed = pFP->PulseEdge;
    if(pFan->Cmd_PC == NoManualWord)pFan->Cmd = pFan->Cmd_Auto;
    else pFan->Cmd = pFan->Cmd_PC;

  switch(pFP->DiverState)
    {
    case FANSTATE_RESET:
        //pFanDriverCtrl->Init();
        pFP->FanDuty = 0;
        pFP->DiverState = FANSTATE_STOP;
        break;
        
    case FANSTATE_STOP:
        if(pFan->Cmd)pFP->DiverState = FANSTATE_START;
        else Fan_SetPWMDuty(0);
        ResetError(FanErr);
        break;
        
    case FANSTATE_START:
    if (DCFan1.Cmd > 450)
    {
          Fan_SetPWMDuty(FAN_STARTDUTY);
          pFP->FanDuty = FAN_STARTDUTY;
    }
    else
    {
          Fan_SetPWMDuty(FAN_STARTDUTY);
          pFP->FanDuty = FAN_STARTDUTY;
      Duty = pFP->FanDuty;
    }
        sec3 = 5 * 500;                   //调节周期 0
        err_delay = 30 * 500;             //启动时屏蔽故障检测时间 0
        err_sec = 60 * 500;               //触发失速故障持续时间 0
        FormalErr = 0;
        pFP->DiverState = FANSTATE_RUN;
        break;
        
    case FANSTATE_RUN:
        if(pFan->Cmd == 0)
        {
            //风机停止运转指令0
            Fan_SetPWMDuty(0);
            pFP->FanDuty = 0;
            sec3 = 20 * 500;
            pFP->DiverState = FANSTATE_DOWN;
            break;
        }
        
        if(err_delay)err_delay --;   //启动时屏蔽故障检测时间0
        else if(fanspeed < 150)
        {
            //风机堵转0
        #if EnableFanError
            SetError(FanErr);
        #endif
        }
        else if((fanspeed < ((pFan->Cmd * 7 + 5)/ 10)) ||  //实际转速小于目标转速的30%0
                (fanspeed > ((pFan->Cmd * 13 + 5)/ 10)))   //实际转速大于目标转速的30%0
        {
            //风机1min达不到指令风速0
            if(err_sec)err_sec --;
        #if EnableFanError
            //else SetError(FanErr);
        #endif
        }
        else err_sec = 60 * 500;   //触发失速故障持续时间0
            
        if(sec3)sec3 --;           //调节周期0
        else
        {
            //2sec调整一次,PID
            sec3 = 2 * 500;
            Err = (s16)(pFan->Cmd - pFan->Current);
      dErr = (s16)(Err - FormalErr);
      FormalErr = Err;
      
      //Err计算  00
      if (Err > 250) Err = 250;
      else if (Err < -250) Err = -250;
      if (Err <= 10 && Err >= -10) Err = 0;
      
      //DErr计算 0
      if (dErr > 60) dErr = 60;
      else if (dErr < -60) dErr = -60;
      if (dErr <= 10 && dErr >= -10) dErr = 0;
      
      //PID计算 0
      temp = ((s16)120 * Err / 100);
      temp += (s16)((s16)80 * dErr / 50);  //数值0
            //temp = pFanDriverCtrl->DoObj(FanDriverPID);
      
      //赋值 0
            temp += (s16)pFP->FanDuty;    
            //else temp = (int16_)pFP->FanDuty;
            if(temp > (s16)FAN_MAXDUTY)temp = FAN_MAXDUTY;
            else if(temp < (s16)FAN_MINDUTY)temp = FAN_MINDUTY;
            
            pFP->FanDuty = temp;
      Duty = temp;
            Fan_SetPWMDuty(temp);
        }
        break;
        
    case FANSTATE_DOWN:
        if(pFan->Cmd)
        {
            pFP->DiverState = FANSTATE_START;
            break;
        }
        Fan_SetPWMDuty(0);
        pFP->FanDuty = 0;
        if((fanspeed < 200) || (sec3 == 0))pFP->DiverState = FANSTATE_STOP;
        else sec3 --;
    }
    //else
    //{
    //   SetACFanSpeed(pFan->Cmd);
    //}
    
    Duty = pFP->FanDuty;
    return HoldPortWord; 
}

//暂时写在这里,以后移动到FanControl中0
/*
void SetDCFan1Level(u8 level)
{
  if (level > 9)level = 9;
  else if (level < 1)
  {
    level = 0;
  }
  
  fanLevel = level;

  switch(level)
  {
    case 0: XCT_SetAutoVal(&DCFan1, (u16)E2Data.Variables.UpFanSpeed[0]*10 rpm); break; //0
    case 1: XCT_SetAutoVal(&DCFan1, (u16)E2Data.Variables.UpFanSpeed[1]*10 rpm); break; //200
    case 2: XCT_SetAutoVal(&DCFan1, (u16)E2Data.Variables.UpFanSpeed[2]*10 rpm); break; //250 
    case 3: XCT_SetAutoVal(&DCFan1, (u16)E2Data.Variables.UpFanSpeed[3]*10 rpm); break; //350
    case 4: XCT_SetAutoVal(&DCFan1, (u16)E2Data.Variables.UpFanSpeed[4]*10 rpm); break; //450
    case 5: XCT_SetAutoVal(&DCFan1, (u16)E2Data.Variables.UpFanSpeed[5]*10 rpm); break; //550
    case 6: XCT_SetAutoVal(&DCFan1, (u16)E2Data.Variables.UpFanSpeed[6]*10 rpm); break; //650
    case 7: XCT_SetAutoVal(&DCFan1, (u16)E2Data.Variables.UpFanSpeed[7]*10 rpm); break; //750
    case 8: XCT_SetAutoVal(&DCFan1, (u16)E2Data.Variables.UpFanSpeed[8]*10 rpm); break; //860
    case 9: XCT_SetAutoVal(&DCFan1, (u16)E2Data.Variables.UpFanSpeed[9]*10 rpm); break; //860
    default: break;
  }
}
*/
u8 GetDCFan1Level(void)
{
  return fanLevel;
}

DefineError(Fan1SpeedError,"63-0",  
     ERR_Owner_System,                
     ERR_Valid_Always,                 
     ERR_TimerClear,                   
     LockCount(3),LockTime(60),         
     CheckPointCount(1)){ 3 }       
EndErrorDefine

CheckErrorFor(Fan1SpeedError)
    if(FanErr == 0xff && OutdoorAttribute.FanType == DCFAN)return CheckPoint(1);
    else return NoCheckPoint;
EndCheckError

