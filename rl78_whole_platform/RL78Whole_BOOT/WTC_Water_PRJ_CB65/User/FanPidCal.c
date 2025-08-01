

#include "mytypedefine.h"
#include "ControlAlg.h"
#include "FanPidCal.h"
#include "FanDriver.h"
#include "EeValue1.H"

CreateActuator(FanDriverControl,1);


TActuator* pFanDriverCtrl;


void FanPidInit(void)
{
 	pFanDriverCtrl = &FanDriverControl;   
	FanDriverControl_Init();
}



/* 初始化函数, 增加并设置控制对象 */ 
void FanDriverControl_Init(void)
{
    TAlgConfig AlgConfig;
	
    AlgConfig.PID.Err.Range_Min      = -250;
    AlgConfig.PID.Err.Range_Max      =  250;
    AlgConfig.PID.Err.DeadRange_Min  =   -5;
    AlgConfig.PID.Err.DeadRange_Max  =    5;
    AlgConfig.PID.DErr.Range_Min     =  -60;
    AlgConfig.PID.DErr.Range_Max     =   60;
    AlgConfig.PID.DErr.DeadRange_Min =   -3;
    AlgConfig.PID.DErr.DeadRange_Max =    3;
    AlgConfig.PID.Cd_Div = 2;
    AlgConfig.PID.Cd_Mul = 3;
    AlgConfig.PID.Gain_Div = 125;
    AlgConfig.PID.Gain_Mul =   4;
    FanDriverControl.AddNewObj(FanDriverPID,CA_ALONE);
    FanDriverControl.ConfigObj(FanDriverPID,CA_TYPE_PID,&AlgConfig);
}    




/* 回调函数,查询偏差,极限输出(针对某个控制对象),增益 */
void FanDriverControl_GetObjParam(uint8_t id,TObjParam* p)
{
    static int16_t cmd_old = 0;
    
    if(p->IsReset)
    {
        cmd_old = 0;
        p->Err = CA_INVALID_VALUE;
        return;
    }
    
    if(id == FanDriverPID)
    {
        p->Err = (s16)DCFan1.Cmd - (s16)DCFan1.Current;
        
        if((DCFan1.Current < 500) || (((DCFan1.Current + 60) >= DCFan1.Cmd) && 
           (DCFan1.Current <= (DCFan1.Cmd + 60))))p->Gain_Mul = 10; //分子
            else p->Gain_Mul = 10; 
		
		if (DCFan1.Cmd >= 480)
		{
			if (p->Err > 50 || p->Err < -50)
			{
				if (DCFan1.Current <= 390)
					p->Gain_Div = 40;
				else
					p->Gain_Div = 20;
			}
			else if (p->Err > 15 || p->Err < -15)
			{
				if (DCFan1.Current <= 390)
					p->Gain_Div = 20;
				else
					p->Gain_Div = 20;
			}
			else
        		p->Gain_Div = 20; //10  
		}
        else
		{
			if (DCFan1.Current > 500)
			{
				p->Gain_Div = 20;  //更改成80,原先是20
			}
			else
			{
				p->Gain_Div = 160;
			}
		}
    }
    
    p->MaxValue = CA_INVALID_VALUE;
    p->MinValue = CA_INVALID_VALUE;
}

void FanDriverControl_GetActParam(TActParam* p)
{
    p->CurrentPos = 0;
    p->MaxPos = CA_INVALID_VALUE;
    p->MinPos = CA_INVALID_VALUE;
}



