/***************************************************************************
* 文件名称  ：User_SysLock_Lg.c
* 功能描述  ：
* 版本    ：     V1.00
* 说明    ：    系统密码锁机功能模块
* 变更记录
* 2023.09.12 -初始版-V1.00 -ZhangXueWei
*

****************************************************************************/
#include "r_cg_macrodriver.h"
#include  "User_SysLock_Lg.h"
//#include "LineCommDriver.h"
//#include "EEValue1.h"

/*******************************宏定义***********************************/


#define FirstLockErrorTime  7   //到达故障时倒计时时间,第一次警告0


/*****************************内部表格**********************************/
enum emSysLockState
{
  SysLockState_NoLock=0,                
  SysLockState_LockRun,              
  SysLockState_Locked,             

};
enum emSysLockError
{
  SysLock_NoError=0,                
  SysLock_Error_level1,               
  SysLock_Error_level2,                

};

struct SysLockCB  SysLockData;

/*****************************内部数据**********************************/

//读取系统内初始存储的密码数据0
void SysLock_DeInit_ReadPasswordData(struct SysLockCB* cb,
                              unsigned char password1,
                          unsigned char password2,
                          unsigned short hourdata,
                          unsigned char LockDay)
{
   cb->Prv.E2Readpassword[0]=password1;
   cb->Prv.E2Readpassword[1]=password2;
   cb->Prv.E2ReadLockDay=LockDay;
     
     //初始上电时,如果密码有效,则在线控器端将密码隐藏,显示为00
     if( cb->Prv.E2Readpassword[0]>0&& cb->Prv.E2Readpassword[0]<255&&\
    cb->Prv.E2Readpassword[1]>0&& cb->Prv.E2Readpassword[1]<255)
    {
        cb->Prv.Lineshow_password[0];
        cb->Prv.Lineshow_password[1]=0;
    cb->Prv.SysLockStete=SysLockState_LockRun;

    }
    else
  {
          cb->Prv.Lineshow_password[0]= cb->Prv.E2Readpassword[0];
      cb->Prv.Lineshow_password[1]= cb->Prv.E2Readpassword[1];
      cb->Prv.SysLockStete=SysLockState_NoLock;
  }


    if( cb->Prv.SysLockStete==SysLockState_LockRun)
  {
    cb->Prv.AllHour=hourdata;
    if(cb->Prv.E2ReadLockDay>=FirstLockErrorTime)
    {
      if(cb->Prv.AllHour>=(cb->Prv.E2ReadLockDay-FirstLockErrorTime)*24)
      {
         cb->Prv.Error_Level=SysLock_Error_level1;

      }
    }
    else
    {
      cb->Prv.Error_Level=SysLock_Error_level1;
    }

        if(hourdata>= cb->Prv.E2ReadLockDay*24)
        {
      cb->Prv.SysLockStete=SysLockState_Locked;
      cb->Prv.Error_Level=SysLock_Error_level2;

    }
  }
    else
    {
       cb->Prv.AllHour=0;
     cb->Prv.SysLockStete=SysLockState_NoLock;
     cb->Prv.Error_Level=SysLock_NoError;

    }


}


//25ms
unsigned char SysLock_TimeRun(struct SysLockCB* cb)
{

    
  if(cb->Prv.SysLockStete==SysLockState_LockRun)
  {

      if(cb->Prv.TimeRun<288000)//40*60*60*2
    {
      cb->Prv.TimeRun+=1;
    }
       else
     {    
           
          cb->Prv.AllHour+=2;

        cb->Prv.TimeRun=0;

           
        cb->Prv.TimeSaveFlag=1;
             
        if(cb->Prv.E2ReadLockDay>=FirstLockErrorTime)
        {
          if(cb->Prv.AllHour>=(cb->Prv.E2ReadLockDay-FirstLockErrorTime)*24)
          {
             cb->Prv.Error_Level=SysLock_Error_level1;

          }
        }
                else
                {
          cb->Prv.Error_Level=SysLock_Error_level1;
        }
             if(cb->Prv.AllHour>=cb->Prv.E2ReadLockDay*24)
             {
             cb->Prv.SysLockStete=SysLockState_Locked;
         cb->Prv.Error_Level=SysLock_Error_level2;

       }
     }
  }
    return 0;
}

unsigned char SysLock_CheckPasswordData(struct SysLockCB* cb, unsigned char password1,unsigned char password2,unsigned char LockDay)                          
{

  if((cb->Prv.E2Readpassword[0]==255)||(cb->Prv.E2Readpassword[1]==255))
  {
    
    if((password1>0&&password1<255)&&(password2>0&&password2<255))
    {
      cb->Prv.E2Readpassword[0]=password1;
      cb->Prv.E2Readpassword[1]=password2;
      cb->Prv.E2ReadLockDay=LockDay;
      
      cb->Prv.TimeRun=0;
      cb->Prv.AllHour=0;
      cb->Prv.TimeSaveFlag=1;

      
      cb->Prv.Lineshow_password[0]= cb->Prv.E2Readpassword[0];
      cb->Prv.Lineshow_password[1]= cb->Prv.E2Readpassword[1];

      
      cb->Prv.SysLockStete=SysLockState_LockRun;

            if(cb->Prv.E2ReadLockDay>=FirstLockErrorTime)
      {
        if(cb->Prv.AllHour>=(cb->Prv.E2ReadLockDay-FirstLockErrorTime)*24)
        {
           cb->Prv.Error_Level=SysLock_Error_level1;

        }
      }
            else
            {
        cb->Prv.Error_Level=SysLock_Error_level1;
      }
            
             if(cb->Prv.AllHour>=cb->Prv.E2ReadLockDay*24)
             {
             cb->Prv.SysLockStete=SysLockState_Locked;
           cb->Prv.Error_Level=SysLock_Error_level2;

         }
      return 1;
    }
  }
  else
  {
    if((password1==cb->Prv.E2Readpassword[0]&&password2==cb->Prv.E2Readpassword[1])||\
    (password1==SysLock_GeneralPassword1&&password2==SysLock_GeneralPassword2))
    {

      cb->Prv.E2Readpassword[0]=cb->Prv.E2Readpassword[1]=255;
      
      cb->Prv.Error_Level=SysLock_NoError;
      cb->Prv.SysLockStete=SysLockState_NoLock;
      cb->Prv.TimeRun=0;
      cb->Prv.AllHour=0;
      cb->Prv.TimeSaveFlag=1;
      
      return 1;
    }
  }

  
  return 0;    
}

unsigned char SysLock_LineShowPassword(struct SysLockCB* cb,unsigned char passwordnum)
{

  if(passwordnum==0)
    return  cb->Prv.Lineshow_password[0];
  else
    return cb->Prv.Lineshow_password[1];

}

//上位机或者发到网络或者存储的显示实际值0
unsigned char SysLock_NetShowPassword(struct SysLockCB* cb,unsigned char passwordnum)
{


  if(passwordnum==0)
    return cb->Prv.E2Readpassword[0];
  else if(passwordnum==1)
    return cb->Prv.E2Readpassword[1];
    else  if(passwordnum==2)
    return cb->Prv.E2ReadLockDay;


}
unsigned short SysLock_GetRunHour(struct SysLockCB* cb)
{

    return cb->Prv.AllHour;

}


unsigned char SysLock_GetLockState(struct SysLockCB* cb)
{

   return cb->Prv.SysLockStete;
}

//获取故障等级0
unsigned char SysLock_GetErrorLevel(struct SysLockCB* cb)
{
   return cb->Prv.Error_Level;
}

//获取时间保存标志 非0有效0
unsigned char SysLock_GetTimeSaveFlag(struct SysLockCB* cb)
{
    return cb->Prv.TimeSaveFlag;
}

void SysLock_ClearTimeSaveFlag(struct SysLockCB* cb)
{
  cb->Prv.TimeSaveFlag=0;
}


