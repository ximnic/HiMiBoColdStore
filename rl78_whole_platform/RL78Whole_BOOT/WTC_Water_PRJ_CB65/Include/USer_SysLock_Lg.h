/***************************************************************************
* 文件名称  ：User_SysLock_Lg.c
* 功能描述  ：
* 版本    ：     V1.00
* 说明    ：    系统密码锁机功能模块
* 变更记录
* 2023.09.12 -初始版-V1.00 -ZhangXueWei
*
****************************************************************************/

  
#ifndef   _USER_SYSLOCK_LG_H_
#define   _USER_SYSLOCK_LG_H_


/*****************************模块控制块*******************************/
/*输入参数 :系统输入参数*/
struct SysLockInPara
{

    unsigned char userLockDay;
    unsigned char FirstErrorData;
      
};

/*内部变量*/
struct SysLockPrv
{
    unsigned long TimeRun;
    unsigned short AllHour;
    unsigned char E2Readpassword[2];
    unsigned char E2ReadLockDay;
    unsigned char TimeSaveFlag;
    unsigned char SysLockStete;
    unsigned char Error_Level;
    unsigned char Lineshow_password[2];

};

//typedef struct
struct SysLockCB

{
        
  struct SysLockInPara InParaSys;
  struct SysLockPrv   Prv;

};

extern struct SysLockCB  SysLockData;

#define SysLock_GeneralPassword1   243
#define SysLock_GeneralPassword2   199



void SysLock_DeInit_ReadPasswordData(struct SysLockCB* cb,
                              unsigned char password1,
                          unsigned char password2,
                          unsigned short hourdata,
                          unsigned char LockDay);


unsigned char SysLock_TimeRun(struct SysLockCB* cb);
unsigned char SysLock_CheckPasswordData(struct SysLockCB* cb,
                              unsigned char password1,
                          unsigned char password2,
                          unsigned char LockDay);
unsigned char SysLock_LineShowPassword(struct SysLockCB* cb,unsigned char passwordnum);
unsigned char SysLock_NetShowPassword(struct SysLockCB* cb,unsigned char passwordnum);
unsigned short SysLock_GetRunHour(struct SysLockCB* cb);

unsigned char SysLock_GetLockState(struct SysLockCB* cb);
unsigned char SysLock_GetErrorLevel(struct SysLockCB* cb);
unsigned char SysLock_GetTimeSaveFlag(struct SysLockCB* cb);
void SysLock_ClearTimeSaveFlag(struct SysLockCB* cb);


#endif

