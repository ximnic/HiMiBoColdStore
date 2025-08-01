#ifndef ERROR_INTERFACE_INCLUDE_H 
#define ERROR_INTERFACE_INCLUDE_H

#include "mytypedefine.h"

/*****************************************************************
 *                                                               *
 *                      故障 API                                   *
 *                                                               *
 *****************************************************************/

#define IsHexErrorCode       1
#define MinErrorHoldTime    60
#define InitErrorMaskTime   10
#define ERR_EXEINTERVAL     25

#include "indoorProxy.h" 
#include "mdmake.h" 

#define ERR_IsCoolMode()     (OpMode == MD_COOL)        /* 判断是否处于制冷运转模式(包括停机、开机) */
#define ERR_IsHeatMode()     (OpMode == MD_HEAT)        /* 判断是否处于制热运转模式(包括停机、开机)*/
#define ERR_IsUnitOn()       (IU.LoadRequireHP > 0)     /* 判断机组是否开机 */

void ErrorManager(void);

#define StartErrorCheck(err_name) error_name.pRunTime->Pause = 0;
#define PauseErrorCheck(err_name) error_name.pRunTime->Pause = 1;
 
u16 GetErrorCode(const u8 *description);
u16 GetErrorDisplayString(const u8 *description,u8 *str);

#define GetErrorState(err_name) err_name.pRunTime->State

/* 查询一个故障的当前等级
 *   0：无故障
 *   1：只做故障指示,不做其他响应
 *   2：引起某个部件停止运转的故障
 *   3：引起某个部件锁定,除非重新上电,否则一直不能运行的故障
 *   4：引起本机停止的故障
 *   5：引起本机锁定,除非重新上电,否则一直不能再启动的故障
 *   6：引起整个系统停止的故障
 *   7：引起整个系统锁定,除非重新上电,否则一直不能再启动的故障 */
#define GetErrorLevel(err_name) err_name.pRunTime->Level

#define MaxErrorCount 22

typedef struct
{
    u8 Size;         //< 实际发生的故障个数,最大 
    u8 WorstIndex;   //< 最严重故障在 pItems 中的索引位置 
    u8 WorstCode;    //< 最严重故障主码 
    u8 WorstSubcode; //< 最严重故障子码 

    struct
    {
        u8  System:1;   //系统 
        u8  Unit:1;     //个体 
        u8  Hint:1;     //只提示,暂时不知 
        u8  Comp;       //压缩机 
        u8  Fan;        //风机 
        u8  EEV;        //电子膨胀阀 
        u8  SV;         //电磁阀 
    } Affected;
    
    struct
    {
        /* 软件中的故障等级 
         *   共分8大类故障： 
         *   E0：无故障 
         *   E1：只做故障指示,不做其他响应 
         *   E2：引起某个部件停止运转的故障 
         *   E3：引起某个部件锁定,除非重新上电,否则一直不能运行的故障 
         *   E4：引起本机停止的故障 
         *   E5：引起本机锁定,除非重新上电,否则一直不能再启动的故障 
         *   E6：引起整个系统停止的故障 
         *   E7：引起整个系统锁定,除非重新上电,否则一直不能再启动的故障 
         *
         * 故障报警顺序：
         *   故障按照分类列表中紧急程度的顺序报警：
         *       报警优先级最高←――E7,E6,E5,E4,E3,E2,E1,E0――→报警优先级最低
         *   同类故障按照故障代码按名称从小到大的顺序报警,代码小的故障优先报出 */
        u8 Level;
        u8 Code;
    u8 SubCode;
        u8 Owner;             /* 故障响应者 */
        const u8* Description;/* 故障描述或名称 */
    } pItems[MaxErrorCount];
} TError;

extern TError Errors;

/* 故障检查函数的返回值,发现异常的检查点 
 *   #0 号:     表示未发现异常节点[CheckPoint(0)/CheckPointNone/CheckPointZero/NoCheckPoint]
 *   #1--#30号: 是有效的发现异常的检查点[CheckPoint(1)..CheckPoint(30)]
 *   #31号:     表示节点是只做故障提示[即CheckPoint_Hint]
 *   #32号:     不用 */        
#define NoCheckPoint         0x00000000
#define CheckPointNone       0x00000000
#define CheckPointZero       0x00000000
#define CheckPoint(id)       (((id) && ((id)<31))?((u32)1<<((id)-1)):0)
#define CheckPointLE(id)     ((id)?(((id)<31)?(((u32)1<<(id))-1):0x3fffffff):0)
#define CheckPointGE(id)     (0x3fffffff-((id)?((id<31)?(((u32)1<<((id)-1))-1):0x3fffffff):0))
#define CheckPoint_Hint      0x40000000

/*****************************************************************
 *                                                               *
 *                      故障定义                                     *
 *                                                               *
 *****************************************************************/
typedef struct
{
    /* 检查点与锁定数据缓冲区 
     *   单元0 -- 单元(CheckPoint_Count-1)： 检查点数据 
     *   单元CheckPoint_Count：锁定检测期间的故障计数 
     *   单元(CheckPoint_Count+1) -- 单元(CheckPoint_Count+Lock_ErrCount): 锁定检测期间的故障计时器 */
    u16 *pBuf;            
    
    u16 HoldTime;         /* 发生故障后,故障保持时间(180 seconds)计数, 单位200ms */
    //uint8_t  ErrorCounter;   /* 锁定检测期间的错误计数 */
    
    u8 IsErrorChecked:4;  /* 刚检测到异常,3sec倒计时 */
    u8 Holding:1;        
    u8 IsHint:1;        
    
    u8  Activated:1;      
    u8  Pause:1;         
    
    u8  State:4;
    u8  Level:4;           /* 故障等级 */
} TRuntimeErrData;

#define ERRST_NONE     0    //< 
#define ERRST_HINEXCP  1    //< 
#define ERRST_HINTSET  2    //< 
#define ERRST_EXCP     3    //<
#define ERRST_HLDSET   4    //< 
#define ERRST_HLDCLR   5    //< 
#define ERRST_SET      6    //< 
#define ERRST_LOCK     7    //

/* 故障定义结构体 */
typedef struct
{
    /* 故障检测函数指针
     * 返回0时,表示无异常
     * 返回值为1..TriggerCount时,表示异常的检查点 */ 
    u32 (*Check)(u16);
    /* 故障检测和管理数据缓冲区 */ 
    TRuntimeErrData *pRunTime;

    /* 故障名称,触发故障时,显示其内容,格式如下:
     *
     *   从第1个字符开始,到第1个“,”(英文逗号)、“.”(英文句号)、“;”(英文分号)或字符串结束,中
     * 间部分是数码管显示的内容,后面的部分可自由定义
     *
     *   数码管显示内容部分：
     * 故障主码为从左边第一个字符开始向右搜索,从第一个数字字符到遇到的下一个非数字字符或结束符为止
     * 故障子码为从主码结束的下一个字符开始向右搜索：
     *   1. 遇到数字字符时跳到第2步,否则若遇到,(逗号).(句点);(分号)和字符串结束符,就认为无子
     *      码,结束搜索
     *   2. 从遇到的第一个数字字符开始,到第一个非数字字符或字符串结束符之间的子串,就是子码。
     * 一个故障可以没有子码,也可以没有主码,没有主码时默认是零 */
    u8  *Description;
    u16 *CheckPoint_Period;
    
    u8  Owner;              /* 故障的拥有者或响应者 */
    u8  ValidFlag:5;        /* 检查条件 */
    u8  IsTimerClear:1;     /* 经过最小持续时间后,是否自动清除 */
    u8  ReserveBit:2;       /* 保留 */
    u8  CheckPoint_Count;   /* 检查点设置 ？？？？这个是什么东西？？？*/ 
    u8  Lock_ErrCount;      /* 锁定设置 */
    u16 Lock_Period;
    u16 CheckParam;         /* 调用Check()函数时,传递的实际参数 */
} TErrorItem;

/* 定义独立的一个故障 */
#define DefineError(err_name,Description,owner,valid_state,clear_flag,lock_count,lock_time,checkpointCount) \
    static u16 _##err_name##_Buf[checkpointCount+((lock_count<2)?2:lock_count)]; \
    static uint8_t _##err_name##_Description[] = Description;\
    extern u16 _##err_name##_CheckPointPeriod[];\
    static TRuntimeErrData _##err_name##_Runtime = {      \
        _##err_name##_Buf, 0, 0, 0, 0, 0, 0, 0, 0};       \
    static u32 Check##err_name(u16);            \
    const TErrorItem err_name={                           \
        Check##err_name,                                  \
        (TRuntimeErrData*)&_##err_name##_Runtime,         \
        _##err_name##_Description,                        \
        _##err_name##_CheckPointPeriod,                   \
        owner,                                            \
        valid_state,                                      \
        clear_flag,                                       \
        0,                                                \
        checkpointCount,                                  \
        lock_count,                                       \
        lock_time,                                        \
        0xffff};                                          \
   u16 _##err_name##_CheckPointPeriod[checkpointCount] = 
        
/* 定义故障分组中的一个故障 */
#define DefineErrorGrouped(group,index,err_name,Description,owner,valid_state,clear_flag,lock_count,lock_time,checkpointCount) \
    static u16 _##err_name##_Buf[checkpointCount+((lock_count<2)?2:lock_count)]; \
    static const uint8_t _##err_name##_Description[] = Description;\
    extern const u16 _##err_name##_CheckPointPeriod[];\
    static TRuntimeErrData _##err_name##_Runtime = {      \
        _##err_name##_Buf, 0, 0, 0, 0, 0, 0, 0, 0};       \
    static u32 Check##group(u16);               \
    const TErrorItem err_name={                           \
        Check##group,                                     \
        (TRuntimeErrData*)&_##err_name##_Runtime,         \
        _##err_name##_Description,                        \
        _##err_name##_CheckPointPeriod,                   \
        owner,                                            \
        valid_state,                                      \
        clear_flag,                                       \
        0,                                                \
        checkpointCount,                                  \
        lock_count,                                       \
        lock_time,                                        \
        index};                                           \
   const u16 _##err_name##_CheckPointPeriod[checkpointCount] = 
        
#define EndErrorDefine ;
        
#define ERR_Owner_System     255
#define ERR_Owner_Unit       254
#define ERR_Owner_Comp(id)   224+id
#define ERR_Owner_Fan(id)    208+id
#define ERR_Owner_EEV(id)    192+id
#define ERR_Owner_SV(id)     176+id
#define ERR_Owner_Hint         0

#define  ERR_Valid_Idle       1
#define  ERR_Valid_Cool      10
#define  ERR_Valid_Heat      20
#define  ERR_Valid_Off        7
#define  ERR_Valid_On        24
#define  ERR_Valid_Always    31
 
#define ERR_TimerClear         1    
#define ERR_CheckClear       0

#define LockCount(count)         count
#define LockTime(minute)         minute*60
#define CheckPointCount(count)   count

#define CheckErrorFor(name) u32 Check##name(u16 PARAM){
#define EndCheckError }


//#define DeclareError_0  TdefSSError 
#define DeclareError_0    ToutDefSSError 
#define DeclareError_1    TcmSSError
#define DeclareError_2    TaoSSError
#define DeclareError_3    TdSSError
#define DeclareError_4    TsSSError
#define DeclareError_5    InvIpmError             //B1
#define DeclareError_6    InvCompUpFailError      //B4
#define DeclareError_7    InvIpmCurrentCheckError //B5
#define DeclareError_8    InvIpmTempAdcError      //B7
#define DeclareError_9    LPSWError               //P9--49
#define DeclareError_10   HPSWError               //P6--46
#define DeclareError_11   TdHighError       //排气温度过高 C4
#define DeclareError_12   InvIpmTempHighError   //b9
#define DeclareError_13   Fan1SpeedError    //

//#define DeclareError_13   FanComErr     //Tdef与Tcm共同故障 
#define DeclareError_14   TcmHighError      //P1---41
#define DeclareError_15   EepromError             //EEPROM故障  h6 -- 26
#define DeclareError_16   INVCompComErr         //压缩机通讯故障  LC---5C
#define DeclareError_17   InvCompOverloadError          //压缩机过载  L2 --- BC
#define DeclareError_18   NW_CommErr
#define DeclareError_19   Fan2SpeedError
#define DeclareError_20   FanComErr
#define DeclareError_21   InvIpmVoltageLowError
#define DeclareError_22   PsSError
#define DeclareError_23   PdSError

extern void RstAllOutdoorError(void);
/**********************************************************************************/
/**********************************************************************************/

#include "DeclareErrorMacro.h"
#endif

