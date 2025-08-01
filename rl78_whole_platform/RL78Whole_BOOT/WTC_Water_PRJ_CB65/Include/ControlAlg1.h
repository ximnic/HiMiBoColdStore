#ifndef CONTROLALGO_INCLUDE
#define CONTROLALGO_INCLUDE
#include <stdint.h>

/*************************************************************************************************/
/*************************************************************************************************/
/* PID算法配置结构 */
typedef struct
{
    struct
    {
        int16_t Range_Min;     // 下限
        int16_t Range_Max;     // 上限
        int16_t DeadRange_Min; // 下限
        int16_t DeadRange_Max; // 上限
    } Err,DErr;
    uint16_t Cd_Mul;          // Kp
    uint16_t Cd_Div;		  // Kd
    uint16_t Gain_Mul;        // Gain 分子
		uint16_t Gain_Div;	      // Gain 分母
} TPIDConfig;

/* Fuzzy算法配置结构 */
typedef struct
{
    int16_t MinErrStep;       // Err的最小值 
    int16_t MaxErrStep;       // Err的最大值 
    int16_t MinDErrStep;      // DErr的最小值
    int16_t MaxDErrStep;      // DErr的最大值
    uint8_t IsACS:1;          // Anticentrosymmetric  中心对称
    uint8_t StepLength;       // 计算步长或精度  百分比
    const int16_t* pTable;    // Fuzzy表格id
    uint16_t Gain_Mul;        // Gain 分子
		uint16_t Gain_Div;	      	// Gain 分母
}  TFuzzyConfig;

/* 其它控制算法结构 */
typedef struct
{
    int32_t (*GetControlValue)(void);
} TNormalConfig;

/* 算法配置结构 */
typedef union
{
    TPIDConfig PID;
    TFuzzyConfig Fuzzy;
    TNormalConfig Normal;
} TAlgConfig;

/* 控制对象参数结构 */
typedef struct
{                               
    int16_t IsReset;            // 标识
    int16_t Err;
    int16_t DErrCorrection;     // 修正值
    int16_t MinValue;           // 最小值
    int16_t MaxValue;           // 最大值
    uint16_t Gain_Mul;          // 分子部分
    uint16_t Gain_Div;          // 分目部分
		uint16_t Cd_Mul;
		uint16_t Cd_Div;
} TObjParam;

/* 执行器参数结构 */
typedef struct
{
    int16_t IsReset;            // 复位算法标识
    int16_t CurrentPos;         // 执行器当前位置
    int16_t MinPos;             // 执行器的最小位置
    int16_t MaxPos;             // 执行器的最大位置
} TActParam;

/* 执行器数据结构体 
 *
 */
struct _TActuator;
typedef struct _TActuator TActuator;
struct _TActuator
{
    /* 初始化函数, 增加并设置控制对象 */    
    void (*const Init)(void);

    /* 增加控制对象,不能超过初始化时的个数,id相同时,后来者覆盖前者 
     * 参数id：控制对象的id
     * 参数sel_rule：取CA_SEL_ISO(独立控制),CA_SEL_INC(增方向),CA_SEL_DEC(减方向),
     */
    void (*const AddNewObj)(uint8_t id,uint8_t sel_rule);

    /* 设置控制对象的算法 */    
    void (*const ConfigObj)(uint8_t id,uint8_t type,TAlgConfig *pConfig); 

    /* 设置微分延迟 
     * @param delay      采用提前多少个控制间隔的微分
     * @param inflexion  判断参数拐点的参数精度
     * @param buffer     在使用本功能的模块里分配的保存Err的缓冲区,长度delay+2
     */    
    void (*const SetDErrDelay)(uint8_t id,uint8_t delay, int16_t *buffer);
    
    /* 使能或禁能控制对象 */
    void (*const SetObjState)(uint8_t id,uint8_t enabled);                    
    
    /* 复位控制对象,下次微分为零 
     * 同时调用控制对象的GetObjParam,通知这个函数将其静态变量复位
     */
    void (*const ResetObj)(uint8_t id); 
    /* 复位全部控制对象和执行器对象
     * 同时调用GetActParam和控制对象的GetObjParam,通知这两个函数将各自的静态变量复位
     */
    void (*const Reset)(void);

    /* 开始新一轮计算    
     * 计算之前,调用Restart更新执行器的当前位置及极限位置,并设置到第一个算法
     * 若在执行器的控制对象集合里还有可以计算的对象,返回0,否则返回非零值
     */
    int16_t (*const Restart)(void);
    
    /* 一个控制对象进行计算输出 
     * 计算之前,必须调用Restart更新执行器的当前位置及极限位置,否则不能进行本次计算
     * 返回计算结果
     */
    int16_t (*const DoObj)(uint8_t id);
    
    /* 下一个控制对象计算输出,必须发生在Restart之后 
     * 若在执行器的控制对象集合里还有可以计算的对象,返回0,否则返回非零值
     */     
    int16_t (*const DoNext)(void);      

    /* 全部控制对象进行计算输出,计算之前,不必调用Restart 
     * 返回计算结果
     */    
    int16_t (*const DoAll)(void);
    
    /* 汇总一轮计算的结果
     * 返回计算结果
     * 说明:
     * —— 对于组合控制(参与组合控制的对象是CA_GROUPED,不是CA_ISOLATED)的几种计算输出的方案：
     *   1. DoAll,直接得到汇总了的最后结果
     *   2. Restart -> DoNext -> DoNext -> ... ->GetFinal,得到最后结果 
     *   3. Restart -> DoObj(第1个id)-> DoObj(第2个id)-> ... -> >GetFinal,得到最后结果
     *   4. Restart -> r1=DoObj(第1个id)-> r2=DoObj(第2个id)-> ... ->自己分析r1,r2,..., 汇总得到最后结果
     *  计算之前,用SetObjState设定控制对象使能或禁能,ResetObj设定取消首次微分项
     *  计算前调用Restart是为了初始化当前位置(调用GetActParam),算法计算得到增量值,再加上当前位置才是绝对位置
     *  因此若想得到增量值,在GetActParam中将当前位置写为0即可。
     *  DoAll里面运行了初始化过程,所以不必再Restart
     *  孤立的控制对象(CA_ISOLATED)不参与组合控制,调用DoAll函数或DoNext函数时忽略这类对象,不进行计算     
     * —— 对于孤立控制(控制对象是CA_ISOLATED)的计算输出的方案：
     *  1.  r = DoObj(对象的id),得到控制器输出的增量值,再加上当前值后就是最后的输出,而且要自己判断输出范围是否越界
     */
    int16_t (*const GetFinal)(void);            
                                             
    const void* pBuf[2];           /* 私有数据缓冲区 */ 
    uint16_t  FinalID;             /* 最终起控制作用的对象ID */
    int16_t   FinalResult;         /* 最终起控制结果 */
};

/* 定义执行器对象
 * 
 * 传入的两个变量：执行器变量名,包含的控制对象最大个数(不大于31)
 *
 * 定义执行器对象后,需要针对该执行器实现三个函数：
 *
 *   1. static void 执行器名_GetObjParam(uint8_t id,TObjParam* p);
 *      调用时传来的偏差和极限输出都是无效值,增益为初始化设定的值(非上次的值)
 *      调用时传递的TObjParam*的IsReset为非零值时,表示复位或重新计算     
 *      在返回的p中设置对应算法的偏差值,增益和控制输出的最值
 *      返回的偏差设为无效值时,将停止计算,并将结果设为无效(CA_INVALID_VALUE)
 *      返回的极限输出设为无效值时,将不进行输出范围检查     
 *      返回的增益等于无效值时,采用初始化时的值
 *      对于预定义的模糊控制,其最终增益等于内部默认值乘以本次设定值,其他的控制算法一律替换掉初始化时的值,但不保存
 *
 *   2. static void 执行器名_GetActParam(TActParam* p);
 *      调用时传来的当前值和极限输出是上次调用时设定的值
 *      调用时传递的TActParam*的IsReset为非零值时,表示复位或重新计算
 *      在返回的p中设置执行器的当前位置,最大位置,最小位置(针对汇总全部控制对象之后的值)
 *      返回的极限输出设为无效值(CA_INVALID_VALUE)时,将不进行输出范围检查 
 *      返回的当前值为设无效值时,将不能进行全部控制对象的计算
 *
 *   3. static void 执行器名_Init(void);
 *      设置算法集和各个算法对象的参数
 *      可以采用 AddNewAlg 和 ConfigAlg 函数设置各个算法对象
 */
#define CreateActuator(actuator,obj_count)                           \
    static void actuator##_Init(void);                               \
    static void actuator##_AddNewObj(uint8_t,uint8_t);               \
    static void actuator##_ConfigObj(uint8_t,uint8_t,TAlgConfig*);   \
    static void actuator##_GetObjParam(uint8_t,TObjParam*);          \
    static void actuator##_GetActParam(TActParam*);                  \
    static void actuator##_ConfigObj(uint8_t id,uint8_t type,TAlgConfig *pConfig); \
    static void actuator##_SetDErrDelay(uint8_t id,uint8_t delay,int16_t *buf);    \
    static void actuator##_SetObjState(uint8_t id,uint8_t enabled);                \
    static void actuator##_ResetObj(uint8_t id);                     \
    static void actuator##_Reset(void);                              \
    static int16_t actuator##_Restart(void);                         \
    static int16_t actuator##_DoObj(uint8_t id);                     \
    static int16_t actuator##_DoAll(void);                           \
    static int16_t actuator##_DoNext(void);                          \
    static int16_t  actuator##_GetFinal(void);                       \
    static const struct                                              \
    {                                                                \
        uint8_t      Size;          /* 控制对象缓冲区大小 */          \
        uint8_t      Res1;          /* 保留              */          \
        uint16_t     Res2;          /* 保留              */          \
        void (*const GetObjParam)(uint8_t id,TObjParam*);            \
        void (*const GetActParam)(TActParam*);                       \
    } actuator##_ConstData = {                                       \
       obj_count, 0, 0,                                              \
       actuator##_GetObjParam,    /* 查询偏差,极限输出,增益 */     \
       actuator##_GetActParam };  /* 查询输出当前值,极限输出 */     \
    static uint32_t actuator##_buf[obj_count*9+2];                   \
    static TActuator actuator = {                                    \
        actuator##_Init,          /* 初始化函数 */                    \
        actuator##_AddNewObj,     /* 增加控制对象 */                  \
        actuator##_ConfigObj,     /* 设置控制对象的算法 */            \
        actuator##_SetDErrDelay,  /* 设置微分延迟 */                  \
        actuator##_SetObjState,   /* 使能或禁能控制对象 */            \
        actuator##_ResetObj,      /* 复位控制对象,下次微分为零 */    \
        actuator##_Reset,         /* 复位全部控制对象 */              \
        actuator##_Restart,       /* 开始新一轮计算 */                \
        actuator##_DoObj,         /* 一个控制对象计算输出 */          \
        actuator##_DoNext,        /* 下一个控制对象计算输出 */        \
        actuator##_DoAll,         /* 全部控制对象计算输出 */          \
        actuator##_GetFinal,      /* 汇总一轮计算的结果 */            \
       {&actuator##_ConstData,    /* 私有数据缓冲区(ROM) */           \
        actuator##_buf},          /* 私有数据缓冲区(RAM) */           \
        0,0};                     /* 最终参与控制的对象ID和结果 */    \
    void CA_AddNewObj(TActuator*,uint8_t,uint8_t);                   \
    void CA_ConfigObj(TActuator*,uint8_t,uint8_t,TAlgConfig*);       \
    void CA_SetDErrDelay(TActuator*,uint8_t,uint8_t,int16_t*);       \
    void CA_SetObjState(TActuator*,uint8_t,uint8_t);                 \
    void CA_ResetObj(TActuator*,uint8_t);                            \
    void CA_Reset(TActuator*);                                       \
    int16_t CA_Restart(TActuator*);                                  \
    int16_t CA_DoObj(TActuator*,uint8_t);                            \
    int16_t CA_DoNext(TActuator*);                                   \
    int16_t CA_DoAll(TActuator*);                                    \
    int16_t CA_GetFinal(TActuator *pActuator);                       \
    static void actuator##_AddNewObj(uint8_t i,uint8_t s)            \
    {                                                                \
        CA_AddNewObj(&actuator,i,s);                                 \
    }                                                                \
    static void actuator##_ConfigObj(uint8_t i,uint8_t t,TAlgConfig *p){CA_ConfigObj(&actuator,i,t,p);}    \
    static void actuator##_SetDErrDelay(uint8_t i,uint8_t d,int16_t *p){CA_SetDErrDelay(&actuator,i,d,p);} \
    static void actuator##_SetObjState(uint8_t id,uint8_t enabled){CA_SetObjState(&actuator,id,enabled);}  \
    static void actuator##_ResetObj(uint8_t id){CA_ResetObj(&actuator,id);}                                \
    static void actuator##_Reset(void){CA_Reset(&actuator);}                                               \
    static int16_t actuator##_Restart(void){return CA_Restart(&actuator);}                                 \
    static int16_t actuator##_DoObj(uint8_t id){return CA_DoObj(&actuator,id);}                            \
    static int16_t actuator##_DoAll(void){return CA_DoAll(&actuator);}                                     \
    static int16_t actuator##_DoNext(void){return CA_DoNext(&actuator);}                                   \
    static int16_t actuator##_GetFinal(void){return CA_GetFinal(&actuator);}
    
/* 控制无效或参数设置无效时,返回的控制结果 */
#define CA_INVALID_VALUE  0x8000

/* AddNewObj函数的第2个参数(sel_rule)的选项宏 */
#define CA_ALONE          0   //< 独立的控制,不参与成组联合控制
#define CA_SEL_INC        1   //< 为保证系统正常工作,优先选择增大方向
#define CA_SEL_DEC        2   //< 为保证系统正常工作,优先选择减小方向

/* ConfigObj函数的第2个参数(type)的选项宏 */
#define CA_TYPE_PID       0   //< PID类型
#define CA_TYPE_FUZZY     1   //< fuzzy类型
#define CA_TYPE_NORMAL    2   //< 单一函数计算控制输出的类型

/* 预定义的Fuzzy控制ID,使用时只需设置TFuzzyConfig的模糊表格指针为下列值即可
 * 也可以设置TFuzzyConfig的gain,不设置时,务必将Gain_Mul,Gain_Div均设为1或CA_INVALID_VALUE
 * 其它设置一律将被忽略
 */
#define FuzzyIDPredefined(id) ((const int16_t*)id)
#define CAP_SatTemp       0   // 制冷蒸发温度/制热冷凝温度调频控制,温度单位0.1℃,输出能力变化与最大输出之比,单位1/4096,间隔10sec
#define CAP_TdHigh        1   // 压缩机输出排气温度保护控制,温度单位0.1℃,输出能力变化与最大输出之比,单位:1/4096,间隔4sec
#define CAP_IOVL          2   // 压缩机输出电流过高保护控制,电流单位0.1A,输出能力变化与最大输出之比, 单位:1/4096,间隔0.5sec(达到目标时)/4sec(低于目标时)
#define LEV_SH            3   // 节流膨胀阀--过热度控制,温度单位0.1℃,输出pulse/20sec
#define LEV_PsHigh        4   // 节流膨胀阀--低压压力过高保护控制,压力单位kPa,输出pulse/20sec
#define LEV_TdHigh        5   // 喷射膨胀阀--排气温度保护控制,温度单位0.1℃,输出pulse/20sec
#define LEV_SC            6   // 过冷阀--过冷度控制,温度单位0.1℃,输出pulse/20sec

/* 具有微分延迟的控制对象使用存贮缓冲区大小 */
#define ErrHistoryBufferSize(delay) delay+2

#endif

