/*!< STM32F10x Standard Peripheral Library old types (maintained for legacy purpose) */
#ifndef EnumTypesDefined
#define EnumTypesDefined

typedef enum{
  MD_IDLE = 0,
  MD_COOL = 1,
  MD_HEAT = 2,
} ModeType;

typedef enum{
  RS_INITIAL    = 0,
  RS_ERROROFF   = 1,
  RS_THERMOFF   = 2,
  RS_STARTUP    = 3,
  RS_NORMAL     = 4,
  RS_OILRETURN  = 5,
  //RS_DEFROST    = 6,  
  RS_HEAT_DEFROST = 6, //制热化霜,0
  RS_OILBAL       = 7, //预留室外机之间均油状态 1
  RS_PUMPDOWN     = 8, //冷媒排除 1
  RS_COOL_DEFROST = 9  //制冷化霜,0
} RsValType;

#define bar      *100 //精度 0.01 bar
#define degree   *10  //精度 0.1 度 0
#define redegree /10  //精度 0.1 度 0
#define Amp      *10  //精度 0.1 安 0
#define pls      *1   //精度   1 pls
#define rps      *10  //精度 0.1 rps
#define rpm      *1   //精度   1 rpm

#endif

