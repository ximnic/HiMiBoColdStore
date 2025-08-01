/*!< STM32F10x Standard Peripheral Library old types (maintained for legacy purpose) */


#ifndef OldTypesDefined
#define OldTypesDefined

//#include "r_cg_macrodriver.h"
#include "myEnumTypesDefine.h"

typedef signed long s32;
typedef signed int  s16; 
//typedef signed short  s16; 
typedef signed char s8;

typedef const signed long   sc32;  
typedef const signed int    sc16; 
//typedef const signed short    sc16; 
typedef const signed char   sc8;
typedef volatile signed long  vs32;
typedef volatile signed int   vs16;  
//typedef volatile signed short   vs16; 
typedef volatile signed char  vs8;

typedef volatile const signed long  vsc32;  
typedef volatile const signed int   vsc16;  
//typedef volatile const signed short   vsc16; 
typedef volatile const signed char  vsc8; 

typedef unsigned long u32;
typedef unsigned int  u16; 
//typedef unsigned short  u16; 
typedef unsigned short  u16_t; 
typedef unsigned char u8;
typedef unsigned char BOOL;

typedef const unsigned long   uc32;  
typedef const unsigned int    uc16;  
//typedef const unsigned short    uc16; 
typedef const unsigned char   uc8;  

typedef volatile const unsigned long  vu32;
typedef volatile const unsigned int   vu16;  
//typedef volatile const unsigned short   vu16; 
typedef volatile const unsigned char   vu8;

typedef volatile const unsigned long  vuc32;  /*!< Read Only */
typedef volatile const unsigned int   vuc16;  /*!< Read Only */   
//typedef volatile const unsigned short   vuc16; 
typedef volatile const unsigned char  vuc8;  /*!< Read Only */

typedef enum {RESET = 0, SET = !RESET} FlagStatus,ITStatus;
typedef enum {DISABLE = 0, ENABLE = !DISABLE} FunctionalState;
#define IS_FUNCTIONAL_STATE(STATE) (((STATE) == DISABLE) || ((STATE) == ENABLE))

typedef enum {ERROR = 0, SUCCESS = !ERROR} ErrorStatus;

#define U8_MAX     ((u8)255)
#define S8_MAX     ((s8)127)
#define S8_MIN     ((s8)-128)
#define U16_MAX    ((u16)65535u)
#define S16_MAX    ((s16)32767)
#define S16_MIN    ((s16)-32768)
#define U24_MAX    ((u32)0xffffffuL)
#define U32_MAX    ((u32)4294967295uL)
#define S32_MAX    ((s32)2147483647)
#define S32_MIN    ((s32)-2147483648)

    /* maximum values of exact-width unsigned integer types */
#define UINT8_MAX                   255
#define UINT16_MAX                65535
#define UINT32_MAX           4294967295u

#endif

#ifndef MYTYPEDEFINE_EXTRA
#define MYTYPEDEFINE_EXTRA
typedef union{
  struct{
          char _0:1;
          char _1:1;
          char _2:1;
          char _3:1;
          char _4:1;
          char _5:1;
          char _6:1;
          char _7:1;
  }BIT;
char BYTE;
} BIT_BYTE;


#define NULL (0)

#endif

