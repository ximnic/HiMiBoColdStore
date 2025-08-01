/***********************************************************************/
/*                                                                     */
/*  FILE        :MacroDefine                                           */
/*  DESCRIPTION :宏定义文件                                            */
/*                                                                     */
/***********************************************************************/
//========测试版及验证科=======
#ifndef MACRODEFINE_INCLUDED
#define MACRODEFINE_INCLUDED
#include "mytypedefine.h"

#define UseSplitBoard 1

//#define Macro_SoftTestUsr      1   
//#define Macro_MaskCompDrvCom   1  

#define SoftTest 0

#if SoftTest
  #define SimulationIU 0
#endif

#define BebugAndWriteEE 1

#define MaskAllError 0

#define WV4Test  0

#define MACHINE_TYPE    "HMB0101"

#define LINE_LOGO_NO    2

#define MACHINE_ADDR    (0x01)

#define OU_SOFTWARE_RELEASE_VERSION (0x30)

#define SOFTWARE_YEAR   (0x25)
#define SOFTWARE_MONTH  (0x08)
#define SOFTWARE_DAY    (0x01)

#endif

