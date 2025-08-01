/**
*@addtogroup AUX_CAC_Driver_API
*
*/

/**
*@addtogroup PMV_Driver
*@{
*/



/**
*@file PmvBsp.h
*@brief 电子膨胀阀硬件抽象层模块,与单片机底层对接
*@details 电子膨胀阀动作的底层实现,根据各单片机而定.
分为最多8个节拍的动作以及关闭电子膨胀阀的动作：
Step1~Step8分别做8个节拍的动作函数,Shutdown为关闭的函数
*@author Kevin.Xu
*@version 1.0
*@date 2015-11-20
*/


#ifndef PMV_BSP_H
#define PMV_BSP_H

#include "mytypedefine.h"
#include "PmvDriver.h"

/**
*@defgroup PMV_HAL 电子膨胀阀HAL实现
*@detail 该模块用于电子膨胀阀动作的实体化\n
*    包括电子膨胀阀的四相八拍动作或者关闭动作\n
*    与底层相关,需要用户根据不同的单片机进行相应的底层操作\n
*    其中声明的函数必须由用户自己进行实体化
*@{
*/

#if PMV_CNT == 1
  extern void PMV1_Step1(void);
  extern void PMV1_Step2(void);
  extern void PMV1_Step3(void);
  extern void PMV1_Step4(void);
  extern void PMV1_Step5(void);
  extern void PMV1_Step6(void);
  extern void PMV1_Step7(void);
  extern void PMV1_Step8(void);
  extern void PMV1_Shutdown(void);
#endif


#if PMV_CNT == 2
  extern void PMV1_Step1(void);
  extern void PMV1_Step2(void);
  extern void PMV1_Step3(void);
  extern void PMV1_Step4(void);
  extern void PMV1_Step5(void);
  extern void PMV1_Step6(void);
  extern void PMV1_Step7(void);
  extern void PMV1_Step8(void);
  extern void PMV1_Shutdown(void);
  extern void PMV2_Step1(void);
  extern void PMV2_Step2(void);
  extern void PMV2_Step3(void);
  extern void PMV2_Step4(void);
  extern void PMV2_Step5(void);
  extern void PMV2_Step6(void);
  extern void PMV2_Step7(void);
  extern void PMV2_Step8(void);
  extern void PMV2_Shutdown(void);
#endif


#if PMV_CNT == 3
  extern void PMV1_Step1(void);
  extern void PMV1_Step2(void);
  extern void PMV1_Step3(void);
  extern void PMV1_Step4(void);
  extern void PMV1_Step5(void);
  extern void PMV1_Step6(void);
  extern void PMV1_Step7(void);
  extern void PMV1_Step8(void);
  extern void PMV1_Shutdown(void);
  extern void PMV2_Step1(void);
  extern void PMV2_Step2(void);
  extern void PMV2_Step3(void);
  extern void PMV2_Step4(void);
  extern void PMV2_Step5(void);
  extern void PMV2_Step6(void);
  extern void PMV2_Step7(void);
  extern void PMV2_Step8(void);
  extern void PMV2_Shutdown(void);
  extern void PMV3_Step1(void);
  extern void PMV3_Step2(void);
  extern void PMV3_Step3(void);
  extern void PMV3_Step4(void);
  extern void PMV3_Step5(void);
  extern void PMV3_Step6(void);
  extern void PMV3_Step7(void);
  extern void PMV3_Step8(void);
  extern void PMV3_Shutdown(void);
#endif

#if PMV_CNT == 4
  extern void PMV1_Step1(void);
  extern void PMV1_Step2(void);
  extern void PMV1_Step3(void);
  extern void PMV1_Step4(void);
  extern void PMV1_Step5(void);
  extern void PMV1_Step6(void);
  extern void PMV1_Step7(void);
  extern void PMV1_Step8(void);
  extern void PMV1_Shutdown(void);
  extern void PMV2_Step1(void);
  extern void PMV2_Step2(void);
  extern void PMV2_Step3(void);
  extern void PMV2_Step4(void);
  extern void PMV2_Step5(void);
  extern void PMV2_Step6(void);
  extern void PMV2_Step7(void);
  extern void PMV2_Step8(void);
  extern void PMV2_Shutdown(void);
  extern void PMV3_Step1(void);
  extern void PMV3_Step2(void);
  extern void PMV3_Step3(void);
  extern void PMV3_Step4(void);
  extern void PMV3_Step5(void);
  extern void PMV3_Step6(void);
  extern void PMV3_Step7(void);
  extern void PMV3_Step8(void);
  extern void PMV3_Shutdown(void);
  extern void PMV4_Step1(void);
  extern void PMV4_Step2(void);
  extern void PMV4_Step3(void);
  extern void PMV4_Step4(void);
  extern void PMV4_Step5(void);
  extern void PMV4_Step6(void);
  extern void PMV4_Step7(void);
  extern void PMV4_Step8(void);
  extern void PMV4_Shutdown(void);
#endif

#if PMV_CNT == 5
  extern void PMV1_Step1(void);
  extern void PMV1_Step2(void);
  extern void PMV1_Step3(void);
  extern void PMV1_Step4(void);
  extern void PMV1_Step5(void);
  extern void PMV1_Step6(void);
  extern void PMV1_Step7(void);
  extern void PMV1_Step8(void);
  extern void PMV1_Shutdown(void);
  extern void PMV2_Step1(void);
  extern void PMV2_Step2(void);
  extern void PMV2_Step3(void);
  extern void PMV2_Step4(void);
  extern void PMV2_Step5(void);
  extern void PMV2_Step6(void);
  extern void PMV2_Step7(void);
  extern void PMV2_Step8(void);
  extern void PMV2_Shutdown(void);
  extern void PMV3_Step1(void);
  extern void PMV3_Step2(void);
  extern void PMV3_Step3(void);
  extern void PMV3_Step4(void);
  extern void PMV3_Step5(void);
  extern void PMV3_Step6(void);
  extern void PMV3_Step7(void);
  extern void PMV3_Step8(void);
  extern void PMV3_Shutdown(void);
  extern void PMV4_Step1(void);
  extern void PMV4_Step2(void);
  extern void PMV4_Step3(void);
  extern void PMV4_Step4(void);
  extern void PMV4_Step5(void);
  extern void PMV4_Step6(void);
  extern void PMV4_Step7(void);
  extern void PMV4_Step8(void);
  extern void PMV4_Shutdown(void);
  extern void PMV5_Step1(void);
  extern void PMV5_Step2(void);
  extern void PMV5_Step3(void);
  extern void PMV5_Step4(void);
  extern void PMV5_Step5(void);
  extern void PMV5_Step6(void);
  extern void PMV5_Step7(void);
  extern void PMV5_Step8(void);
  extern void PMV5_Shutdown(void);
#endif

/**
*@} PMV_HAL
*/


#endif


/**
*
*@} PMV_Driver
*/


/**
*@} AUX_CAC_Driver_API
*
*/
