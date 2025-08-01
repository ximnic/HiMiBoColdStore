/******************** (C) COPYRIGHT ********************************************
* File Name          : M_OpMode.h
* Author             : Henry.feng
* Version            : V1.0.0
* Date               : 2011-08-17
* Description        : 整机Mode查询接口,供外部查询整台机组(室外机)当前的运行模式 
********************************************************************************/
#ifndef _MODE_MAKE_H
#define _MODE_MAKE_H
#include "mytypedefine.h"
#include "myEnumTypesDefine.h"

//声明OpMode,但该处OpMode在外部仅供查询,不允许写入！ 0
extern ModeType OpMode;

//-----声明OpMode的状态判断 0
extern void ModeMkRun(void);


//使用以下宏定义访问OpMode,防止误写引起的OpMode被篡改 0
#define OpModeIs(mode)    (FlagStatus) (mode == OpMode)
#define OpModeIsNot(mode) (FlagStatus) (mode != OpMode)
#define GetOpMode()       (OpMode)

#endif

