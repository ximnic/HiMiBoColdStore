#ifndef MODBUS_RTU_H
#define MODBUS_RTU_H

#include "mytypedefine.h"
#include "ModbusCommDrv.h"
#include "SysTimer.h"

enum
{
    MB_INIT = 0,    //初始状态 0
    MB_IDLE = 1,    //空闲状态 0
    MB_RECV = 2,    //接收状态 0
    MB_PROS = 3,    //数据处理状态 0
    MB_SEND = 4     //发送状态 0
};


enum
{
    NO_ERR,
};


enum
{
    MATCH_TEST,  //数据信息验证 0
    DATA_CHCK,   //数据校验 0
    DATA_PDU,    //数据处理 0
    DATA_TRANS,  //数据发送装载 0
}; 


enum
{
    ADDR_NOT_MATCH,
    FUN_CODE_NOT_MATCH,
    FUN_CODE_MATCH,
    NORMAL,
};

enum
{
    NOT_FINISH,
    SEND,
    NO_NEED_SEND,
};

enum
{
    BROADCAST,
    SINGLE
};
    
typedef struct
{
	u16 HuidaPkgCnt;
	s16 HuidaPkgIdx;
	u16 HuidaCrc;
	u32 HuidaLength;
	u16 HuidaID;
	u16 HuidaVersion;
    u8 fsl_write_fail;
    u32 fw_addr_offset;
	s32 fw_formal_offset;
    u32 file_len;
    u32 req_addr_offset;
    u16 file_checksum;
    u8 updating_flag;
    u8 fw_write_buf[256];
    char file_checksum_rev[5];
    TTMR* UpdateTimerOut;
}ota_param_t;

//输入寄存器数组 0
//#define INPUT_REG_MAX_NUM    54 //orig,Leo
#define INPUT_REG_MAX_NUM     62 //append,Leo
#define INPUT_REG_START_ADDR   1
#define INPUT_REG_END_ADDR     INPUT_REG_START_ADDR+INPUT_REG_MAX_NUM

//保持寄存器数组 0
#define HOLD_REG_MAX_NUM       600
#define HOLD_REG_START_ADDR    0
#define HOLD_REG_END_ADDR      HOLD_REG_MAX_NUM+HOLD_REG_START_ADDR

extern u16* pInputReg;
extern u16* pHoldReg;
extern u8 CmdSendFlag;
extern u8 CmdRcvFlag;
extern u8 ModbusComNotOK;
extern u8 SendCmdEnable;

//检测UART接收缓存中的数据是否符合 0
extern u8 ModbusCheck(const u8 *psrc, u8 *pdst);

//modbus初始化 0

extern void Mb_Init(void*  pUartCfg);
extern void MbSlvServe(void* pMbCfg,u8 ComTypeState);
extern void ModbusParamUpdata(void);
extern void WaitReSet(void);

#endif


