#ifndef ModbusCommDrv_H
#define ModbusCommDrv_H

#include "mytypedefine.h"

//硬件定义  0

#define F1   0
#define F8   1

//传递的数据位  0
#define DATA_NO_USE    0x00
#define DATA_SYN_MODE  0x01
#define DATA_7BIT      0x04
#define DATA_8BIT      0x05
#define DATA_9BIT      0x06

//停止位选择 0
#define ONE_BIT        0x00
#define TWO_BIT        0x10

//校验方式 0
#define NO_CHECK       0x00
#define ODD_CHECK      0x40
#define Even_CHECK     0x60

//中断等级 0
#define  NO_INT        0x00
#define  INT_LVL1      0x01
#define  INT_LVL2      0x02
#define  INT_LVL3      0x03
#define  INT_LVL4      0x04
#define  INT_LVL5      0x05
#define  INT_LVL6      0x06
#define  INT_LVL7      0x07

//Com1接收缓冲区的数据长度 0
#define  COM1_Q_REV_BUF_SIZE  8
#define  COM1_REV_BUF_SIZE    200

//Com1发送缓冲区数组长度 0
#define  COM1_SEND_BUF_SIZE   200

//Com0接收缓冲区的数据长度 0
#define  COM0_Q_REV_BUF_SIZE  COM1_Q_REV_BUF_SIZE
#define  COM0_REV_BUF_SIZE    COM1_REV_BUF_SIZE

//Com0发送缓冲区数组长度 0
#define  COM0_SEND_BUF_SIZE   COM1_SEND_BUF_SIZE

//串口名称0
#define COM1             1

//最大的串口个数 0
#define MAX_COMM_NUM     2


//异常超时时间 0
#define MAX_TIMEOUT      5

//接收完成超时时间 0
#define RCV_TIMEOUT      30

//串口底层接收数据结构 0
typedef struct
{
    u8 UartSem;            //Uart信号量 0

    u8 UartRevQBufSize;    //串口接收队列长度 0
    u8 *UartQBufStart;     //串口接收队列起始地址 0
    u8 *UartQBufEnd;       //串口接收队列终止地址 0
    u8 *UartQBufIn;        //串口接收队列输入地址(如接收中断,UartQBufIn++) 
    u8 *UartQBufOut;       //串口接收队列输出地址(如从接收队列读出数据,UartQBufOut++) 

    u8 *UartRevBufStart;   //串口接收起始地址 0
    u8  UartRevNum;        //串口接收数量(动态的,每从接收队列读出数据,UartRevNum++) 
    u8 UartRevBufSize;     //串口接收长度(串口大小) 
}   UartRevTCB_type;

//串口底层发送数据结构 0
typedef struct
{
    u8 UartSendBufSize;    //串口发送长度 0
    u8 UartSendNum;        //串口发送数据数量 0
    u8 *UartSendBufStart;  //串口发送起始 00
    u8 *UartSendBufOut;    //串口发送输出地址(动态,每发送一个字节,UartSendBufOut++) 

}   UartSendTCB_type;

//MODBUS参数初始化部分数据结构 0
typedef struct
{
	u8 ComStatus;
	u16 Timer;
    UartRevTCB_type  *p_RevTCB;  //接收控制块指针 0
    UartSendTCB_type *p_SendTCB; //发送控制块指针 0
}   UartCfg_type;

//外部变量 00

extern UartCfg_type     *pCOM1_CfgTCB;
extern UartRevTCB_type  *pCOM1_RevTCB;
extern UartSendTCB_type *pCOM1_SendTCB;  
extern UartCfg_type     *pCOM0_CfgTCB;
extern UartRevTCB_type  *pCOM0_RevTCB;
extern UartSendTCB_type *pCOM0_SendTCB;  

//Uart硬件初始化 0

extern void UartCfgInit(u8 comStatus,                //串口工作状态(Idle/Work)0
                    UartRevTCB_type*  comRevTcb,    //接收控制块指针 0
                    UartSendTCB_type* comSendTcb,   //发送控制块指针 00
                    void*  pUartCfg
                    );               

//extern void UartInit(void *pMbCfg);


//UartTCB注册,在硬件初始化之前调用 0
extern void UartTCB_Reg(void);

//UartRevTCB复位 0
extern void UartRevTCBRst(void *pRevTCB,u8 ComTypeState);

//UartSendTCB复位0
extern void UartSendTCBRst(void *pSendTCB,u8 ComTypeState);

//#define UartRcvEn()  IN_OUT_DRIVER = 0
//#define UartSndEn()  IN_OUT_DRIVER = 1
//#define UartRevDisable() IN_OUT_DRIVER = 1

extern void UartReadQueueToRevBuf(void *pRevTCB);
extern void UartSndBegin(void* pComCfg,u8 ComTypeState);
extern void UartWriteByteToQueue(void *pRevTCB, u8 data);


#endif


