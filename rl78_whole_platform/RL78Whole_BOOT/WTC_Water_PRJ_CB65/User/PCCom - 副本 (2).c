/******************** (C) COPYRIGHT ********************************************
* File Name          : PCCom.c
* Author             : Henry.feng
* Version            : V1.0.0
* Date               : 2011-08-17
* Description        :  
********************************************************************************/
#define PCCOM_GLOBAL

#include "PCCom.h"
#include "IndoorProxy.h"
#include "OutdoorProxy.h"
#include "SysTimer.h"
#include "CRC16.h"
#include "MacroDefine.h"
#include "ErrorManager.h"
#include "BitIO.h"
#include "Sensors.h"
#include "MDMake.h"
#include "RunStsMk.h"
#include "BCDConvert.h"
#include "CHINVCompDriver.h"
#include "PmvDriver.h"
#include "DIO.h"
#include "string.h"
#include "indoorProxy.h"
#include "macrodefine.h"
#include "LockControl.h"
#include "PCBTest.h"
//#include "Modbus_Rtu.h"
#include "PCComDrv.H"
#include "PortDefine.h"
#include "FanControl.h"

#define PCComTimer      FAST_TIMER_IDX0
#define PCComPeriodTime FAST_TIMER_IDX1

#define IC487_EnableTxd(NewState)        IN_OUT_DRIVER = NewState ? 1:0;


u8 OnlineTestState = 0;

static void PCCom_FrameChk(void);
static void PCCom_SetWaitTime(const u16 XXms);
static  u16 PCCom_GetWaitTime(void);
static void PCCom_SetIC487TXState(const FunctionalState NewState);
//static u8 PackIndoorForceCmd(u8 *pBuf);
static void UnPackPCB_TEST_58H(u8 *pBuf);
static u8 NeedResponsePC = 0;
static u8 PCBTestPause = 0;
static u8 PauseEn = 0;
static TTMR* PauseTimer = NULL;
void UnpackPC_ECHO1_CAH(const u8 *pBuf);

u8 CommType = 0;       //RTU
u8 CommTypeLine_RTU = 0;   //XianKong


//收发缓冲区 0
#define cstBufferSize 100
static u8 PCTxBuffer[cstBufferSize];
#define PCRxBuffer PCTxBuffer      //Tx、Rx共用一个缓冲区,节约空间(不能同时收发) 0

TSerDllData PCCom = 
{
//       帧间隔超时3.5T         字符间隔超时1.5T     完成接收后计时  485提前切换时间  发送完485延时 0
  {(u16)(3.7 ms + 0.2 ms), (u16)(1.6 ms + 0.2 ms), (u16)(10.0 ms), (u16)(2.0 ms), (u16)(2.0 ms),}, //TimeCst Initial
  {cstBufferSize, cstBufferSize, PCTxBuffer, PCRxBuffer,},                //TRxBufCst  Initial
  COMSTS_INIT, 0, 0, 0, RESET, RESET, RECVFRAMSTS_NONE, RESET, RESET,                 //Status
  {PCCom_SetWaitTime, PCCom_GetWaitTime, PCCom_SetIC487TXState,}, //SerAppLayer
  {PCCom_Uart_Config, PCCom_Uart_StartRecv, PCCom_Uart_StopRecv, PCCom_Uart_StartTrans, PCCom_Uart_SendData, PCCom_Uart_DisableTxINT},//SerPhyLayer
};

//static u16 PCCom_FrameChkHeadCRC(const u8 *pBuf, const u8 frame_size); 
static void PCCom_TxTypeManager_Run(void);
static void UnPackPCB_TEST_58H(u8 *pBuf);

/**********************************************************
Description:PCCom 复位函数
Input:      None
Output:     None
Return:     None
**********************************************************/
void PCCom_Reset(void) 
{ 
  SetFastTmrVal(PCComPeriodTime, 2000 ms);  //上电2sec后开始发送数据 0
}

void PCCom_Run(void)
{
  SerDll1_Run(&PCCom);

  PCCom_TxTypeManager_Run();
  PCCom_FrameChk();          //接收帧的处理 0
  
  if(Errors.Affected.System > 0)   //有故障,则释放压缩机的PC控制 0
  {
    XCT_CancelManualVal(&INVComp);
  }
}

static u8 PCCom_PackPDU(u8 *pBuf)   //Pack PDU数据包 0
{
  u16 crc, len;

  pBuf[0]  = HDR_0x7E;              //HDR_0x7E 
  len      = pBuf[4];

  crc = GetCRC16(pBuf + 1, len - 3);
  pBuf[len - 2] = (u8)(crc >> 8);
  pBuf[len - 1] = (u8)crc;

  return len;
}

static void PCCom_TxTypeManager_Run(void)
{
  #define POLL_ID_CNT 1

  static u8 idx = 100;

  //总线空闲20ms后开始置位发送请求(有发送请求 或 正在发送中 或 正在接收,则推迟20ms发送数据) 0 
  if(PCCom.TranReq || RESET == PCCom.TranCmplt || RECVFRAMSTS_NONE != PCCom.RecvFramSts)
  {
    if (NeedResponsePC)
    {
      SetFastTmrVal(PCComPeriodTime, 300 ms); 
      NeedResponsePC = 0;
    }
    else if (PCBTestPause)
    {
      SetFastTmrVal(PCComPeriodTime, 10 ms); 
      NeedResponsePC = 0;
    }
    else
    {
      if(idx == 2) SetFastTmrVal(PCComPeriodTime, (u16)500 ms);  //查询PC帧,则延后300ms 
      else SetFastTmrVal(PCComPeriodTime, (u16)200 ms);   //其余状态,延后50ms 
    }
  }
  else if (0 == GetFastTmrVal(PCComPeriodTime))
  {
    if (EepTCB.SendReq && NeedResponsePC == 0 && EepTCB.Source == 0)
    {
      if ((EepTCB.StartIdx + EepTCB.Cnt - 1) <= 255)
      {
        PackECHO_EE_03H(PCTxBuffer);
        if (EepTCB.StartIdx + EepTCB.Cnt <= EepTCB.ReadingIdx)
          EepTCB.SendReq = 0;
      }
      else
      {
        EepTCB.SendReq = 0;
        NeedResponsePC = 0;
      }
    }
    else
    {
      if(idx == 0)
      {
        //if (OutdoorAttribute.WaterModulerType == NOTSURE || OutdoorAttribute.WaterModulerType == SEPARATE)
        //  PackTYP_MS_UNICAST_SL_55H(PCTxBuffer, 0); 
        //else
          PackIU_ECHO2_02H(PCTxBuffer, 1);
          
        if (IU.IDs[0]._ComCnt > 0)
          IU.IDs[0]._ComCnt--;
        idx = 1;
        //PackIU_ECHO2_02H(PCTxBuffer, 1);
      }
      else if(1 == idx)   
      {
        idx = 2;
        PackTYP_MS_UNICAST_SL_55H(PCTxBuffer, 0xCF); //点播PC  //有发送需求,  0
      }
      else if(2 == idx)   
      {
        PackMS_BRDCST1_OU_A5H(PCTxBuffer);           //广播室外机 0 
        idx = 3;
      }
      else if(3 == idx)   
      {
        idx = 4;
        PackOU_ECHO2_12H(PCTxBuffer, 0xF1, 19, 19);  //室外机应答2 参数：19-37 
      }
      else if(4 == idx)   
      {
        idx = 5;
        PackOU_ECHO2_12H(PCTxBuffer, 0xF1, 38, 17);  //室外机应答2 参数：38-52 
      }
      else
      {
        idx = 0;
        PackOU_ECHO2_12H(PCTxBuffer, 0xF1,  0, 19);  //室外机应答2 参数：0-18 
      }
    }
    
    PCCom.FrameSize = PCCom_PackPDU(PCTxBuffer);
    PCCom.TranReq = SET;                     //发送请求置位  0
  }
}

/**********************************************************
Description:PCCom 数据帧检查 
      1.调用数据帧校验函数 
      2.解码数据包,并做相应发送数据打包,置位发送请求 
      3.帧接收错误计数 
Input:      None
Output:     None
Return:     None
**********************************************************/
static void PCCom_FrameChk(void)
{
  u16 tmp16;

  if(RECVFRAMSTS_CMPT != PCCom.RecvFramSts) 
    return;
  PCCom.RecvFramSts = RECVFRAMSTS_NONE;

//  if(RESET != PCCom.IsRecvParityErr) {PCCom.IsRecvParityErr = RESET; return;}

  tmp16 = PCCom_FrameChkHeadCRC(PCRxBuffer, PCCom.FrameSize,0);

  if(/*RESET == PCCom.IsFrameNG_1dot5 && */255 != tmp16)  //帧校验、头码、校验和 都ok  
  {
    u8 *pBuf = PCRxBuffer + tmp16;

    PCCom.FrameSize = pBuf[4];
    
    switch((PCComFrameType)pBuf[3])
    {                 
    //case TYP_IU_ECHO1_01H:      if(0xF1 == pBuf[2] && ((pBuf[1] + 1) > 0 && pBuf[1] <= 63)) Unpack_ECHO1_01H(pBuf); break;
    //case TYP_IU_ECHO2_02H:      if(pBuf[1] <= 63) Unpack_ECHO2_02H(pBuf); ReceivedIdu = pBuf[1]; break;
    case TYP_PC_ECHO1_CAH:      if(0xF0 == pBuf[2] && ((pBuf[1] >= 0xF1 && pBuf[1] <= 0xF4) || pBuf[1] == 0xCF)) UnpackPC_ECHO1_CAH((const u8*)pBuf); break;
    case TYP_CC_ECHO1_C1H:      if(0xFF == pBuf[2] && ((pBuf[1] >= 0xF1 && pBuf[1] <= 0xF4) || pBuf[1] == 0xCF)) UnpackCC_ECHO1_C1H((const u8*)pBuf); break;
    //case TYP_CC_ECHO2_C2H:      if(0x00 == pBuf[2] && ((pBuf[1] >= 0xF1 && pBuf[1] <= 0xF4) || pBuf[1] == 0xCF)) UnpackCC_ECHO2_C2H(pBuf); break;
    case TYP_EE_ECHO1_B3H:    //PC发送的读取指令,用03H回复  0
      if (0xF1 == pBuf[2] && pBuf[1] == 0xCF)
      {
        UnPackEE_ECHO1_B3H((const u8*)pBuf); 
        //回复PC指令帧 0
        EepTCB.Source = 0;
        NeedResponsePC = 1;
      }
      /*
      else if (pBuf[2] == 0x00 && pBuf[1] == 0xCF)
      {
        UnPackEE_IdrECHO1_B3H(pBuf);
        NeedResponsePC = 1;
      }*/
      break; 
    case TYP_EE_ECHO1_B6H:      //PC发送的写入指令,用03H回复 0
      if (0xF1 == pBuf[2] && pBuf[1] == 0xCF)
      {
        UnPackEE_ECHO1_B6H((const u8*)pBuf);
        //回复PC指令帧 0
        EepTCB.Source = 0;
        NeedResponsePC = 1;
      }
      /*
      else if (pBuf[2] == 0x00 && pBuf[1] == 0xCF)
      {
        UnPackEE_IdrECHO1_B6H(pBuf);
        //回复PC指令帧 
        NeedResponsePC = 1;
      }*/
      break; 
    //case TYP_EE_ECHO1_B8H:      break; //这个俺先不管他  0
    //case TYP_CU_UnLock_C8H  :UnpackCU_UnLock_C8H(pBuf);break;
    //case TYPE_MS_PAUSE_CBH:   UnPack_PAUSE_CBH(pBuf); break;
    //-----集中转接板(集中开关、周定时、PC)应答帧----------------------------------------
    //case TYP_CU_ECHO1_31H:      if(0xF1 == pBuf[2] && pBuf[1] > 0xC0 && pBuf[1] <= 0xEF)   UnpackCU_ECHO1_31H(pBuf); break;
    //case TYP_MS_BRDCST1_IU_A0H:  XiankongPause = 1; break;
    case TYP_PCB_TEST_58H:      if (pBuf[1] == 0xC1 && pBuf[2] == 0xff) UnPackPCB_TEST_58H(pBuf); PCBTestPause = 1; break;
    default:;  //none operation 
    }
  }
 // else ;none operation
}

/**********************************************************
Description : PCCom 数据帧校验 
      检查开始符、数据长度、检查CRC校验 
Input:      数据/长度 
Output:     None 
Return:     头码、长度、校验和都ok,返回 头码索引号；否则返回255 
**********************************************************/
u16 PCCom_FrameChkHeadCRC(u8 *pBuf,  u8 frame_size,u8 ComData) 
{
  u16 i;
  u16 HeadIdx = 255;
  u16 crc_data;
    u16 crc_data1;
  u16 ret = HeadIdx;
  
  if(frame_size > (MXBC_0x30 + 5)) return 255;    //帧长度超出最大长度+5,则表示异常  0

     //xiankong port
   if (pBuf[0]==0x5A&&(pBuf[3] == 0x91 || pBuf[3] == 0x92))//OTA Data
   {
       crc_data = (u16) pBuf[frame_size-2];
       crc_data = (crc_data << 8) | (u16) pBuf[frame_size-1];;
       crc_data1 = GetCRC16(&pBuf[1], frame_size-3);
       
       if (crc_data == crc_data1)  //晖达要少一个 0
       {
            if(ComData==0)//4G port
                 CommType = 1;
            else if(ComData==1)//xiankong port
                CommTypeLine_RTU = 1;
            
           return 1;
       }
   }

  for(i = 0; i < frame_size; i++)
  {
    if(255 != HeadIdx)                                               //Step2：找到开始符 0 
    {                            
      i = pBuf[HeadIdx + 4];   //i为帧长度 0
      if((HeadIdx + i) <= frame_size && i >= 7 && i <= MXBC_0x30)  //Step3：长度检查7~48 
      {
        crc_data = GetCRC16(pBuf + HeadIdx + 1, i - 3);          //Step4：校验和计算 0 

        if(crc_data == (((u16)pBuf[HeadIdx + i - 2] << 8) | pBuf[HeadIdx + i - 1])) //校验和正确  0
        {
          ret = HeadIdx;
          break;
        }
        else
        {
          ret = 255;
          break;
        }
      }
      else
      {
        ret = 255;
        break;
      }
    }
    else if(HDR_0x7E == pBuf[i])  HeadIdx = i;                        //Step1：查找开始符  0
  }
  //Check For Modbus
  if (ret == 255)
  {
    HeadIdx = 255;
    i = 0;
    for(i = 0; i < frame_size; i++)
    {
      if(255 != HeadIdx)
      {
        i = frame_size;
        if ((HeadIdx + i) <= frame_size)
        {
          crc_data = GetCRC16(pBuf + HeadIdx, i - 2);
          
          if(crc_data == (((u16)pBuf[HeadIdx + i - 2] << 8) | pBuf[HeadIdx + i - 1])) //校验和正确 0 
          {
            ret = HeadIdx;
              if(ComData==0)
                            CommType = 1;
                        else  if(ComData==1)
                            CommTypeLine_RTU = 1;
            break;
          }
          else
          {
            ret = 255;
            break;
          }
        }
      }
      else if ( 1 == pBuf[i] 
            && (pBuf[i+1] == 0x03 || pBuf[i+1] == 0x06 || pBuf[i+1] == 0x04))
      {
        HeadIdx = i;
      }
    }
  }
  return ret;
}

/**********************************************************
Description:设定PC通讯Timer 
Input:      定时时间
Output:     None
Return:     None
**********************************************************/
static void PCCom_SetWaitTime(const u16 XXms)
{
  SetFastTmrVal(PCComTimer, XXms);
}

/**********************************************************
Description:查询PC通讯Timer定时时间 
Input:      None
Output:     None
Return:     PC定时时间 
**********************************************************/
static u16 PCCom_GetWaitTime(void)
{
  return GetFastTmrVal(PCComTimer);
}

/**********************************************************
Description:设定PC通讯487收发状态 
Input:      收发状态 
Output:     None
Return:     None
**********************************************************/
static void PCCom_SetIC487TXState(const FunctionalState NewState)
{
  IC487_EnableTxd(NewState);
}

void UnPackPCB_TEST_58H(u8 *pBuf)
{
  //if (ValveTestIdx != pBuf[5])
  {
  //  ValveTestIdx = pBuf[5];
  //  ValveJumpEnable = 1;
  }
  
  PauseEn = 1;
}

