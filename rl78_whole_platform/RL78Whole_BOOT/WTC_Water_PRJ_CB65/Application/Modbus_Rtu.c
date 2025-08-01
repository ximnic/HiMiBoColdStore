#include "r_cg_macrodriver.h"
#include "mytypedefine.h"
#include "Modbus_Rtu.h"
#include "ModbusCommDrv.h"
#include "SysTimer.h"
#include "PCCom.h"
#include "PortDefine.h"
#include "CRC16.h"
#include "string.h"
#include "stdlib.h"
#include "string.h"
#include "r_cg_serial.h"
#include "EeValue1.h"
#include "LineCommDriver.h"
#include "boot_fsl_api.h"
#include "boot_pfdl.h"
#include "Flash.h"
#include "AppConfig.h"
#include "ErrorManager.h"
#include "NumProcess.h"
#include "MacroDefine.h"
#include "OutdoorProxy.h"
#include "User_SysLock_Lg.h"
#include "CoilSwControl.h"
#include "RunStsmk.h"
#include "IdrFanCtrl.h"
#include "DIO.h"
#include "OtherLoadControl.h"
#include "BitIO.h"

extern u8 const DgPCCom_Reset; 

u8 CmdSendFlag = 0;
u8 CmdRcvFlag = 0;
u8 ModbusComNotOK = 0;
u8 SendCmdEnable = 0;
static u8 SendType;
ota_param_t ota_param;

static TTMR *MbComTimerOut;
TTMR *PCComRstTimerOut;

static u8 MbSlvDataPros(void *pMbCfg, u8 ComTypeState);
static u8 MbSlvAddr(void *pMbCfg);
static u8 MbSlvDataCRCChk(void *pMbCfg);
static u8 MbDataPdu(void *pMbCfg);
static void MbAbnorPdu(void *pMbCfg, u8 AbnorCode);
static void MbSlvGetInputReg4(void *pMbCfg, u16 *pInputRegAddr);
static void MbSlvGetHoldReg3(void *pMbCfg, u16 *pInputRegAddr);
static void MbSlvSetNHoldReg16(void *pMbCfg, u16 *pInputRegAddr);
static void MbSlvSetHoldReg6(void *pMbCfg, u16 *pInputRegAddr);
static u16 MbByte2Word(u8 *pdata);

static void HuidaOtaDecode(void *pMbCfg);
static void Moer_OtaDecode(void *pMbCfg);
static void ResetOtaParam(void);
static void SetUpgradeFlag(void);

u16  InputReg[INPUT_REG_MAX_NUM]; //输入寄存器数组 0
u16 *pInputReg = InputReg;

u16 HoldReg[HOLD_REG_MAX_NUM];    //保持寄存器数组 0
u16 *pHoldReg = HoldReg;
u8 RcvFinish = 0;
#define TestModbus 1

void UartRcvEn(u8 ComTypeState)
{
  if(ComTypeState == 0)
  {
    XK_DRIVER = 0;
  }
  else
  {
    IN_OUT_DRIVER = 0;
  }
}
void UartSndEn(u8 ComTypeState)
{
  if(ComTypeState == 0)
  {
    XK_DRIVER = 1;
  }
  else
  {
    IN_OUT_DRIVER = 1;
  }
}

void UartRevDisable(u8 ComTypeState)
{
  if(ComTypeState == 0)
  {
    XK_DRIVER = 1;
  }
  else
  {
    IN_OUT_DRIVER = 1;
  }
}

void ModbusParamUpdata(void)
{
  u16 i = 0;
  u8 buff[10] = {0};
  static u8 FirstRun = 0;
  s16 s16Temp = 0;
  s8 s8Temp = 0;

  for (i = 50; i < (50+44); i++)
  {
    HoldReg[i] = E2Param.IndoorParamBuf[i - 50];
  }

  for (i = 100; i < (100 + sizeof(E2Data.Array) - 7); i++)
  {
    if(i != 336 && i != 337)
    {
      HoldReg[i] = E2Data.Array[i - 100 + 7];

      //append,Leo
      if ( i >= 202 && i <= 207 ) 
      {
        s8Temp = (s8)E2Data.Array[i - 100 + 7];
        s16Temp = s8Temp;
        s16Temp = s16Temp degree;
        //s16Temp = (s16)-40 degree; //debug,Leo
        HoldReg[i] = (u16)s16Temp;
      }
    }
    else
    {
      if(SysLock_GetLockState(&SysLockData) == 0)
      {
        HoldReg[336] = 255;
        HoldReg[337] = 255;
      }
      else
      {
        HoldReg[i] = (512 - E2Data.Array[i - 100 + 7]) * 2 + 3;
      }
    }
  }

  if(FirstRun == 0)
  {
    FirstRun = 1;

    for (i = 20; i <= 32; i++)
    {
      HoldReg[i] = 1000;
    }
    simulated_data_Init();
#if TestModbus
    Boot_FSL_Create();
    Boot_FDL_Create();
    Boot_FDL_Open();
    Boot_FDL_Read(UPDATA_MSG_ADDR, buff, UPDATA_MSG_SIZE);
    Boot_FDL_Close();
#endif
  }
}

void WaitReSet(void)
{
  if(TMR_GetVal(ota_param.UpdateTimerOut) >= 2)
  {
    //TMR_Stop(ota_param.UpdateTimerOut); //append,Leo
    CoilSwState = ALLOW_OFF;
    IU.IDs[0]._TurnOnCmd = 0; //append,Leo
    IU.IDs[0]._ThermoOn = 0; //append,Leo
    if((XCT_GetCurVal(&INVComp) == 0) && (XCT_GetCurVal(&DCFan1) == 0) && (XCT_GetCurVal(&DCFan2) == 0))
    {
      while(1);
    }
  }
}

void MbSlvServe(void *pMbCfg, u8 ComTypeState)
{
  UartCfg_type *p_this = (UartCfg_type *)pMbCfg;
  static u8 slv_data_pros = 0;
  u8 i = 0;
  static u16 u16PCComRstCnt = 0;
  
  TMR_Start(MbComTimerOut);

#if 0
  TMR_Start(PCComRstTimerOut); 
  if (TMR_GetVal(PCComRstTimerOut) >= 15)
  {
    if ( DgPCCom_Reset ) 
    {
      TMR_SetVal(PCComRstTimerOut, 0);
      pDgLed4->setBlink(3);
      CommType = 0;
      return;
    }
  }
#endif

  if (TMR_GetVal(MbComTimerOut) >= 60)
  {
    TMR_Stop(MbComTimerOut);
    TMR_SetVal(MbComTimerOut, 0);
    ModbusComNotOK = 1;
  }
  else
    ModbusComNotOK = 0;

  if (ModbusComNotOK == 1)
  {
    for (i = 20; i <= 32; i++)
    {
      HoldReg[i] = 1000;
    }
    ModbusComNotOK = 0;
    if(ComTypeState == 1)
      CommType = 1;
  }

  if (p_this->ComStatus == MB_INIT)
  {
    if(ComTypeState == 0)
    {
      R_UART0_Stop();
      R_UART0_Start();
    }
    else
    {
      R_UART1_Stop();
      R_UART1_Start();
    }

    UartRevTCBRst(p_this, ComTypeState);
    UartSendTCBRst(p_this, ComTypeState);
    UartRcvEn(ComTypeState);             //允许接收 0
    p_this->Timer = 0;

    p_this->ComStatus = MB_IDLE;
  }
  else if (p_this->ComStatus == MB_IDLE)
  {
    UartReadQueueToRevBuf(p_this->p_RevTCB);

    if (p_this->p_RevTCB->UartRevNum > 0)
    {
      p_this->Timer = 0;
      p_this->ComStatus = MB_RECV;
    }
    else
    {
      if (p_this->Timer > 6000)
      {
        p_this->ComStatus = MB_INIT;
        //UartRcvEn();             //允许接收 0
        //p_this->Timer = 0;
      }
    }
  }
  else if (p_this->ComStatus == MB_RECV)
  {
    if (p_this->Timer <= 10)
    {
      UartReadQueueToRevBuf(p_this->p_RevTCB);
    }
    else
    {
      if (p_this->p_RevTCB->UartRevNum >= 5)
      {
        //禁止串口接收 0
        UartRevDisable(ComTypeState);
        slv_data_pros = MbSlvDataPros(p_this, ComTypeState);
        p_this->ComStatus = MB_PROS;
        p_this->Timer = 0;
      }
      else
      {
        p_this->ComStatus = MB_INIT;
      }
    }
  }
  else if (p_this->ComStatus == MB_PROS)
  {
    if (slv_data_pros == SEND)
    {
      //启动发送功能 0
      UartSndEn(ComTypeState);
      UartRevDisable(ComTypeState);
      if (p_this->Timer >= 5)
      {
        p_this->ComStatus = MB_SEND;
        UartSndBegin(p_this, ComTypeState);
        p_this->Timer = 0;
      }
    }
    else if (slv_data_pros == NO_NEED_SEND)
    {
      if (p_this->Timer >= 5)
        p_this->ComStatus = MB_INIT;
    }
  }
  else if (p_this->ComStatus == MB_SEND)
  {
    //发送数据是否完成判断 00
    if (p_this->p_SendTCB->UartSendNum == 0)
    {
      TMR_SetVal(MbComTimerOut, 0);
      if (p_this->Timer >= 10)
        p_this->ComStatus = MB_INIT;
    }
  }
}

void Mb_Init(void  *pUartCfg)
{
  UartCfg_type *p_this = (UartCfg_type *)pUartCfg;
  
  ResetOtaParam();
  if (TMR_NULL == MbComTimerOut)
    MbComTimerOut = TMR_Get(TMR_1SEC, TMR_DIR_INC, TMR_STATE_RUNNING, 0);
  if (TMR_NULL == PCComRstTimerOut)
    PCComRstTimerOut = TMR_Get(TMR_1SEC, TMR_DIR_INC, TMR_STATE_RUNNING, 0);

  if (TMR_NULL == ota_param.UpdateTimerOut)
    ota_param.UpdateTimerOut = TMR_Get(TMR_1SEC, TMR_DIR_INC, TMR_STATE_RUNNING, 0);
  TMR_Stop(ota_param.UpdateTimerOut);

  UartTCB_Reg();
}

//从机数据处理函数 0
//功能： 1、数据地址类信息测试(地址是否匹配、功能码是否匹配) 0
//       2、数据校验(CRC校验) 0
//       3、数据解析(根据功能码选择处理的函数) 0
//       4、发送数据装载 0
//输入：接收缓存数组 REVBUF[]
//输出：ERR——与MODBUS码匹配 0
//返回：NO_NEED_SEND/SEND/NOT_FINISH(处理完成且无需发送/处理完成且发送/未处理完成) 0

u8 MbSlvDataPros(void *pMbCfg, u8 ComTypeState)
{
  UartCfg_type *p_this = (UartCfg_type *)pMbCfg;
  u8 rtn_state = 0;
  
  SendType = SINGLE;
  
  if(ComTypeState == 0)
    LineCommFrameCRCCheck(p_this->p_RevTCB->UartRevBufStart, p_this->p_RevTCB->UartRevNum);

  if (MbSlvDataCRCChk(p_this))
  {
    if (MbDataPdu(p_this))
    {
      rtn_state = SEND;
    }
    else
    {
      rtn_state = NO_NEED_SEND;
    }
  }
  else
  {
    rtn_state = NO_NEED_SEND;
  }
  return rtn_state;
}

u16 crc_data;
u16 crc_data1;
//名称：CRC校验判断 0
//功能：判断收到的数据的CRC校验与收到的校验和是否一致 0
//返回：1/0(一致/不一致)0
u8 MbSlvDataCRCChk(void *pMbCfg)
{
  UartCfg_type *p_this = (UartCfg_type *)pMbCfg;

  crc_data = (u16) (*(p_this->p_RevTCB->UartRevBufStart + p_this->p_RevTCB->UartRevNum - 2));
  crc_data = (crc_data << 8) | (u16) (*(p_this->p_RevTCB->UartRevBufStart + p_this->p_RevTCB->UartRevNum - 1));

  if (crc_data == GetCRC16(p_this->p_RevTCB->UartRevBufStart, p_this->p_RevTCB->UartRevNum - 2))
  {
    return 1;
  }
  crc_data1 = GetCRC16(p_this->p_RevTCB->UartRevBufStart + 1, p_this->p_RevTCB->UartRevNum - 3);
  if (crc_data == crc_data1)  //晖达要少一个 0
  {
    return 1;
  }
  else
  {
    return 0;
  }
}

u8 MbDataPdu(void *pMbCfg)
{
  UartCfg_type *p_this = (UartCfg_type *)pMbCfg;
  u8 *pdata = p_this->p_RevTCB->UartRevBufStart;
  u8 data = *(p_this->p_RevTCB->UartRevBufStart);
  u8 data1 = *(p_this->p_RevTCB->UartRevBufStart + 1);
  u8 cmd = *(p_this->p_RevTCB->UartRevBufStart + 3);
  
#if TestModbus
  if (0x5A == data && (cmd == 0x91 || cmd == 0x92))
  {
    HuidaOtaDecode(p_this);
    return 1;
  }
  else if(0x5A == data && MACHINE_ADDR == (*pdata))
  {
    Moer_OtaDecode(p_this);
    return 1;
  }
  //进行数据解析操作 0
  else
#endif
    if ((data1 == 3 || data1 == 4 || data1 == 6 || data1 == 16) && *pdata == 1)
    {
      //检查功能码对应的代码是否正确 0
      switch ((*(pdata + 1)))
      {
        case 4: //读单个输入寄存器 0
          MbSlvGetInputReg4(p_this, InputReg);
          break;     
        case 3: //读多个寄存器 0
          MbSlvGetHoldReg3(p_this, HoldReg);
          break;     
        case 6: //写holding register
          MbSlvSetHoldReg6(p_this, HoldReg);
          break;
        case 16: //写多个保持寄存器 0
          MbSlvSetNHoldReg16(p_this, HoldReg);
          break;     
        default:
          break;
      }

      return 1;
    }
    else
    {
      return 0;
    }
}

u16 Get16BitCusum(u8 *buf, u16 num)
{
  u16 cusum, cnt;
  for(cusum = 0, cnt = 0; cnt < num; cnt++)
  {
    cusum += buf[cnt];
  }

  return(cusum);
}

static void RespOta(void *pMbCfg, u8 cmd, u8 status, u16 req_num, u32 offset)
{
#if 0
  u16 checkcrc;
  UartCfg_type *p_this = (UartCfg_type *)pMbCfg;

  *(p_this->p_SendTCB->UartSendBufStart) = 0x01;
  *(p_this->p_SendTCB->UartSendBufStart + 1) = (u8)((UPDATA_STATUS_RESP == cmd) ? 0xFF : 0xEE);
  *(p_this->p_SendTCB->UartSendBufStart + 2) = 0x06;
  if(UPDATA_STATUS_RESP == cmd)
  {
    *(p_this->p_SendTCB->UartSendBufStart + 3) = 0x00;
    switch(status)
    {
      case UPDATE_SUCESS:
        *(p_this->p_SendTCB->UartSendBufStart + 4) = 0x00;
        break;
      case UPDATE_FAIL:
        *(p_this->p_SendTCB->UartSendBufStart + 4) = 0x01;
        break;
      case CRC_FAIL:
        *(p_this->p_SendTCB->UartSendBufStart + 4) = 0x02;
        break;
      case UPDATE_CANCEL:
      default:
        *(p_this->p_SendTCB->UartSendBufStart + 4) = 0xBC;
        break;
    }

    *(p_this->p_SendTCB->UartSendBufStart + 5) = 0x00;
    *(p_this->p_SendTCB->UartSendBufStart + 6) = 0x00;
    *(p_this->p_SendTCB->UartSendBufStart + 7) = 0x00;
    *(p_this->p_SendTCB->UartSendBufStart + 8) = 0x00;
  }
  else
  {
    *(p_this->p_SendTCB->UartSendBufStart + 3) = (u8)(offset >> 24);
    *(p_this->p_SendTCB->UartSendBufStart + 4) = (u8)(offset >> 16);
    *(p_this->p_SendTCB->UartSendBufStart + 5) = (u8)(offset >> 8);
    *(p_this->p_SendTCB->UartSendBufStart + 6) = (u8)(offset & 0xff);
    *(p_this->p_SendTCB->UartSendBufStart + 7) = (u8)(req_num >> 8);
    *(p_this->p_SendTCB->UartSendBufStart + 8) = (u8)(req_num & 0xff);
  }

  checkcrc = GetCRC16(p_this->p_SendTCB->UartSendBufStart, 9);
  *(p_this->p_SendTCB->UartSendBufStart + 9) = (u8)(checkcrc >> 8);
  *(p_this->p_SendTCB->UartSendBufStart + 10) = (u8)(checkcrc & 0xff);
  p_this->p_SendTCB->UartSendNum = 11;
  if(UPDATE_SUCESS == status)
  {
    TMR_Start(ota_param.UpdateTimerOut);
  }

#endif
}

static void ResetOtaParam(void)
{
  ota_param.HuidaPkgIdx = -1;
  ota_param.fw_addr_offset = 0;
  ota_param.req_addr_offset = 0;
  ota_param.file_len = 0;
  ota_param.req_addr_offset = 0;
  ota_param.file_checksum = 0xffff;
  ota_param.updating_flag = 0;
  ota_param.fw_formal_offset = -1;
}

static void SetUpgradeFlag(void)
{
  pfdl_status_t ret;
  u8 FDL_buf[UPDATA_MSG_SIZE] = {0};

  DI();
  Boot_FDL_Open();
  ret = Boot_FDL_Erase(UPDATA_MSG_BlockID);
  if(PFDL_OK == ret)
  {
    FDL_buf[0] = 0xAA;
    FDL_buf[1] = 0x01;
    FDL_buf[2] = (uint8_t)(ota_param.HuidaLength >> 24);
    FDL_buf[3] = (uint8_t)(ota_param.HuidaLength >> 16);
    FDL_buf[4] = (uint8_t)(ota_param.HuidaLength >> 8);
    FDL_buf[5] = (uint8_t)(ota_param.HuidaLength & 0xff);
    FDL_buf[6] = (uint8_t)(ota_param.file_checksum >> 8);
    FDL_buf[7] = (uint8_t)(ota_param.file_checksum);
    FDL_buf[8] = (uint8_t)(Get16BitCusum(FDL_buf, 8));
    FDL_buf[9] = 0x55;

    ret = Boot_FDL_Write(UPDATA_MSG_ADDR, FDL_buf, UPDATA_MSG_SIZE);
    if (PFDL_OK == ret)
    {
      ota_param.fsl_write_fail = 0;
    }
    else
    {
      ota_param.fsl_write_fail = 1;
    }
  }
  else
  {
    ota_param.fsl_write_fail = 1;
  }
  Boot_FDL_Close();
  EI();

  TMR_Start(ota_param.UpdateTimerOut);
}

///////////////////////////////////////////////////////////////////////////////


//#define BUF_START_ADDR 0xFFFE0000     //缓存起始地址 0
//#define APP_START_ADDR 0xFFFC0400     //APP起始地址 0
//#define BUF_START_BLOCK FLASH_CF_BLOCK_63 //缓存起始BLOCK
//#define APP_START_BLOCK FLASH_CF_BLOCK_127  //APP起始BLOCK

#define BUF_BLOCK_NUM 56
#define MAX_WRITE_SIZE 256

#define FW_INF_ADDR 0x100000
/////////////////////////////////////////////////////////////////////////////////

u8 flash_ret1;
u8 *pdata;
u32 AddrG;
u32 AddrG2;

u8 TestData222[31] = {0x31, 0x31, 0x20, 0x32, 0x32, 0x20, 0x33, 0x33, 0x20, 0x34, 0x34, 0x20, 0x35, 0x35, 0x20, 0x36,
                      0x36, 0x20, 0x37, 0x37, 0x20, 0x38, 0x38, 0x20, 0x39, 0x39, 0x20, 0x31, 0x30, 0x0d, 0x0a
                     };
static void HuidaOtaDecode(void *pMbCfg)
{
  //////////////////////////////////////////////////////////////////////////////////
  UartCfg_type *p_this = (UartCfg_type *)pMbCfg;
  u8 cmd = *(p_this->p_RevTCB->UartRevBufStart + 3);
  u16 dataLength = *(p_this->p_RevTCB->UartRevBufStart + 4);
  u8 *fw_write_buf_ptr = (u8 *)ota_param.fw_write_buf;
  u8 pkgLength;
  u16 nowIdx;
  u16 od_i;
  static u16 fw_buf_cnt = 0;
  u16 checkcrc;
  u8 ret = 0;
  u8 i = 0;
  pdata = (p_this->p_RevTCB->UartRevBufStart + 5);

  if (cmd == 0x91)
  {
    if (dataLength == 0x13)
    {
      ota_param.HuidaID = ((u16)(*pdata) << 8) + (*(pdata + 1));
      ota_param.HuidaVersion = ((u16)(*(pdata + 2)) << 8) + (*(pdata + 3));
      ota_param.HuidaLength = ((u32)(*(pdata + 4)) << 24) + ((u32) * (pdata + 5) << 16) + ((u32) * (pdata + 6) << 8) + (u32) * (pdata + 7);
      ota_param.HuidaPkgCnt = ((u16)(*(pdata + 8)) << 8) + (*(pdata + 9));
      ota_param.HuidaCrc = ((u16)(*(pdata + 10)) << 8) + (*(pdata + 11));
      ota_param.file_checksum = 0xFFFF;
      ota_param.HuidaPkgIdx = -1;
      ResetOtaParam();
      fw_buf_cnt = 0;

      ret = Boot_FSL_Erase(FW_START_BLOCK, FW_BLOCK_NUM);
      if(FSL_OK == ret)
      {
        ota_param.updating_flag = 1;
      }
      else
      {
        ota_param.updating_flag = 0;
      }
      /*
      clrpsw_i();
      flash_ret1 = R_FLASH_Open();
      if(FLASH_SUCCESS == flash_ret1)
      {
      flash_ret1 = R_FLASH_Erase(BUF_START_ADDR,BUF_BLOCK_NUM); //总共擦除56块
      if(FLASH_SUCCESS == flash_ret1)
      {
      //OtaResponse(0x99);
      ota_param.fsl_write_fail = 0;
      }
      else
      {
      ota_param.fsl_write_fail = 1;
      }
      }
      flash_ret1 = R_FLASH_Close();
      setpsw_i();
      */
    }
  }
  else if ((cmd == 0x92) && (ota_param.updating_flag))
  {
    pkgLength = (u8)(dataLength - 9);
    nowIdx = ((u16)(*pdata) << 8) + (*(pdata + 1));

    if ((ota_param.HuidaPkgIdx + 1) == nowIdx)
    {
      ota_param.HuidaPkgIdx = nowIdx;

      for(od_i = 0; od_i < pkgLength; od_i++)
      {
        *(fw_write_buf_ptr + fw_buf_cnt) = *(pdata + od_i + 2);
        fw_buf_cnt++;

        if (fw_buf_cnt >= MAX_WRITE_SIZE)
        {
          //clrpsw_i();
          //flash_ret1 = R_FLASH_Open();

          ret = Boot_FSL_Write((FW_START_ADDR + ota_param.fw_addr_offset), ota_param.fw_write_buf, 64);
          AddrG = FW_START_ADDR;
          AddrG2 = FW_START_ADDR + ota_param.fw_addr_offset;

          // flash_ret1 = R_FLASH_Write((uint32_t)(&ota_param.fw_write_buf[0]),(ota_param.fw_addr_offset+BUF_START_ADDR),MAX_WRITE_SIZE);
          ret = 0;
          if(ret != 0)
            //if(FSL_OK!=ret)
          {
            ota_param.fsl_write_fail = 1;
            fw_buf_cnt -= od_i;
            nowIdx --;
            ota_param.HuidaPkgIdx --;
            //setpsw_i();
            break;
          }
          else
          {
            ota_param.fsl_write_fail = 0;
            fw_buf_cnt = 0;
            ota_param.fw_addr_offset += MAX_WRITE_SIZE;

            for(i = 0; i < MAX_WRITE_SIZE - 1; i++)
              ota_param.fw_write_buf[i] = 0xFF;
            //setpsw_i();
          }

        }
      }

      ota_param.file_checksum = GetCRC16_acla((pdata + 2), pkgLength, ota_param.file_checksum);

      if (ota_param.HuidaPkgIdx == ota_param.HuidaPkgCnt - 1)
      {
        if (fw_buf_cnt > 0)
        {
          //clrpsw_i();
          //flash_ret1 = R_FLASH_Open();
          ret = Boot_FSL_Write((FW_START_ADDR + ota_param.fw_addr_offset), ota_param.fw_write_buf,  (((u8)fw_buf_cnt / 4) + 1));

          // flash_ret1 = R_FLASH_Write((uint32_t)(&ota_param.fw_write_buf[0]),(ota_param.fw_addr_offset+BUF_START_ADDR),MAX_WRITE_SIZE);
          // ret=0;

          if(ret != 0)
            //if(FSL_OK!=ret)
          {
            ota_param.fsl_write_fail = 1;
            fw_buf_cnt -= od_i;
            nowIdx --;
            ota_param.HuidaPkgIdx --;
          }
          else
          {
            ota_param.fsl_write_fail = 0;
            fw_buf_cnt = 0;
            ota_param.fw_addr_offset += fw_buf_cnt;
            ota_param.updating_flag = 0;

            if(ota_param.file_checksum == ota_param.HuidaCrc)
              SetUpgradeFlag();
          }
        }
        else
        {
          ota_param.fsl_write_fail = 0;
          ota_param.updating_flag = 0;
          if(ota_param.file_checksum == ota_param.HuidaCrc)
            SetUpgradeFlag();
        }

        if (ota_param.fsl_write_fail == 0 && ota_param.file_checksum == ota_param.HuidaCrc)
        {
          fw_buf_cnt = 0;
          ota_param.file_len = ota_param.HuidaLength + 2;
          TMR_SetVal(ota_param.UpdateTimerOut, 0);
        }
      }
    }
    /*
        for(od_i=0;od_i<6;od_i++)
        {
            *(p_this->p_SendTCB->UartSendBufStart + od_i) = *(p_this->p_RevTCB->UartRevBufStart + od_i);
        }
    */

    *p_this->p_SendTCB->UartSendBufStart = 0x5A;
    *(p_this->p_SendTCB->UartSendBufStart + 1) = 0x01;
    *(p_this->p_SendTCB->UartSendBufStart + 2) = 0xF1;
    *(p_this->p_SendTCB->UartSendBufStart + 3) = 0x93;
    *(p_this->p_SendTCB->UartSendBufStart + 4) = 11;
    if (ota_param.HuidaPkgIdx == -1)
    {
      ota_param.HuidaPkgIdx = 0;
    }
    *(p_this->p_SendTCB->UartSendBufStart + 5) = (u8)(ota_param.HuidaPkgIdx >> 8);
    *(p_this->p_SendTCB->UartSendBufStart + 6) = (u8)ota_param.HuidaPkgIdx;
    *(p_this->p_SendTCB->UartSendBufStart + 7) = 0;
    *(p_this->p_SendTCB->UartSendBufStart + 8) = 0;
    checkcrc = GetCRC16(p_this->p_SendTCB->UartSendBufStart + 1, 8);
    *(p_this->p_SendTCB->UartSendBufStart + 9) = (u8)(checkcrc >> 8);
    *(p_this->p_SendTCB->UartSendBufStart + 10) = (u8)(checkcrc & 0xff);
    p_this->p_SendTCB->UartSendNum = 11;

  }
}

static void Moer_OtaDecode(void *pMbCfg)
{

}

//函数名称：MbSlvGetInputReg4-
//函数功能：从机响应主机读取输入寄存器请求(0x04)0
//          具体为：从机解析接收到的数据并发送对于缓存中相应的数据给主机 0
//函数参数：pMbCfg为串口配置控制块 0
//          pInputRegAddr为从机保存输入缓存的首地址 0
//返回：    无 0
void MbSlvGetInputReg4(void *pMbCfg, u16 *pInputRegAddr)
{
  UartCfg_type *p_this = (UartCfg_type *)pMbCfg;
  u16 i = 0;
  u16 j = 0;
  
  u16 addr = MbByte2Word(p_this->p_RevTCB->UartRevBufStart + 2) + 1;
  u16 length = MbByte2Word(p_this->p_RevTCB->UartRevBufStart + 4);

  //地址判断 00
  if (    addr >= INPUT_REG_START_ADDR
          && addr <= INPUT_REG_END_ADDR
          && (addr + length) <= INPUT_REG_END_ADDR)
  {
    //数量判断 0
    if (length <= INPUT_REG_MAX_NUM)
    {
      //写入地址 0
      *p_this->p_SendTCB->UartSendBufStart = 1;
      //写入功能码 0
      *(p_this->p_SendTCB->UartSendBufStart + 1) = 4;
      //写入字节数量 0
      *(p_this->p_SendTCB->UartSendBufStart + 2) = (u8)length * 2;
      //写入寄存器值 0
      for (i = 0; i < length; i++)
      {
        j = addr - INPUT_REG_START_ADDR + i;
        *(p_this->p_SendTCB->UartSendBufStart + 3 + i * 2) = (u8)(InputReg[j] >> 8);
        *(p_this->p_SendTCB->UartSendBufStart + 4 + i * 2) = (u8)(InputReg[j] & 0x00ff);
      }
      //CRC校验 0
      i = GetCRC16(p_this->p_SendTCB->UartSendBufStart, 3 + * (p_this->p_SendTCB->UartSendBufStart + 2));
      *(p_this->p_SendTCB->UartSendBufStart + 4 + * (p_this->p_SendTCB->UartSendBufStart + 2)) = (u8)(i & 0x00ff);
      *(p_this->p_SendTCB->UartSendBufStart + 3 + * (p_this->p_SendTCB->UartSendBufStart + 2)) = (u8)((u16)i >> 8);
      //设置待发送的字节数 0
      p_this->p_SendTCB->UartSendNum = *(p_this->p_SendTCB->UartSendBufStart + 2) + 5;
    }
    else
    {
      MbAbnorPdu(p_this, 0x03);
    }
  }
  else
  {
    MbAbnorPdu(p_this, 0x02);
  }
}

//函数名称：MbSlvGetHoldReg3 0
//函数功能：从机响应主机设置保持寄存器请求(0x03) 0
//          具体为：从机解析接收到的数据并响应主机 0
//函数参数：pMbCfg为串口配置控制块 0
//          pInputRegAddr为从机保存输入缓存的首地址 0
//返回：    无 0
void MbSlvGetHoldReg3(void *pMbCfg, u16 *pInputRegAddr)
{
  UartCfg_type *p_this = (UartCfg_type *)pMbCfg;
  u16 i, j;

  u16 addr = (u16)MbByte2Word(p_this->p_RevTCB->UartRevBufStart + 2);
  u8 length = (u8)MbByte2Word(p_this->p_RevTCB->UartRevBufStart + 4);
  
  //地址判断 --
  if ( addr >= HOLD_REG_START_ADDR
       && addr <= HOLD_REG_END_ADDR
       && (addr + length) <= HOLD_REG_END_ADDR)
  {
    //数量判断 --
    if (length <= HOLD_REG_MAX_NUM)
    {
      //写入地址 --
      *p_this->p_SendTCB->UartSendBufStart = 1;
      //写入功能码 --
      *(p_this->p_SendTCB->UartSendBufStart + 1) = 3;
      //写入字节数量 --
      *(p_this->p_SendTCB->UartSendBufStart + 2) = length * 2;
      //写入寄存器值 --
      for (i = 0; i < length; i++)
      {
        j = addr - HOLD_REG_START_ADDR + i;
        *(p_this->p_SendTCB->UartSendBufStart + 3 + i * 2) = (u8)(HoldReg[j] >> 8);
        *(p_this->p_SendTCB->UartSendBufStart + 4 + i * 2) = (u8)(HoldReg[j] & 0x00ff);
      }
      //CRC校验 --
      i = GetCRC16(p_this->p_SendTCB->UartSendBufStart, 3 + * (p_this->p_SendTCB->UartSendBufStart + 2));
      *(p_this->p_SendTCB->UartSendBufStart + 4 + * (p_this->p_SendTCB->UartSendBufStart + 2)) = (u8)(i & 0x00ff);
      *(p_this->p_SendTCB->UartSendBufStart + 3 + * (p_this->p_SendTCB->UartSendBufStart + 2)) = (u8)(i >> 8);
      //设置待发送的字节数 --
      p_this->p_SendTCB->UartSendNum = *(p_this->p_SendTCB->UartSendBufStart + 2) + 5;
    }
    else
    {
      MbAbnorPdu(p_this, 0x03);
    }
  }
  else
  {
    MbAbnorPdu(p_this, 0x02);
  }
}

void MbSlvSetHoldReg6(void *pMbCfg, u16 *pInputRegAddr)
{
  UartCfg_type *p_this = (UartCfg_type *)pMbCfg;
  u16 i = 0;
  u16 addr2 = 0;
  u8 Temp = 0;
  s8 s8Temp = 0;
  s16 s16Temp = 0;
  u16 u16Temp = 0;
  u16 addr = (u16)MbByte2Word(p_this->p_RevTCB->UartRevBufStart + 2);
  //u8 length = (u8)MbByte2Word(p_this->p_RevTCB->UartRevBufStart + 4);
  u16 length = (u16)MbByte2Word(p_this->p_RevTCB->UartRevBufStart + 4);
  
  //地址判断 --
  if (  (addr >= HOLD_REG_START_ADDR
         && (addr <= HOLD_REG_END_ADDR)))
  {
    i = MbByte2Word(p_this->p_RevTCB->UartRevBufStart + 4); //寄存器值 --

    if ( addr == 1 && i == 0xF1 )
    {
      SwType.SwTest = 1; //自检,0
    }
    else
      HoldReg[addr] = i;
    
    if (addr <= 7)
    {
      //数据传递 --
      i = length;  //寄存器值 --
      HoldReg[addr - HOLD_REG_START_ADDR] = i;
      SendCmdEnable = 1;

      //if (*(pHoldReg + 2) != E2Data1.IndoorDataValue.CoolTemprSetMem) 
#if 0
      if (1)
      {
        //E2Data1.IndoorDataValue.CoolTemprSetMem = (u8) * (pHoldReg + 2); 
        E2Data1.IndoorDataValue.CoolTemprSetMem = HoldReg[2]; 
        FlashParam = 1;
      }
#endif
    }
    else if ( addr == 8 )
    {
      //TMR_SetVal(TMR_INVTotalOn, HoldReg[addr]*60);
      //XCT_SetManualVal(&SV2, 1);
    }
    else if ( addr == 9 )
    {
      //TMR_SetVal(TMR_INVOnOff, HoldReg[addr]*60);
      //XCT_SetManualVal(&SV2, 1);
    }
    //else if (addr >= 50 && addr <= 90)
    else if (addr >= 50 && addr <= 98)
    {
      E2Param.IndoorParamBuf[addr - 50] = (u8)HoldReg[addr];
      SaveE2ParamFlg = 1;
    }
    else if (addr >= 100 && addr < (100 + sizeof(E2Data.Array) - 7))
    {
      addr2 = addr - 100 + 7;
      if(addr2 == 243 || addr2 == 244 || addr2 == 245)
      {
        Temp = (u8)HoldReg[addr];
        Temp = (u8)CheckPasswordData((u8)addr2, Temp);
        if(Temp)
        {
          E2Data.Array[addr - 100 + 7] = (u8)HoldReg[addr];
          SaveE2DataFlg = 1;
        }
        else
          HoldReg[addr] = (512 - E2Data.Array[addr2]) * 2 + 3;
      }
      else if ( addr >= 202 && addr <= 207 ) //append,Leo
      {
        u16Temp = HoldReg[addr];
        s16Temp = (s16)u16Temp;
        s16Temp /= 10;
        s8Temp = (s8)s16Temp;
        E2Data.Array[addr - 100 + 7] = (u8)s8Temp;
        SaveE2DataFlg = 1;
      }
      else
      {
        E2Data.Array[addr - 100 + 7] = (u8)HoldReg[addr];
        SaveE2DataFlg = 1;
      }
    }
    //数据响应 --
    //memcpy(p_this->p_SendTCB->UartSendBufStart, p_this->p_RevTCB->UartRevBufStart, 8);
    ByteCpy(p_this->p_SendTCB->UartSendBufStart, p_this->p_RevTCB->UartRevBufStart, 8);
    p_this->p_SendTCB->UartSendNum = 8;
  }
  else
  {
    MbAbnorPdu(p_this, 0x02);
  }
}

//函数名称：MbSlvSetNHoldReg16--
//函数功能：从机响应主机设置保持寄存器请求(0x10)--
//          具体为：从机解析接收到的N个数据并响应主机 --
//函数参数：pMbCfg为串口配置控制块 --
//          pInputRegAddr为从机保存输入缓存的首地址 --
//返回：    无 --
void MbSlvSetNHoldReg16(void *pMbCfg, u16 *pInputRegAddr)
{
  UartCfg_type *p_this = (UartCfg_type *)pMbCfg;
  u16 i = 0;
  u16 addr = (u16)MbByte2Word(p_this->p_RevTCB->UartRevBufStart + 2);
  u16 length = (u16)MbByte2Word(p_this->p_RevTCB->UartRevBufStart + 4);
  u16 addr2 = 0;
  u8 Temp = 0;
  
  //地址判断 -
  if (    addr >= HOLD_REG_START_ADDR
          && addr <= HOLD_REG_END_ADDR
          && (length + addr) <= HOLD_REG_END_ADDR)
  {
    //寄存器数量判断 --
    if (   length <= HOLD_REG_MAX_NUM
           && ((u16) * (p_this->p_RevTCB->UartRevBufStart + 6)) == length * 2)
    {
      i = MbByte2Word(p_this->p_RevTCB->UartRevBufStart + 4); //寄存器值 -

      //数据接收 -
      for (i = 0; i < length; i++)
      {
        HoldReg[MbByte2Word(p_this->p_RevTCB->UartRevBufStart + 2) - HOLD_REG_START_ADDR + i]
          = MbByte2Word(p_this->p_RevTCB->UartRevBufStart + 7 + i * 2);
        //SendCmdEnable = 1;
      }

      //从机响应 -
      //memcpy(p_this->p_SendTCB->UartSendBufStart,p_this->p_RevTCB->UartRevBufStart, 6);
      ByteCpy(p_this->p_SendTCB->UartSendBufStart, p_this->p_RevTCB->UartRevBufStart, 6);
      //CRC校验,这里触摸屏与MODBUS标准有出入 -
      i = GetCRC16(p_this->p_SendTCB->UartSendBufStart, 6);
      *(p_this->p_SendTCB->UartSendBufStart + 7) = (u8)(i & 0x00ff);
      *(p_this->p_SendTCB->UartSendBufStart + 6) = (u8)(i >> 8);
      //设置待发送的字节数 -
      p_this->p_SendTCB->UartSendNum = 8;

      for (i = addr; i < addr + length; i++)
      {
        if (i <= 7)
        {
          SendCmdEnable = 1;
        }
        else if (i >= 50 && i <= 90)
        {
          E2Param.IndoorParamBuf[i - 50] = (u8)HoldReg[i];
          SaveE2ParamFlg = 1;
        }
        else if (i >= 100 && i < (100 + sizeof(E2Data.Array) - 7))
        {
          addr2 = i - 100 + 7;
          if(addr2 == 243 || addr2 == 244 || addr2 == 245)
          {
            Temp = (u8)HoldReg[i];
            Temp = (u8)CheckPasswordData((u8)addr2, (unsigned char)Temp);
            if(Temp)
            {
              E2Data.Array[i - 100 + 7] = (u8)HoldReg[i];
              SaveE2DataFlg = 1;
            }
            else
              HoldReg[i] = (512 - E2Data.Array[addr2]) * 2 + 3;
          }
          else
          {
            E2Data.Array[i - 100 + 7] = (u8)HoldReg[i];
            SaveE2DataFlg = 1;
          }
        }
      }
    }
    else
    {
      MbAbnorPdu(p_this, 0x03);
    }
  }
  else
  {
    MbAbnorPdu(p_this, 0x02);
  }
}

//从机异常回应处理 -
//函数功能: 从机发现主机数据异常时要回应的信息预装 -
//函数参数：pMbCfg为串口配置控制块 -
//          AbnorCode为异常响应代码 -
//返回：    无-
void MbAbnorPdu(void *pMbCfg, u8 AbnorCode)
{
  u16 i = 0;

  UartCfg_type *p_this = (UartCfg_type *)pMbCfg;
  //写入从机地址 -
  *p_this->p_SendTCB->UartSendBufStart     = 1;
  //写入线圈功能代码 -
  *(p_this->p_SendTCB->UartSendBufStart + 1) = 0x80 | *(p_this->p_RevTCB->UartRevBufStart + 1);
  //写入异常码 -
  *(p_this->p_SendTCB->UartSendBufStart + 2) = AbnorCode;
  //写入CRC校验码 -
  i = GetCRC16(p_this->p_SendTCB->UartSendBufStart, 3);
  *(p_this->p_SendTCB->UartSendBufStart + 4) = (u8)(i & 0x00ff);
  *(p_this->p_SendTCB->UartSendBufStart + 3) = (u8)(i >> 8);
  //设置待发送的字节数 -
  p_this->p_SendTCB->UartSendNum = 5;
}

u16 MbByte2Word(u8 *pdata)
{
  u16 i = 0;
  
  //i = (u16)(*pdata);
  //i = i << 8 | *(pdata + 1);
  
  i = *pdata;
  i <<= 8;
  i += *(pdata+1);
  
  return (i);
}

