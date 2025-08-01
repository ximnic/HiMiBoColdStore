#include "r_cg_macrodriver.h"
#include "mytypedefine.h"
#include "IndoorProxy.h"
#include "OutdoorProxy.h"
#include <string.h>
#include "SysTimer.h"
#include "BitIO.h"
#include "DIO.h"
#include "Sensors.h"
#include "indoorErrorManager.h"
#include "EeValue1.h"
#include "WaterFlow.h"
#include "WinterDefrostCheck.h"
#include "LineCommDriver.h"
//#include "CoilSwControl.h"
#include "PCCom.h"
//#include "Modbus_Rtu.h"
#include "MDMake.h"
#include "ErrorManager.H"
#include "Macrodefine.h"
#include "CoilSwControl.h"
#include "OutdoorProxy.h"
#include "WaterSterilized.h"
#include "Modbus_Rtu.h"
#include "RunStsMk.h"
#include "NumProcess.h"
#include "OtherLoadControl.h"
#include "SV_Control.h"
#include "PCBTest.h"

#define IDCOM_ERRCNT 4

#define TYP_MS_CMD01_00H 1
#define TYP_MS_CMD02_10H 2

static u8 HeatWaterState = 0;
//u8 DDDStae;
void IndoorInit(void)
{
  IU.IDs[0]._ComCnt = 30;
  IU.IDs[0]._Exist = SET;
  IU.IDs[0]._XkErrCode = 0;
  IU.IDs[0]._IUTerminal = 0;
  IU.IDs[0]._IUType = 0;

  //Get ON/OFF Cmd
  if (E2Param.IndoorParamValue.IsAutoRestart)
    //if (1)
  {
    if (E2Data1.IndoorDataValue.PowerMem)
    {
      IU.IDs[0]._TurnOnCmd = SET;
      LineCmdOnOff = 1;
    }
    else
    {
      IU.IDs[0]._TurnOnCmd = RESET;
      LineCmdOnOff = 0;
    }
  }
  else
  {
    IU.IDs[0]._TurnOnCmd = RESET;
  }
  
  if ( E2Data1.IndoorDataValue.TripleModeMem == AUTO_CMD ) 
  {
    IU.IDs[0]._TrpModeCmd = AUTO_CMD;
    IU.IDs[0]._TaiCmd = (s16)E2Data1.IndoorDataValue.AutoTemprSetMem;
    
    if (MyTindoor > IU.IDs[0]._TaiCmd + (s16)E2Param.IndoorParamValue.CoolTeiStartTemprDiff degree)
    {
      IU.IDs[0]._ModeCmd = MDCMD_COOL;
    }
    else if (MyTindoor < IU.IDs[0]._TaiCmd - (s16)E2Param.IndoorParamValue.HeatTeiStartTemprDiff degree)
    {
      IU.IDs[0]._ModeCmd = MDCMD_HEAT;
    }
    else
    {
      IU.IDs[0]._ModeCmd = MDCMD_COOL;
    }
  }
  else if (E2Data1.IndoorDataValue.TripleModeMem == COOL_CMD)
  {
    IU.IDs[0]._TrpModeCmd = COOL_CMD;
    IU.IDs[0]._ModeCmd = MDCMD_COOL; 
    //IU.IDs[0]._TaiCmd = (s16)((s16)E2Data1.IndoorDataValue.CoolTemprSetMem * 10); 
    IU.IDs[0]._TaiCmd = (s16)E2Data1.IndoorDataValue.CoolTemprSetMem; 
  }
  else if (E2Data1.IndoorDataValue.TripleModeMem == HEAT_CMD)
  {
    IU.IDs[0]._TrpModeCmd = HEAT_CMD;
    IU.IDs[0]._ModeCmd = MDCMD_HEAT; 
    //IU.IDs[0]._TaiCmd = (s16)((s16)E2Data1.IndoorDataValue.Heat1TemprSetMem * 10); 
    IU.IDs[0]._TaiCmd = (s16)E2Data1.IndoorDataValue.Heat1TemprSetMem; 
  }
  else if (E2Data1.IndoorDataValue.TripleModeMem == HEAT2_CMD)
  {
    IU.IDs[0]._TrpModeCmd = HEAT2_CMD;
    IU.IDs[0]._ModeCmd = MDCMD_HEAT2; 
    //IU.IDs[0]._TtankCmd = (s16)((s16)E2Data1.IndoorDataValue.Heat2TemprSetMem * 10);
    //IU.IDs[0]._TaiCmd = (s16)((s16)E2Data1.IndoorDataValue.Heat1TemprSetMem * 10);

    IU.IDs[0]._TtankCmd = (s16)E2Data1.IndoorDataValue.Heat2TemprSetMem; 
    IU.IDs[0]._TaiCmd = (s16)E2Data1.IndoorDataValue.Heat1TemprSetMem;
  }
  else if (E2Data1.IndoorDataValue.TripleModeMem == COOL_HEAT2_CMD)
  {
    IU.IDs[0]._TrpModeCmd = COOL_HEAT2_CMD;
    //IU.IDs[0]._TaiCmd = (s16)((s16)E2Data1.IndoorDataValue.CoolTemprSetMem * 10); 
    IU.IDs[0]._TaiCmd = (s16)E2Data1.IndoorDataValue.CoolTemprSetMem;
  }
  else if (E2Data1.IndoorDataValue.TripleModeMem == HEAT_HEAT2_CMD)
  {
    IU.IDs[0]._TrpModeCmd = HEAT_HEAT2_CMD;
    //IU.IDs[0]._TaiCmd = (s16)((s16)E2Data1.IndoorDataValue.Heat1TemprSetMem * 10); 
    IU.IDs[0]._TaiCmd = (s16)E2Data1.IndoorDataValue.Heat1TemprSetMem;  
  }
  else
  {
    IU.IDs[0]._TrpModeCmd = COOL_CMD;
    IU.IDs[0]._ModeCmd = MDCMD_COOL; 
    //IU.IDs[0]._TaiCmd = (s16)((s16)E2Data1.IndoorDataValue.Heat1TemprSetMem * 10);   
    IU.IDs[0]._TaiCmd = (s16)E2Data1.IndoorDataValue.CoolTemprSetMem;  

    //强制自动模式,0
    E2Data1.IndoorDataValue.AutoTemprSetMem = 0;
    E2Data1.IndoorDataValue.TripleModeMem = AUTO_CMD;
    FlashParam = 1;
  }

  //IU.IDs[0]._TtankCmd = (s16)((s16)E2Data1.IndoorDataValue.Heat2TemprSetMem * 10); 
  IU.IDs[0]._TtankCmd = (s16)E2Data1.IndoorDataValue.Heat2TemprSetMem;  
  
  E2Param.IndoorParamValue.COPTestIdx = 0;
}

static void IDModes_Run(TIDS *const pID)
{
  //Temprature
  s16 tmp_s16 = 0;
  s16 tmpCmd = 0;

  static u16 ThermoCnt = 0;
  static u16 TankStateCnt = 0;

  static u8  tFirstOn = RESET;

  if(pID->_TurnOnCmd != RESET && (pID->_TurnOnCmd != pID->_OldTurnOnCmd || pID->_ModeCmd != pID->_OldModeCmd || pID->_OldTaiCmd != pID-> _TaiCmd))
  {
    tFirstOn = SET;
  }
  if (GetIdrFault(1)) tFirstOn = SET;
  pID->_OldTurnOnCmd = pID->_TurnOnCmd;
  pID->_OldModeCmd   = pID->_ModeCmd;
  pID->_OldTaiCmd  = pID->_TaiCmd;

  //Get Run Mode
  if ( IU.IDs[0]._TrpModeCmd == (u8)AUTO_CMD ) //自动模式0
  {
    IU.IDs[0]._TaiCmd = (s16)E2Data1.IndoorDataValue.AutoTemprSetMem;
    if ( IU.IDs[0]._ModeCmd == MDCMD_COOL )
    {
      if ( MyTindoor <= IU.IDs[0]._TaiCmd - (s16)E2Param.IndoorParamValue.HeatTeiStartTemprDiff degree )
        IU.IDs[0]._ModeCmd = MDCMD_HEAT;
    }
    else if ( IU.IDs[0]._ModeCmd == MDCMD_HEAT )
    {
      if ( MyTindoor >= IU.IDs[0]._TaiCmd + (s16)E2Param.IndoorParamValue.CoolTeiStartTemprDiff degree)
        IU.IDs[0]._ModeCmd = MDCMD_COOL;
    }
    else
    {
      IU.IDs[0]._ModeCmd = MDCMD_COOL; //MDCMD_HEAT;
    }
  }
  else if ( IU.IDs[0]._TrpModeCmd == (u8)MDCMD_COOL ) //制冷模式0
  {
    IU.IDs[0]._ModeCmd = MDCMD_COOL;
    IU.IDs[0]._TaiCmd = (s16)E2Data1.IndoorDataValue.CoolTemprSetMem;
  }
  else if ( IU.IDs[0]._TrpModeCmd == (u8)MDCMD_HEAT)
  {
    IU.IDs[0]._ModeCmd = MDCMD_HEAT; 
    IU.IDs[0]._TaiCmd = (s16)E2Data1.IndoorDataValue.Heat1TemprSetMem;
  }
  else
  {
    IU.IDs[0]._ModeCmd = MDCMD_COOL;
    IU.IDs[0]._TaiCmd = (s16)E2Data1.IndoorDataValue.CoolTemprSetMem;
  }


  //Get  _DVMode------
  {
    ModeType Md_tmp; //enum
    pID->_Exist = SET;
    if((RESET != pID->_TurnOnCmd || RESET != pID->_ThermoOn) && 0 == pID->_ErrCode)
    {
      switch(pID->_ModeCmd)
      {
        case MDCMD_COOL:
          Md_tmp = MD_COOL;
          break;
        case MDCMD_HEAT:
        case MDCMD_HEAT2:
          Md_tmp = MD_HEAT;
          //Md_tmp = MD_IDLE; 
          break;
        default:
          Md_tmp = MD_IDLE;
      }
    }
    else
    {
      Md_tmp = MD_IDLE;
    }

    pID->_DVMode = Md_tmp;

    if (WinterDefrostStatus == WIN_DERST_OUT_RUN)
      pID->_DVMode = MD_HEAT;
  }

  //Get _OpMode--------
  {
    ModeType DrvMode_temp;

    DrvMode_temp = pID->_OpMode;

    //Compare Now_IndoorOpMode TotalOpMode IndoorOpModeCmd
    switch(pID->_OpMode)
    {
      case MD_IDLE:
        switch(OpMode) //Get Outdoor Op Mode
        {
          case MD_COOL:
            if(MD_COOL == pID->_DVMode) DrvMode_temp = MD_COOL;
            break;
          case MD_HEAT:
            if(MD_HEAT == pID->_DVMode) DrvMode_temp = MD_HEAT; 
            //DrvMode_temp = MD_IDLE; 
            break;
          default:
            DrvMode_temp = pID->_DVMode;
        }
        break;
      case MD_COOL:
        if(MD_COOL != pID->_DVMode || OpMode == MD_HEAT) DrvMode_temp = MD_IDLE;
        break;
      case MD_HEAT:
        if(MD_HEAT != pID->_DVMode || OpMode == MD_COOL) DrvMode_temp = MD_IDLE;
        break;
      default:
        DrvMode_temp =  MD_IDLE;
    }

    pID->_OpMode = DrvMode_temp;
  }

  //Get ThermoON
  if (  pID->_ErrCode == 0
        //&& !IdrFault.fault_Defrost   
        //&& !IdrFault.fault_TwoHigh)  
        && !IdrFault.fault_TidrLow  
        && !IdrFault.fault_TidrEmHigh) 
  {
    if (WaterSterilized)
    {
      if (IU.IDs[0]._Ttank < 55 degree)
      {
        pID->_ThermoOn = 1;
        pID->_Scode = 1;
        pID->_ModeCmd = MDCMD_HEAT2;
        ThermoCnt = 0;
      }
      else
      {
        if (!DisableIUThermoOff)
        {
          ThermoCnt = 0;
          pID->_ThermoOn = 0;
          pID->_Scode = 0;
          //DDDStae = 1;
        }
      }
    }
    else if (pID->_TurnOnCmd && MD_IDLE != pID->_DVMode)
    {
      if (pID->_DVMode == OpMode || OpMode == MD_IDLE)  //Mode OK
      {
        if (MD_HEAT == pID->_OpMode)
        {
          if (pID->_ModeCmd == MDCMD_HEAT)
          {
#if 0 
            if (E2Param.IndoorParamValue.HeatInOutWaterSelect)
              tmp_s16 = (s16)(pID->_TaiCmd - (IU.IDs[0]._Teo + (s16)((s16)E2Data.Variables.WaterOutCorrect - 10) degree));
#endif
            if(0) 
            {}
            else
              //tmp_s16 = (s16)(pID->_TaiCmd - (IU.IDs[0]._Tei + (s16)((s16)E2Data.Variables.WaterInCorrect - 10) degree)); 
              tmp_s16 = (s16)(pID->_TaiCmd - (IU.IDs[0]._Tindoor + (s16)((s16)E2Data.Variables.TindoorCorrect - 10) degree));
          }
          else
            tmp_s16 = (s16)(pID->_TtankCmd - IU.IDs[0]._Ttank);
        }
        else if (MD_COOL == pID->_OpMode)
          //tmp_s16 = (s16)((pID->_Tei + (s16)((s16)E2Data.Variables.WaterInCorrect - 10) degree) - pID->_TaiCmd); 
          //tmp_s16 = (s16)((pID->_Tindoor) - pID->_TaiCmd); 
          tmp_s16 = (s16)((pID->_Tindoor + (s16)((s16)E2Data.Variables.TindoorCorrect - 10) degree) - pID->_TaiCmd);
        else
          tmp_s16 = 3 degree;

        if (0 == pID->_ThermoOn) //---ok
        {
          if(tFirstOn != RESET)
          {
            if(    (tmp_s16 >= (s16) E2Param.IndoorParamValue.CoolTeiStartTemprDiff degree && pID->_DVMode == MD_COOL)
                   ||   (tmp_s16 >= (s16) E2Param.IndoorParamValue.HeatTeoStartTemprDiff degree && pID->_ModeCmd == MDCMD_HEAT && pID->_DVMode == MD_HEAT && E2Param.IndoorParamValue.HeatInOutWaterSelect)
                   ||   (tmp_s16 >= (s16) E2Param.IndoorParamValue.HeatTeiStartTemprDiff degree && pID->_ModeCmd == MDCMD_HEAT && pID->_DVMode == MD_HEAT && E2Param.IndoorParamValue.HeatInOutWaterSelect == 0)
                   ||   (tmp_s16 >= (s16) E2Param.IndoorParamValue.HeatTeoStartTemprDiff degree && pID->_ModeCmd == MDCMD_HEAT2 && pID->_DVMode == MD_HEAT && E2Param.IndoorParamValue.HeatInOutWaterSelect && OutdoorAttribute.HeatWaterType == NOUSE_HEATWATER)
                   ||   (tmp_s16 >= (s16) E2Param.IndoorParamValue.HeatTeiStartTemprDiff degree && pID->_ModeCmd == MDCMD_HEAT2 && pID->_DVMode == MD_HEAT && E2Param.IndoorParamValue.HeatInOutWaterSelect == 0 && OutdoorAttribute.HeatWaterType == NOUSE_HEATWATER)
                   ||   (tmp_s16 >= (s16) E2Param.IndoorParamValue.HeatWaterStartTemprDiff degree && pID->_ModeCmd == MDCMD_HEAT2 && pID->_DVMode == MD_HEAT && OutdoorAttribute.HeatWaterType == USE_HEATWATER))
            {
              if (RunSts.Val < RS_STARTUP)
              {
                if (ThermoCnt > 5 * 40)
                {
                  pID->_Scode = 5;
                  pID->_ThermoOn = 1;
                  tFirstOn = RESET;
                  ThermoCnt = 0;
                }
                else
                  ThermoCnt++;
              }
            }
          }
          else
          {
            if (MD_HEAT == pID->_OpMode && pID->_ModeCmd == MDCMD_HEAT && E2Param.IndoorParamValue.HeatInOutWaterSelect)
              //tmp_s16 = (s16)pID->_ThermoOffTempHeat - (IU.IDs[0]._Tei + (s16)((s16)E2Data.Variables.WaterInCorrect - 10) degree);
              //tmp_s16 = (s16)pID->_ThermoOffTempHeat - (IU.IDs[0]._Tindoor); 
              tmp_s16 = (s16)pID->_ThermoOffTempHeat - (IU.IDs[0]._Tindoor + (s16)((s16)E2Data.Variables.TindoorCorrect - 10) degree);
            else if (MD_HEAT == pID->_OpMode && pID->_ModeCmd == MDCMD_HEAT && E2Param.IndoorParamValue.HeatInOutWaterSelect == 0)
              //tmp_s16 = (s16)pID->_TaiCmd - (IU.IDs[0]._Tei + (s16)((s16)E2Data.Variables.WaterInCorrect - 10) degree); 
              //tmp_s16 = (s16)pID->_TaiCmd - (IU.IDs[0]._Tindoor); 
              tmp_s16 = (s16)pID->_TaiCmd - (IU.IDs[0]._Tindoor + (s16)((s16)E2Data.Variables.TindoorCorrect - 10) degree); 
            else if (MD_HEAT == pID->_OpMode && pID->_ModeCmd == MDCMD_HEAT2)
              tmp_s16 = (s16)(pID->_TtankCmd - IU.IDs[0]._Ttank);
            else if (MD_HEAT == pID->_OpMode && pID->_ModeCmd == MDCMD_HEAT2 && OutdoorAttribute.HeatWaterType == NOUSE_HEATWATER && E2Param.IndoorParamValue.HeatInOutWaterSelect == 0)
              //tmp_s16 = (s16)pID->_TaiCmd - (IU.IDs[0]._Tei + (s16)((s16)E2Data.Variables.WaterInCorrect - 10) degree); 
              //tmp_s16 = (s16)pID->_TaiCmd - (IU.IDs[0]._Tindoor); 
              tmp_s16 = (s16)pID->_TaiCmd - (IU.IDs[0]._Tindoor + (s16)((s16)E2Data.Variables.TindoorCorrect - 10) degree);
            else if (MD_HEAT == pID->_OpMode && pID->_ModeCmd == MDCMD_HEAT2 && OutdoorAttribute.HeatWaterType == NOUSE_HEATWATER && E2Param.IndoorParamValue.HeatInOutWaterSelect)
              //tmp_s16 = (s16)pID->_ThermoOffTempHeat - (IU.IDs[0]._Tei + (s16)((s16)E2Data.Variables.WaterInCorrect - 10) degree); 
              //tmp_s16 = (s16)pID->_ThermoOffTempHeat - (IU.IDs[0]._Tindoor);
              tmp_s16 = (s16)pID->_ThermoOffTempHeat - (IU.IDs[0]._Tindoor + (s16)((s16)E2Data.Variables.TindoorCorrect - 10) degree); 
            else if (MD_COOL == pID->_OpMode)
              //tmp_s16 = (s16)IU.IDs[0]._Tei + (s16)((s16)E2Data.Variables.WaterInCorrect - 10) degree - pID->_TaiCmd; 
              //tmp_s16 = (s16)IU.IDs[0]._Tindoor - pID->_TaiCmd;
              tmp_s16 = (s16)IU.IDs[0]._Tindoor + (s16)((s16)E2Data.Variables.TindoorCorrect - 10) degree - pID->_TaiCmd; 
            else
              tmp_s16 = 3 degree;

            if( (tmp_s16 >= (s16) E2Param.IndoorParamValue.CoolTeiStartTemprDiff degree && pID->_DVMode == MD_COOL)
               ||(tmp_s16 >= (s16) E2Param.IndoorParamValue.HeatTeiStartTemprDiff degree && pID->_DVMode == MD_HEAT && pID->_ModeCmd == MDCMD_HEAT)
               ||(tmp_s16 >= (s16) E2Param.IndoorParamValue.HeatWaterStartTemprDiff degree && pID->_DVMode == MD_HEAT && pID->_ModeCmd == MDCMD_HEAT2))
            {
              if (RunSts.Val < RS_STARTUP)
              {
                if (ThermoCnt > 5 * 40)
                {
                  ThermoCnt = 0;
                  pID->_Scode = 5;
                  pID->_ThermoOn = 1;
                }
                else
                {
                  ThermoCnt++;
                }
              }
            }
          }
        }
        else
        {
          if (pID->_DVMode == MD_COOL)
            tmpCmd = (s16)0 - (s16)E2Param.IndoorParamValue.CoolHeatStopTemprDiff degree;
          else if (pID->_DVMode == MD_HEAT && pID->_ModeCmd == MDCMD_HEAT)
            tmpCmd = (s16)0 - (s16)E2Param.IndoorParamValue.CoolHeatStopTemprDiff degree;
          else if (pID->_DVMode == MD_HEAT && pID->_ModeCmd == MDCMD_HEAT2)
            tmpCmd = (s16)0 - (s16)E2Param.IndoorParamValue.HeatWaterStopTemprDiff degree;
          else
            tmpCmd = (s16)0 - (s16)E2Param.IndoorParamValue.CoolHeatStopTemprDiff degree;

          if (tmp_s16 <= tmpCmd) //-2
          {
            if (!DisableIUThermoOff)
            {
              if (pID->_DVMode == MD_HEAT && pID->_ModeCmd == MDCMD_HEAT && HeatWaterState)
              {
                pID->_ThermoOn = 0;
                pID->_Scode = 0;
                ThermoCnt = 0;
                //DDDStae = 2;
              }
              else if (pID->_DVMode == MD_HEAT && pID->_ModeCmd == MDCMD_HEAT2 && HeatWaterState == 0)
              {
                pID->_ThermoOn = 0;
                pID->_Scode = 0;
                ThermoCnt = 0;
                //DDDStae = 3;
              }
              else
              {
                if (ThermoCnt > 5 * 40)
                {
                  ThermoCnt = 0;
                  pID->_ThermoOn = 0;
                  pID->_Scode = 0;
                  //DDDStae = 4;

                  if (pID->_DVMode == MD_HEAT && pID->_ModeCmd == MDCMD_HEAT)
                  {
                    //pID->_ThermoOffTempHeat = IU.IDs[0]._Tei; 
                    pID->_ThermoOffTempHeat = IU.IDs[0]._Tindoor; 
                  }
                }
                else
                {
                  ThermoCnt++;
                }
              }
            }
          }
          else
          {
            if (pID->_DVMode == MD_HEAT && pID->_ModeCmd == MDCMD_HEAT && HeatWaterState)
            {
              if (!DisableIUThermoOff)
              {
                pID->_ThermoOn = 0;
                pID->_Scode = 0;
                ThermoCnt = 0;
              }
            }
            else if (pID->_DVMode == MD_HEAT && pID->_ModeCmd == MDCMD_HEAT2 && HeatWaterState == 0)
            {
              if (!DisableIUThermoOff)
              {
                pID->_ThermoOn = 0;
                pID->_Scode = 0;
                ThermoCnt = 0;
              }
            }
          }
        }
      }
      else
      {
        if (!DisableIUThermoOff)
        {
          ThermoCnt = 0;
          pID->_ThermoOn = 0;
          pID->_Scode = 0;
          //DDDStae = 7;
        }
      }
    }
    else if (pID->_TurnOnCmd == RESET && LineCmdOnOff)  /* 未完全关机 */
    {
      if(SysPreHeat.PreHeatState)
      {

      }
      else if (WIN_DERST_OUT_RUN == WinterDefrostStatus)
      {
        pID->_ThermoOn = 1;
        pID->_Scode = 1;

        pID->_TaiCmdForDefrost = 40 degree;
        pID->_DVMode = MD_HEAT;
      }
      else if (   pID->_TrpModeCmd == COOL_HEAT2_CMD
                  || pID->_TrpModeCmd == HEAT_HEAT2_CMD
                  || pID->_TrpModeCmd == HEAT2_CMD)
      {
        pID->_ModeCmd = MDCMD_HEAT2;
        pID->_DVMode = MD_HEAT;
        tmp_s16 = (s16)(pID->_TtankCmd - IU.IDs[0]._Ttank);

        tmpCmd = (s16)0 - (s16)E2Param.IndoorParamValue.HeatWaterStopTemprDiff degree;


        if (0 == pID->_ThermoOn)
        {
          if (  tmp_s16 >= (s16) E2Param.IndoorParamValue.HeatWaterStartTemprDiff degree
                &&  SV_Status == SV_FOR_WATER)
          {
            if (E2Param.IndoorParamValue.PumpStopType != 3)
            {
              pID->_Scode = 5;
              pID->_ThermoOn = 1;
            }
          }
        }
        else
        {
          if (tmp_s16 <= tmpCmd)
          {
            if (!DisableIUThermoOff)
            {
              ThermoCnt = 0;
              pID->_ThermoOn = 0;
              pID->_Scode = 0;
              //DDDStae = 9;
            }
          }
        }
      }
      else
      {
        if (!DisableIUThermoOff)
        {
          ThermoCnt = 0;
          pID->_ThermoOn = 0;
          pID->_Scode = 0;
          //DDDStae = 10;
        }
      }
    }
    else if (WIN_DERST_OUT_RUN == WinterDefrostStatus)
    {
      if(SysPreHeat.PreHeatState == 0)
      {
        pID->_ThermoOn = 1;
        pID->_Scode = 1;

        pID->_TaiCmdForDefrost = 40 degree;
        pID->_DVMode = MD_HEAT;
      }
    }
    else if ( WIN_DFRST_NONE != WinterDefrostStatus
              &&  WIN_DERST_OUT_RUN != WinterDefrostStatus)
    {
      if (!DisableIUThermoOff)
      {
        pID->_ThermoOn = 0;
        pID->_Scode = 0;
        //DDDStae = 11;
      }
    }
    else  //Indoor OFF
    {
      if (!DisableIUThermoOff)
      {
        pID->_ThermoOn = 0;
        pID->_Scode = 0;
        //DDDStae = 12;
      }
    }
  }
  else
  {
    if (  WIN_DFRST_NONE != WinterDefrostStatus
          &&  WIN_DERST_OUT_RUN != WinterDefrostStatus)
    {

    }

    pID->_ThermoOn = 0;
    pID->_Scode = 0;
    //DDDStae = 13;
  }
}

void IndooorRun(void)
{
  TIDS *pID;
  static u16 XkErrCnt;
#if SimulationIU
  //Simulation_SetIU();
#endif
  pID = &IU.IDs[0];

  //if (SNS_Tin.FailureFlg)   
  if (SNS_Tindoor.FailureFlg) 
    ///IdrFault.fault_Twi = 1;
    IdrFault.fault_Tindoor = 1;
  else
    ///IdrFault.fault_Twi = 0;
    IdrFault.fault_Tindoor = 0;

  ///if (SNS_Tout.FailureFlg) 
  if (SNS_TidrFanout.FailureFlg)  
    ///IdrFault.fault_Two = 1;
    IdrFault.fault_TidrFanout = 1;
  else
    ///IdrFault.fault_Two = 0;
    IdrFault.fault_TidrFanout = 0;

  //if (SNS_Tliq.FailureFlg) 
  if (SNS_TidrEm.FailureFlg)
    IdrFault.fault_Tem = 1;
  else
    IdrFault.fault_Tem = 0;

  /*
  if ( (SNS_Ttank.FailureFlg && OutdoorAttribute.WaterModulerType == ENTIRETY)
       || (pID->_TtankErrFlg && OutdoorAttribute.WaterModulerType == SEPARATE))
  */
  if (0)
  {
    if (OutdoorAttribute.HeatWaterType == USE_HEATWATER && (E2Data.Variables.UsePressureHigh == 0))
#if SoftTest == 0
      IdrFault.fault_Ttank = 1;
#else
      IdrFault.fault_Ttank = 0;
#endif
    else
      IdrFault.fault_Ttank = 0;
  }
  else
    IdrFault.fault_Ttank = 0;

  pID->_ErrCode = GetIdrFault(1);

  if (pID->_ErrCode == 0 && Errors.Affected.System == 0)
  {
    XkErrCnt = 0;
    pID->_XkErrCode = 0;
  }
  else
  {
    XkErrCnt++;
    if (XkErrCnt >=  20 * 40)
    {
      XkErrCnt = 20 * 40;

      if (pID->_ErrCode)
      {
        pID->_XkErrCode = pID->_ErrCode;
      }
      else
      {
        pID->_XkErrCode = Errors.WorstCode;
      }
    }
    else
    {
      pID->_XkErrCode = 0;
    }
  }

  if(pID->_Exist)
  {
    //OUT Valve
    //pID->_Pump = XCT_GetCurVal(&HEATPUMP_1) ? SET : RESET; 
    //*(pInputReg + 38) = pID->_Pump; 
    pID->_IdrFan = XCT_GetCurVal(&IdrACFan) ? SET : RESET; 
    *(pInputReg + 38) = pID->_IdrFan; 
    
    //pID->_Heater = XCT_GetCurVal(&Heater)  ? SET : RESET; 
    //*(pInputReg + 39) = pID->_Heater; 
    pID->_DrainWaterHeat = XCT_GetCurVal(&DrainWaterHeat)  ? SET : RESET; 
    *(pInputReg + 39) = pID->_DrainWaterHeat;
    
    pID->_WV2A = 0; ///XCT_GetCurVal(&SVA_1)  ? SET : RESET;  
    *(pInputReg + 40) = pID->_WV2A;
    pID->_WV2B = 0; ///XCT_GetCurVal(&SVB)  ? SET : RESET;  
    *(pInputReg + 41) = pID->_WV2B;
    
    pID->_WaterHeater = 0; ///XCT_GetCurVal(&WaterHeater)  ? SET : RESET;  

    //*(pInputReg+18) = MyTliq;
    if (OutdoorAttribute.WaterModulerType == ENTIRETY || OutdoorAttribute.WaterModulerType == NOTSURE)
    {
      /* 整体式,从本机获取 */
      ///pID->_Tei = MyTei; 
      pID->_Tindoor = MyTindoor; 
      
      ///pID->_Teo = MyTeo; 

      if(E2Data.Variables.UsePressureHigh == 0)
        pID->_Ttank = MyTtank;

      //pID->_Tliq = MyTliq; 
      pID->_Tliq = MyTidrEm; 
      ///pID->_WaterFlowSw = SwType.SwFlow ? SET : RESET; 
    }

    //*(pInputReg + 6) = pID->_Tei + (s16)(((s16)E2Data.Variables.WaterInCorrect - 10) degree); 
    *(pInputReg + 6) = pID->_Tindoor + (s16)(((s16)E2Data.Variables.TindoorCorrect - 10) degree); 
    //*(pInputReg + 7) = pID->_Teo + (s16)(((s16)E2Data.Variables.WaterOutCorrect - 10) degree); 
    *(pInputReg + 7) = MyTidrFanout; 
    *(pInputReg + 9) = pID->_Ttank;
    
    *(pInputReg + 18) = pID->_Tliq;

    //pID->_IsThermoOn = (FlagStatus) pID->_ThermoOn;
    *(pInputReg) = (u16)LineCmdOnOff;
    *(pInputReg + 1) = (u16)pID->_TrpModeCmd; 
    //*(pInputReg + 1) = (u16)pID->_ColdStoreModeCmd; 
    if ( SwType.SwTest ) 
    {
      if ( PCBTestErr == 0x4A ) *(pInputReg + 1) = 0xF1; 
      else                      *(pInputReg + 1) = 0; 
    }

    //*(pInputReg + 2) = (u16)pID->_TaiCmd;  
    *(pInputReg + 2) = (u16)(pID->_TaiCmd/10); 
      
    //Input Bit
    //pID->_WatarLevel1 = WaterLvl1 ? SET:RESET;
    //pID->_WatarLevel1 = WaterLvl2 ? SET:RESET;
    pID->_DefrostSw = RESET;
    pID->_FanCoilSw = SwType.SwOnOff ? SET : RESET;
    pInputReg[32] = pID->_WaterFlowSw;
    pInputReg[33] = (WinterDefrostStatus != WIN_DFRST_NONE) ? 1 : 0;
    pID->_AntiFrostOrHighT = RESET;

    pID->_ErrCode = GetIdrFault((u8)(pID - IU.IDs));

    //Indoor ON/OFF Cmd
    if (LineCmdOnOff)
    {
      if (CoilSwState == ALLOW_OFF)
      {
        pID->_TurnOnCmd = RESET;
      }
      else if (CoilSwState == ALLOW_ON)
      {
        pID->_TurnOnCmd = SET;
      }
      else
      {
        pID->_TurnOnCmd = SET;
      }
    }
    else
    {
      pID->_TurnOnCmd = RESET;
    }

    IDModes_Run(pID);
  }
}

void UnPackIndoorCmdC1(u8 *pBuf)
{
  u8 i;
  i = pBuf[13];
  //ON - OFF
  if (pBuf[6] & 0x01)
  {
    DisableCmdUpdata = 1;
    if (i >> 7)
    {
      LineCmdOnOff = 1;
    }
    else
    {
      LineCmdOnOff = 0;
    }
    //Mode
    i = (pBuf[13] >> 4) & 0x07;
    if (i == MDCMD_COOL || i == MDCMD_HEAT)
    {
      if (i != IU.IDs[0]._ModeCmd)
      {
        FlashParam = 1;
        IU.IDs[0]._ModeCmd = (ModeCmdType)i;
      }
    }

    //Temprature
    if (IU.IDs[0]._ModeCmd == MDCMD_COOL || IU.IDs[0]._ModeCmd == MDCMD_HEAT) //Lowest  10 degree
    {
      FlashParam = 1;
      IU.IDs[0]._TaiCmd = (u16)((u16)pBuf[15] << 8) + (u16)pBuf[16];
    }
  }
}

u8 PackIU_ECHO2_02H(u8 *pBuf, const u8 ID_id)    //打包-室内机应答2
{
  u16 tmpU16;
  TIDS *pID = IU.IDs;
  pID->_ComCnt = 30;
  pBuf[0]  = 0x7E;
  pBuf[1]  = 0x80;
  pBuf[2]  = 0xD1;
  pBuf[3]  = TYP_IU_ECHO2_02H;      
  pBuf[4]  = 51;          
  pBuf[5]  = 0x00;              
  pBuf[6]  = (pBuf[4] - 9) >> 1; 
  pBuf[7] = 0;
  if(pID->_TurnOnCmd)
    pBuf[7] |= 1 << 7;
  pBuf[7] |= ((u8)pID->_ModeCmd & 0x07) << 4;
  pBuf[8]  = 0x00;
  pBuf[9] = 0;
  ///if (XCT_GetCurVal(&Heater)) pBuf[9] |= 1 << 5; 
  ///if (XCT_GetCurVal(&Heater)) pBuf[9] |= 1 << 1; 

  pBuf[10] = 0;
  pBuf[11] = 0;
  pBuf[12] = 0;

  if (WIN_DERST_OUT_RUN == WinterDefrostStatus)
    tmpU16    = 50 degree;
  else
    tmpU16      = (u16)pID->_TaiCmd;

  pBuf[13]  = (u8)(tmpU16 >> 8);
  pBuf[14]  = (u8)(tmpU16 & 0xff);

  pBuf[15] = 0;
  pBuf[16] = 0;
  if (E2Param.IndoorParamValue.COPTestIdx == 1) pBuf[16] |= 1 << 3;
  if (pID->_ThermoOn) pBuf[16] |= 1 << 2;
  if (pID->_DVMode == MD_COOL)     pBuf[16] |= 1;
  else if (pID->_DVMode == MD_HEAT)   pBuf[16] |= 2;

  pBuf[17] = 0x10;  //Line Control Version
  pBuf[18] = OU_SOFTWARE_RELEASE_VERSION; //Indoor Control Version

  pBuf[19] = 0; //Indoor ID
  pBuf[20] = 45;    //

  pBuf[21] = 0;
  pBuf[22] = 0;

  pBuf[23] = 0;

  if (pID->_WaterFlowSw) pBuf[23] |= 1 << 7;
  if (pID->_DefrostSw)   pBuf[23] |= 1 << 6;
  if (pID->_AntiFrostOrHighT) pBuf[23] |= 1 << 1;
  pBuf[24] = 0;
  if (pID->_WV2A) pBuf[24] |= 1 << 6;
  if (pID->_WV2B) pBuf[24] |= 1 << 5;
  if (pID->_Pump) pBuf[24] |= 1 << 4;
  if (pID->_Heater) pBuf[24] |= 1 << 3;

  pBuf[25] = pID->_XkErrCode; //
  pBuf[26] = pID->_Scode;     //

  tmpU16 = 0;   //
  pBuf[27]  = (u8)(tmpU16 >> 8);
  pBuf[28]  = (u8)tmpU16;

  //tmpU16 = MyTai;
  tmpU16 = IU.IDs[0]._Ttank;
  pBuf[29]  = (u8)(tmpU16 >> 8);
  pBuf[30]  = (u8)tmpU16;

  //tmpU16 = MyTai;//(u16)MyTtank;
  tmpU16 = pID->_Ttank;//(u16)MyTtank;
  pBuf[31]  = (u8)(tmpU16 >> 8);
  pBuf[32]  = (u8)tmpU16;

  //tmpU16 = (s16)pID->_Tei;    
  tmpU16 = (s16)pID->_Tindoor;  
  
  pBuf[33]  = (u8)(tmpU16 >> 8);
  pBuf[34]  = (u8)tmpU16;

  //tmpU16 = (s16)pID->_Teo;    
  tmpU16 = MyTidrFanout; 
  pBuf[35]  = (u8)(tmpU16 >> 8);
  pBuf[36]  = (u8)tmpU16;

  tmpU16 = (s16)pID->_Tliq;
  pBuf[37]  = (u8)(tmpU16 >> 8);
  pBuf[38]  = (u8)tmpU16;

  pBuf[39] = 0;
  pBuf[40] = 0;

  pBuf[41] = 0;
  pBuf[42] = 0;

  pBuf[43] = 17; //year
  pBuf[44] = 8;  //Month

  pBuf[45] = 30; //date
  pBuf[46] = 1;  //Month

  tmpU16 = 0;
  pBuf[47] = (u8)(tmpU16 >> 8);
  pBuf[48] = (u8)(tmpU16);

  return pBuf[4];
}

//解包,回复发送的EEPROM应答帧
void UnPackEE_IdrECHO1_B3H(const u8 *pBuf)
{
  u16 idx = 0;
  u16 cnt = 0;
  if (pBuf[1] == 0xCF)
  {
    idx = (u16)(pBuf[5] << 8) | pBuf[6];  //EEPROM索引
    cnt = (u16)(pBuf[8] << 8) | pBuf[7];  //EEPROM数目

    IdrEepTCB.StartIdx = idx;
    IdrEepTCB.ReadingIdx = idx;
    IdrEepTCB.SendReq = 255;
    IdrEepTCB.Cnt = cnt;
  }
}

void UnPackEE_IdrECHO1_B6H(const u8 *pBuf)
{
  u16 idx = 0;
  u16 cnt = 0;
  if (pBuf[1] == 0xCF)
  {
    idx = (u16)(pBuf[5] << 8) | pBuf[6];  //EEPROM索引
    cnt = pBuf[7];  //EEPROM数目

    IdrEepTCB.StartIdx = idx;
    IdrEepTCB.ReadingIdx = idx;
    IdrEepTCB.Cnt = cnt;
    IdrEepTCB.SendReq = 0;

    if ((idx + cnt - 1) < 22)
    {
      //memcpy(&E2Param.IndoorParamBuf[IdrEepTCB.StartIdx], &pBuf[8], IdrEepTCB.Cnt);
      ByteCpy((u8*)&(E2Param.IndoorParamBuf[IdrEepTCB.StartIdx]), (u8*)&pBuf[8], IdrEepTCB.Cnt);
      cnt = 0;
      for (idx = 0; idx < ParamTCB.writeSize - 2; idx++)
      {
        cnt += E2Param.IndoorParamBuf[idx];
      }

      E2Param.IndoorParamValue.CheckSum = cnt;
      IdrEepTCB.SendReq = 255;

      SaveParam();
    }
  }
}


u8 PackIdrECHO_EE_03H(u8 *pBuf)      //打包-EE ECHO
{
  u16 paracnt;
  if(IdrEepTCB.StartIdx + IdrEepTCB.Cnt - IdrEepTCB.ReadingIdx > 32)
  {
    paracnt = 32;
  }
  else
  {
    paracnt = IdrEepTCB.StartIdx + IdrEepTCB.Cnt - IdrEepTCB.ReadingIdx;
  }

  pBuf[ 1] = 0x00;              //SA
  pBuf[ 2] = 0xCF;              //DA
  pBuf[ 3] = TYP_EE_ECHO1_03H;        //CMD
  pBuf[ 4] = (u8)paracnt + (2 + 8); //BC

  pBuf[ 5] = (u8)(IdrEepTCB.ReadingIdx >> 8);
  pBuf[ 6] = (u8)IdrEepTCB.ReadingIdx;
  pBuf[ 7] = (u8)paracnt;

  //memcpy(pBuf+8, (u8*)(ParamTCB.buf+IdrEepTCB.ReadingIdx), paracnt);
  ByteCpy(pBuf + 8, (u8 *)(ParamTCB.buf + IdrEepTCB.ReadingIdx), paracnt);
  IdrEepTCB.ReadingIdx += paracnt;
  return pBuf[4];
}

