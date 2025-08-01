
#include "r_cg_macrodriver.h"
#include "ErrorManager.h"

static u8 step = 0;

//
typedef struct
{
    uint16_t  Timer:14;        
    uint16_t  Abnormal:1;     
    uint16_t  Triggered:1;     
} TCheckPointBuf;

//
typedef struct
{
    uint16_t  ErrorCounter;
    uint16_t  pTimer[1];
} TLockBuf;

//
static uint16_t InitMaskTime = InitErrorMaskTime * 1000 / ERR_EXEINTERVAL - 1;

//
TError Errors = { 0, 0};


static const TErrorItem* _pAllErrors[] = {
    pErrorItem_0    pErrorItem_1    pErrorItem_2    pErrorItem_3    pErrorItem_4    pErrorItem_5    pErrorItem_6    pErrorItem_7  
    pErrorItem_8    pErrorItem_9    pErrorItem_10   pErrorItem_11   pErrorItem_12   pErrorItem_13   pErrorItem_14   pErrorItem_15  
    pErrorItem_16   pErrorItem_17   pErrorItem_18   pErrorItem_19   pErrorItem_20   pErrorItem_21   pErrorItem_22   pErrorItem_23  
    pErrorItem_24
  /*pErrorItem_19   pErrorItem_20   pErrorItem_21   pErrorItem_22   pErrorItem_23  
    pErrorItem_24   pErrorItem_25   pErrorItem_26   pErrorItem_27   pErrorItem_28   pErrorItem_29   pErrorItem_30   pErrorItem_31  
    pErrorItem_32   pErrorItem_33   pErrorItem_34   pErrorItem_35   pErrorItem_36   pErrorItem_37   pErrorItem_38   pErrorItem_39  
    pErrorItem_40   pErrorItem_41   pErrorItem_42   pErrorItem_43   pErrorItem_44   pErrorItem_45   pErrorItem_46   pErrorItem_47  
    pErrorItem_48   pErrorItem_49   pErrorItem_50   pErrorItem_51   pErrorItem_52   pErrorItem_53   pErrorItem_54   pErrorItem_55  
    pErrorItem_56   pErrorItem_57   pErrorItem_58   pErrorItem_59   pErrorItem_60   pErrorItem_61   pErrorItem_62   pErrorItem_63  
    pErrorItem_64   pErrorItem_65   pErrorItem_66   pErrorItem_67   pErrorItem_68   pErrorItem_69   pErrorItem_70   pErrorItem_71  
    pErrorItem_72   pErrorItem_73   pErrorItem_74   pErrorItem_75   pErrorItem_76   pErrorItem_77   pErrorItem_78   pErrorItem_79  
    pErrorItem_80   pErrorItem_81   pErrorItem_82   pErrorItem_83   pErrorItem_84   pErrorItem_85   pErrorItem_86   pErrorItem_87  
    pErrorItem_88   pErrorItem_89   pErrorItem_90   pErrorItem_91   pErrorItem_92   pErrorItem_93   pErrorItem_94   pErrorItem_95  
    pErrorItem_96   pErrorItem_97   pErrorItem_98   pErrorItem_99   pErrorItem_100  pErrorItem_101  pErrorItem_102  pErrorItem_103  
    pErrorItem_104  pErrorItem_105  pErrorItem_106  pErrorItem_107  pErrorItem_108  pErrorItem_109  pErrorItem_110  pErrorItem_111  
    pErrorItem_112  pErrorItem_113  pErrorItem_114  pErrorItem_115  pErrorItem_116  pErrorItem_117  pErrorItem_118  pErrorItem_119  
    pErrorItem_120  pErrorItem_121  pErrorItem_122  pErrorItem_123  pErrorItem_124  pErrorItem_125  pErrorItem_126  pErrorItem_127  
    pErrorItem_128  pErrorItem_129  pErrorItem_130  pErrorItem_131  pErrorItem_132  pErrorItem_133  pErrorItem_134  pErrorItem_135  
    pErrorItem_136  pErrorItem_137  pErrorItem_138  pErrorItem_139  pErrorItem_140  pErrorItem_141  pErrorItem_142  pErrorItem_143  
    pErrorItem_144  pErrorItem_145  pErrorItem_146  pErrorItem_147  pErrorItem_148  pErrorItem_149  pErrorItem_150  pErrorItem_151  
    pErrorItem_152  pErrorItem_153  pErrorItem_154  pErrorItem_155  pErrorItem_156  pErrorItem_157  pErrorItem_158  pErrorItem_159  
    pErrorItem_160  pErrorItem_161  pErrorItem_162  pErrorItem_163  pErrorItem_164  pErrorItem_165  pErrorItem_166  pErrorItem_167  
    pErrorItem_168  pErrorItem_169  pErrorItem_170  pErrorItem_171  pErrorItem_172  pErrorItem_173  pErrorItem_174  pErrorItem_175  
    pErrorItem_176  pErrorItem_177  pErrorItem_178  pErrorItem_179  pErrorItem_180  pErrorItem_181  pErrorItem_182  pErrorItem_183  
    pErrorItem_184  pErrorItem_185  pErrorItem_186  pErrorItem_187  pErrorItem_188  pErrorItem_189  pErrorItem_190  pErrorItem_191  
    pErrorItem_192  pErrorItem_193  pErrorItem_194  pErrorItem_195  pErrorItem_196  pErrorItem_197  pErrorItem_198  pErrorItem_199  
    pErrorItem_200  pErrorItem_201  pErrorItem_202  pErrorItem_203  pErrorItem_204  pErrorItem_205  pErrorItem_206  pErrorItem_207  
    pErrorItem_208  pErrorItem_209  pErrorItem_210  pErrorItem_211  pErrorItem_212  pErrorItem_213  pErrorItem_214  pErrorItem_215  
    pErrorItem_216  pErrorItem_217  pErrorItem_218  pErrorItem_219  pErrorItem_220  pErrorItem_221  pErrorItem_222  pErrorItem_223  
    pErrorItem_224  pErrorItem_225  pErrorItem_226  pErrorItem_227  pErrorItem_228  pErrorItem_229  pErrorItem_230  pErrorItem_231  
    pErrorItem_232  pErrorItem_233  pErrorItem_234  pErrorItem_235  pErrorItem_236  pErrorItem_237  pErrorItem_238  pErrorItem_239  
    pErrorItem_240  pErrorItem_241  pErrorItem_242  pErrorItem_243  pErrorItem_244  pErrorItem_245  pErrorItem_246  pErrorItem_247  
    pErrorItem_248  pErrorItem_249  pErrorItem_250  pErrorItem_251  pErrorItem_252  pErrorItem_253  pErrorItem_254  pErrorItem_255
  */
    (const TErrorItem*)0 
};

static void CheckException(void);


void RstAllOutdoorError(void)
{
  step = 0;
}

void RecoverErrLock(void)
{
  step = 0;
}

//
void ErrorManager(void)
{
    static uint8_t i = 0, step_tmr = 200 - ERR_EXEINTERVAL;
    static uint8_t sec_tmr = 39,sec1_flag = 0;
    uint16_t index,k,j;
    uint16_t TriggerFlag,Threshold;
    uint8_t  Mask,Level;
    const TErrorItem** pAll = _pAllErrors;
    const TErrorItem* pErr = *pAll;
    TCheckPointBuf *pCheckPoint;
    TLockBuf *pLock;
    TRuntimeErrData *pData;
    if(InitMaskTime){Errors.Size = 0; Errors.WorstCode = 0; Errors.WorstIndex = 0; Errors.WorstSubcode = 0; InitMaskTime--; return; }
    if(sec_tmr)sec_tmr--; else {sec_tmr = 39; sec1_flag = 255;}
    
    switch(step)  //
    {
    case 0: //
        while(pErr)
        {
            pData = pErr->pRunTime;
            pData->Activated = 0;
            //pData->ErrorCounter = 0;
            pData->Holding = 0;
            pData->HoldTime = 0;
            pData->IsHint = 0;
            pData->Pause = 0;
            k = pErr->CheckPoint_Count + pErr->Lock_ErrCount;
            for(index=0; index<k; ++index)pData->pBuf[index] = 0;
            
            pErr = *(++pAll);
        }
        break;
        
    case 1: //
        CheckException();
        break;
        
    case 2:  
        while(pErr)
        {
            pData = pErr->pRunTime;
            pCheckPoint = (TCheckPointBuf*)pData->pBuf;
            pLock = (TLockBuf*)(pData->pBuf+pErr->CheckPoint_Count);
        
            if(pErr->Check && pErr->CheckPoint_Count && (pData->Pause == 0))
            {
                for(index = 0; index < pErr->CheckPoint_Count; ++index)
                {
                    if(pCheckPoint[index].Abnormal)
                    {
                        if((pCheckPoint[index].Triggered == 0) && (pCheckPoint[index].Timer != 0x3fff))
                        {
                            pCheckPoint[index].Timer++;
                            Threshold = pErr->CheckPoint_Period[index];  //
                            Threshold *= 5;
                            if(pCheckPoint[index].Timer >= Threshold)
                            {
                                pCheckPoint[index].Triggered = 1;
                                pCheckPoint[index].Timer = 0;
                            }
                        }
                    }
                    else if(pCheckPoint[index].Triggered)   //
                    {
                        pCheckPoint[index].Triggered = 0;
                        pCheckPoint[index].Timer = 0;
                    }
                }         
                if(pData->Activated && pData->Holding)
                {
                    if(pData->HoldTime != 0xffff)pData->HoldTime++;
                    Threshold = (uint16_t)MinErrorHoldTime * 5;
                    if((pData->HoldTime >= Threshold) &&
                       ((pErr->IsTimerClear == 0) || (pData->IsErrorChecked == 0)))
                    {
                        pData->Holding = 0;
                        pData->HoldTime = 0;
                        
                        if(pErr->IsTimerClear)
                        {
                            for(index = 0; index < pErr->CheckPoint_Count; ++index)
                            if(pCheckPoint[index].Triggered)
                            {
                                pCheckPoint[index].Abnormal = 0;
                                pCheckPoint[index].Triggered = 0;
                                pCheckPoint[index].Timer = 0;
                            }
                        }
                    }
                }
                              
                if(sec1_flag &&                                 //
                   pErr->Lock_ErrCount &&                       //
                   pLock->ErrorCounter &&                       //
                  (pLock->ErrorCounter < pErr->Lock_ErrCount))  //
                {
                    for(index = 0; index < pLock->ErrorCounter; ++index)
                        if(pLock->pTimer[index] != 0xffff)pLock->pTimer[index]++;
                    
                    if((pLock->pTimer[0] >= pErr->Lock_Period))
                    {
                        pLock->ErrorCounter--;
                        for(index = 0; index < (pErr->Lock_ErrCount - 1); ++index)
                            if(index < pLock->ErrorCounter)pLock->pTimer[index] = pLock->pTimer[index + 1];
                            else pLock->pTimer[index] = 0;
                    }
                }
            }
            
            pErr = *(++pAll);
        }
        sec1_flag = 0;
        break;
         
    case 3:
        while(pErr)
        {
            pData = pErr->pRunTime;
            pCheckPoint = (TCheckPointBuf*)pData->pBuf;
            pLock = (TLockBuf*)(pData->pBuf+pErr->CheckPoint_Count);
            TriggerFlag = 0;
        
            if(pErr->Check && pErr->CheckPoint_Count && (pData->Pause == 0))
            {
                for(index = 0; index < pErr->CheckPoint_Count; ++index)
                {
                    if(pCheckPoint[index].Triggered)
                    {
                        if(pData->Activated == 0)
                        {
                            pData->Activated = 1;
                            pData->Holding = 1;
                            pData->HoldTime = 0;
                            if(pErr->Lock_ErrCount)
                            {
                                if(pLock->ErrorCounter != 0xff)pLock->ErrorCounter++;
                                if(pLock->ErrorCounter < pErr->Lock_ErrCount)
                                    pLock->pTimer[pLock->ErrorCounter - 1] = 0;
                            }
                        }
                        
                        TriggerFlag = 255;
                    }
                }
            }
            
            if(TriggerFlag == 0) 
            {
                if(pData->Activated  && (pData->Holding == 0)/* &&
                   ((pErr->TriggerCountLocking == 0) || (pData->ErrorCounter < pErr->TriggerCountLocking))*/)
                    pData->Activated = 0;
            }
            if(pData->IsErrorChecked)pData->IsErrorChecked--;
            
            pErr = *(++pAll);
        }
        break;
        
    case 4:   
        if(ERR_IsCoolMode())
        {
            Mask = ERR_Valid_Cool;
            //if(ERR_IsUnitOn())Mask &= ERR_Valid_On;
            //else Mask &= ERR_Valid_Off;            
        }
        else if(ERR_IsHeatMode())
        {
            Mask = ERR_Valid_Cool;
            //if(ERR_IsUnitOn())Mask &= ERR_Valid_On;
            //else Mask &= ERR_Valid_Off;            
        }  
        else Mask = ERR_Valid_Idle;
        
        Errors.Size = 0;
        Errors.WorstIndex = 0;
                    
        while(pErr)
        {
            pData = pErr->pRunTime;
            pCheckPoint = (TCheckPointBuf*)pData->pBuf;
            pLock = (TLockBuf*)(pData->pBuf+pErr->CheckPoint_Count);
            Level = 0;
        
            if(pErr->Check && pErr->CheckPoint_Count && (pData->Pause == 0))
            {
                if(pData->Activated || pData->Holding ||
                   (pErr->Lock_ErrCount && (pLock->ErrorCounter >= pErr->Lock_ErrCount)))
                {
                    if(((Mask&pErr->ValidFlag) == 0) || pData->Pause) 
                    {
                        //
                        pData->State = ERRST_NONE;
                    }
                    else
                    {
                        if(pData->IsHint)
                        {
                            Level = 1;   //
                            pData->State = ERRST_HINTSET;
                        }
                        else 
                        {
                            if(pErr->Owner == ERR_Owner_Hint)
                            {
                                Errors.Affected.Hint = 1;   //
                                pData->State = ERRST_HINTSET;
                            }
                            else 
                            {
                                if(pErr->Owner == ERR_Owner_System)              //
                                {
                                    Errors.Affected.System = 1;
                                    Level = 6;                                   
                                }
                                else if(pErr->Owner == ERR_Owner_Unit)           //
                                {
                                    Errors.Affected.Unit = 1;
                                    Level = 4;                                   
                                }
                                else                                             //
                                {
                                    if((pErr->Owner >= ERR_Owner_Comp(0)) && (pErr->Owner <= ERR_Owner_Comp(15)))Errors.Affected.Comp = 1;
                                    else if((pErr->Owner >= ERR_Owner_EEV(0)) && (pErr->Owner <= ERR_Owner_EEV(15)))Errors.Affected.EEV = 1;
                                    else if((pErr->Owner >= ERR_Owner_Fan(0)) && (pErr->Owner <= ERR_Owner_Fan(15)))Errors.Affected.Fan = 1;
                                    else if((pErr->Owner >= ERR_Owner_SV(0)) && (pErr->Owner <= ERR_Owner_SV(15)))Errors.Affected.SV = 1;
                                    Level = 2;                                   
                                }
                                if(pErr->Lock_ErrCount && 
                                  (pLock->ErrorCounter >= pErr->Lock_ErrCount))
                                {
                                    //
                                    Level ++;
                                    pData->State = ERRST_LOCK;
                                }
                                else if(pData->Activated && pData->Holding)        pData->State = ERRST_HLDSET;
                                else if(pData->Activated && (pData->Holding == 0)) pData->State = ERRST_SET;
                                else if((pData->Activated == 0) && pData->Holding) pData->State = ERRST_HLDCLR;
                            }
                        }
                    }

                    if(Level && (Level != 255) && (Errors.Size < MaxErrorCount))
                    {
                      /*
                        if((Errors.Size == 0) || 
                           (Level > Errors.pItems[Errors.WorstIndex].Level))
                        {
                            Errors.WorstIndex = Errors.Size;
                        }*/
                        Errors.pItems[Errors.Size].Level = Level;
                        Errors.pItems[Errors.Size].Owner = pErr->Owner;
                        Errors.pItems[Errors.Size].Description = pErr->Description;
                        Errors.Size++;
          }
                }
                else if(pErr->Check && pErr->CheckPoint_Count && 
                        Mask&pErr->ValidFlag && (pData->Pause == 0))
                {
                    pData->State = ERRST_NONE;
                    for(index = 0; index < pErr->CheckPoint_Count; ++index)
                    {
                        if(pCheckPoint[index].Abnormal)
                        {
                            if(pData->IsHint || (pErr->Owner == ERR_Owner_Hint))pData->State = ERRST_HINEXCP;
                            else pData->State = ERRST_EXCP;
                            break;
                        }
                    }
                }
                else pData->State = ERRST_NONE;
            }
                
            pData->Level = Level;
            pErr = *(++pAll);            
        }
        
        if(Errors.Size)
        {
      Errors.WorstIndex = 0;
      for (i=0; i < Errors.Size; i++)
      {
        if (Errors.pItems[i].Level >= 7)
        {
          Errors.WorstIndex = i;
          break;
        }
        else
        {
          k = GetErrorCode(Errors.pItems[Errors.WorstIndex].Description);
          j = GetErrorCode(Errors.pItems[i].Description);
          if ((k & 0xff00) > 0 && (j & 0xff00) == 0) Errors.WorstIndex = i;
          else if ((k & 0xff00)==0 && (j&0xff00) == 0 && (j&0xff) >= 16 && (j&0xff) > (k&0xff)) Errors.WorstIndex = i;
        }
              
        Errors.pItems[i].Code =  (u8)(GetErrorCode(Errors.pItems[i].Description)&0xff);
        Errors.pItems[i].SubCode = (u8)(GetErrorCode(Errors.pItems[i].Description)>>8);
      }
            
            k = GetErrorCode(Errors.pItems[Errors.WorstIndex].Description);
            Errors.WorstCode = (u8)(k&0xff);
            Errors.WorstSubcode = (u8)(k>>8);
            
      if (Errors.Size == 0)
      {
        Errors.WorstCode = 0;
        Errors.WorstSubcode = 0;
      }
        }
    else
    {
      Errors.Affected.System = 0;
      Errors.Affected.Hint = 0;
      Errors.WorstCode = 0;
      Errors.WorstSubcode = 0;
    }
        break;
    }
    
    step_tmr += ERR_EXEINTERVAL;
    if(step_tmr >= 200) { step = 1; step_tmr -= 200; }
    else step++;
}



static void CheckException(void)
{
    uint32_t exception;
    uint16_t index, k;
    TRuntimeErrData  *pData;
    TCheckPointBuf *pCheckPoint;
    const TErrorItem** pAll = _pAllErrors;
    const TErrorItem* pErr = *pAll;

    while(pErr)
    {
        pData = pErr->pRunTime;
        pCheckPoint = (TCheckPointBuf*)pData->pBuf;
        
        if(pErr->Check && pErr->CheckPoint_Count && (pData->Pause == 0))
        {
            exception = pErr->Check(pErr->CheckParam);
            pData->IsHint = (exception&CheckPoint_Hint)?1:0;
            
            for(index = 0; index < pErr->CheckPoint_Count; ++index)
            {
                if(exception&1)
                {
                    if(pCheckPoint[index].Abnormal == 0)
                    {
                     
                        pCheckPoint[index].Abnormal = 1;
                        pCheckPoint[index].Triggered = 0;
                        pCheckPoint[index].Timer = 0;
                    }
                    pData->IsErrorChecked = 10;
                }
                else 
                {
                    if(pCheckPoint[index].Abnormal)
                    {    
                        
                        pCheckPoint[index].Abnormal = 0;
                        pCheckPoint[index].Triggered = 0;
                        pCheckPoint[index].Timer = 0;
                    }
                }
                
                exception >>= 1;
            } 
        } 
        else
        {
            pData->Activated = 0;
            //pData->ErrorCounter = 0;
            pData->Holding = 0;
            pData->HoldTime = 0;
            pData->IsHint = 0;
            //pData->Pause = 0;
            k = pErr->CheckPoint_Count + pErr->Lock_ErrCount;
            for(index=0; index<k; ++index)pData->pBuf[index] = 0;
        }
        
        pErr = *(++pAll);
    }
}

uint16_t GetErrorCode(const uint8_t *description)
{
    uint16_t Code = 0,Subcode = 0xffff;
    uint16_t isMain = 255;
    uint16_t isNum, isNumGetted = 0;
    
    while(*description != '\0')
    {
        isNum = 0;
        
    #if IsHexErrorCode
        //
        if((*description >= '0') && (*description <= '9'))
        {
            if(isMain)
            {
                //
                Code <<= 4;
                Code |= *description - '0';
            }
            else
            {
                //
                if(Subcode == 0xffff)Subcode = 0;
                else Subcode <<= 4;
                Subcode |= *description - '0';
            }
            
            isNum = 255;
            isNumGetted = 255;
        }
        else if((*description >= 'a') && (*description <= 'f'))
        {
            if(isMain)
            {
                //
                Code <<= 4;
                Code |= *description - 'a' + 10;
            }
            else
            {
                //
                if(Subcode == 0xffff)Subcode = 0;
                else Subcode <<= 4;
                Subcode |= *description - 'a' + 10;
            }
            
            isNum = 255;
            isNumGetted = 255;
        }
        else if((*description >= 'A') && (*description <= 'F'))
        {
            if(isMain)
            {
                //
                Code <<= 4;
                Code |= *description - 'A' + 10;
            }
            else
            {
                //
                if(Subcode == 0xffff)Subcode = 0;
                else Subcode <<= 4;
                Subcode |= *description - 'A' + 10;
            }
            
            isNum = 255;
            isNumGetted = 255;
        }
    #else
        //
        if((*description >= '0') && (*description <= '9'))
        {
            if(isMain)
            {
                //
                Code *= 10;
                Code += *description - '0';
            }
            else
            {
                //
                if(Subcode == 0xffff)Subcode = 0;
                else Subcode *= 10;
                Subcode += *description - '0';
            }
            
            isNum = 255;
            isNumGetted = 255;
        }
    #endif
        else if((*description == ',') || (*description == ';') || (*description == '.')) break;

        if(isNumGetted && (isNum == 0))
        {
            isNumGetted = 0;
            if(isMain)isMain = 0;
            else break;
        }
        description++;
    }

    Subcode <<= 8;
    Code |= Subcode;
    return Code;
}


//
uint16_t GetErrorDisplayString(const uint8_t *description,uint8_t *str)
{
    uint16_t size = 0;
    while((*description != '\0') && (*description != ',') && 
          (*description != ';' ) && (*description != '.'))
    {
        if(str != 0)*str++ = *description++;
        size++;
    }
    if(str != 0)*str = '\0';   
    return size;    
}



