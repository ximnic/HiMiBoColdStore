
/***********************************************************************************************************************
* File Name    : boot_fsl_api.c
* Version      : CodeGenerator for RL78/G13 V2.05.05.01 [25 Nov 2020]
* Device(s)    : R5F100LE
* Tool-Chain   : CA78K0R
* Description  : This file implements device driver for PFDL module.
* Creation Date: 2021/6/28
***********************************************************************************************************************/

/***********************************************************************************************************************
Pragma directive
***********************************************************************************************************************/
/* Start user code for pragma. Do not edit comment generated here */
/* End user code. Do not edit comment generated here */

/***********************************************************************************************************************
Includes
***********************************************************************************************************************/
#include "boot_macrodriver.h"
#include "boot_fsl_api.h"

/***********************************************************************************************************************
Global variables and functions
***********************************************************************************************************************/
fsl_u08 gFslResult;    			/* Return value */
__far fsl_descriptor_t gFslDesc;
uint8_t gFslStatus;				/* This indicates status of FDL library that is "close" or "open". (open=1, close=0) */

/***********************************************************************************************************************
* Function Name: Boot_FSL_Create
* Description  : This function initializes the flash library.
* Arguments    : None
* Return Value : None
***********************************************************************************************************************/
void Boot_FSL_Create(void)
{
    gFslDesc.fsl_frequency_u08 			= 32;   /* Set an integer of the range from 1 to 32 according to GUI setting of HOCO. */
	gFslDesc.fsl_flash_voltage_u08 		= 01; 	/* 0x00: Full-speed mode; Other than above: Wide voltage mode */
    gFslDesc.fsl_auto_status_check_u08 	= 0x01;	/* 0x00: Status check user mode; Other than above: Status check internal mode */
    gFslResult = FSL_Init(&gFslDesc);
    if(FSL_OK==gFslResult){
	    FSL_PrepareFunctions();
	    FSL_RestoreInterruptTable();
	}
}

/***********************************************************************************************************************
* Function Name: Boot_FSL_Write
* Description  : 		дCode Flash   
* Arguments    : addr -
*						Ŀ���ַ�����ڱ�������Χ֮�⡣      
*                buf -
*                    	��д�����ݻ�������      
*                words_num -
*                     	��д������������1��=1�ֽ�
* Return Value : fsl_u08 -
*                    status of write command
***********************************************************************************************************************/
fsl_u08 Boot_FSL_Write(__far uint32_t addr, __near uint8_t* buf, uint8_t words_num)
{
    fsl_u08 ret;
    fsl_write_t write_ctrl;
    uint16_t cnt;
    
    if(ADDR_PROTECTED_LOWER < addr && ADDR_PROTECTED_UPPER > addr && 0 < words_num && 64 >= words_num){    	
    	DI();
    	FSL_Open();
    	write_ctrl.fsl_data_buffer_p_u08 = buf;
    	write_ctrl.fsl_destination_address_u32 = addr;
    	write_ctrl.fsl_word_count_u08 = words_num;
    	
    	ret = FSL_Write(&write_ctrl);
    	
    	FSL_Close();
    	EI();
    }
    else{
    	ret = FSL_ERR_PARAMETER;
    }
    
    return ret;
}

/***********************************************************************************************************************
* Function Name: Boot_FSL_Read
* Description  : This function reads a data flash memory.
* Arguments    : index -
*                    It is destination address of flash memory for reading a data. The address range is from 0x0000 to 0x0FFF
*                buffer -
*                    The top address of data to read
*                bytecount -
*                    The size of data to read (Unit is byte)
* Return Value : fsl_u08 -
*                    status of read command
***********************************************************************************************************************/
fsl_u08 Boot_FSL_Read(__far uint32_t addr, __near uint8_t* buffer, uint16_t bytecount)
{
    fsl_u08 ret = 0;
    uint16_t i;
    __far uint8_t* p;
    
    if(ADDR_PROTECTED_LOWER < addr && ADDR_PROTECTED_UPPER > addr && 0 < bytecount){
    	p = (__far uint8_t*)(addr);
    	for(i=0;i<bytecount;i++)
    	{
    		buffer[i] = p[i];
    	}
    }
    else{
    	ret = FSL_ERR_PARAMETER;
    }
    
    return ret;
}

/***********************************************************************************************************************
* Function Name: Boot_FSL_Erase
* Description  : This function erases a block of data flash.
* Arguments    : blockno -
*                    The block number to erase data flash. The range of block number is from 0 to 3
* Return Value : fsl_u08 -
*                    status of erase command
***********************************************************************************************************************/
fsl_u08 Boot_FSL_Erase(fsl_u16 start_block,fsl_u16 blockno)
{
    fsl_u08 ret;
    uint16_t i;
    
    if(PROTECTED_BLOCK_LOWER < start_block && PROTECTED_BLOCK_UPPER > start_block && 0 < blockno){
    	DI();
    	FSL_Open();
    	for(i=0;i<blockno;i++)
    	{
    		ret = FSL_BlankCheck(start_block+i);
    		if(FSL_OK!=ret){
	    		ret = FSL_Erase(start_block+i);
	    		if(FSL_OK!=ret){
	    			break;
	    		}
	    	}
    	}
    	FSL_Close();
    	EI();
    }
    else{
    	ret = FSL_ERR_PARAMETER;
    }
    
    return ret;
}

/***********************************************************************************************************************
* Function Name: Boot_FSL_Open
* Description  : This function opens the RL78 data flash library.
* Arguments    : None
* Return Value : None
***********************************************************************************************************************/
void Boot_FSL_Open(void)
{
   	FSL_Open();
    gFslStatus = 1;
}

/***********************************************************************************************************************
* Function Name: Boot_FSL_Close
* Description  : This function closes the RL78 data flash library.
* Arguments    : None
* Return Value : None
***********************************************************************************************************************/
void Boot_FSL_Close(void)
{
    FSL_Close();
    gFslStatus = 0;
}

/***********************************************************************************************************************
* Function Name: Boot_FSL_BlankCheck
* Description  : This function blank check a data to the RL78 data flash memory.
* Arguments    : index -
*                    It is destination address of flash memory for blank check. The address range is from 0x0000 to 0x0FFF
*                bytecount -
*                    The size of data to blank check (Unit is byte)
* Return Value : fsl_u08 -
*                    status of blank check command
***********************************************************************************************************************/
fsl_u08 Boot_FSL_BlankCheck(fsl_u16 start_block,fsl_u16 blockno)
{
    fsl_u08 ret;
    uint16_t i;
    
    if(PROTECTED_BLOCK_LOWER < start_block && PROTECTED_BLOCK_UPPER > start_block && 0 < blockno){
    	for(i=0;i<blockno;i++)
    	{
    		ret = FSL_BlankCheck(start_block+i);
    		if(FSL_OK!=ret){
    			break;
    		}
    	}
    }
    else{
    	ret = FSL_ERR_PARAMETER;
    }
    
    return ret;
}

/***********************************************************************************************************************
* Function Name: Boot_FSL_IVerify
* Description  : This function writes a data to the RL78 data flash memory.
* Arguments    : index -
*                    It is destination address of flash memory for iverify a data. The address range is from 0x0000 to 0x0FFF
*                bytecount -
*                    The size of data to iverify (Unit is byte)
* Return Value : fsl_u08 -
*                    status of iverify command
***********************************************************************************************************************/
fsl_u08 Boot_FSL_IVerify(fsl_u16 start_block, fsl_u16 blockno)
{
    fsl_u08 ret;
    uint16_t i;
    
    if(PROTECTED_BLOCK_LOWER < start_block && PROTECTED_BLOCK_UPPER > start_block && 0 < blockno){
    	for(i=0;i<blockno;i++)
    	{
    		ret = FSL_IVerify(start_block+i);
    		if(FSL_OK!=ret){
    			break;
    		}
    	}
    }
    else{
    	ret = FSL_ERR_PARAMETER;
    }
    
    return ret;
}

