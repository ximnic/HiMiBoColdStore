#include "mytypedefine.h"
#include "pfdl_types.h"
#include "pfdl.h"

pfdl_descriptor_t    descriptor;
pfdl_request_t       request;
pfdl_status_t        ret;
pfdl_status_t    fdlStatus = 0; 

pfdl_status_t ReadPFDL(u16 addr,u8* ptr,u16 len)
{
    request.command_enu   = PFDL_CMD_READ_BYTES;
    request.index_u16     = addr;
    request.bytecount_u16 = len;
    request.data_pu08     =  ptr;    
    ret                   = PFDL_Execute(&request);
   
    return ret;
}

pfdl_status_t OpenPFDL(void)
{
    descriptor.fx_MHz_u08 = 0x04;
    descriptor.wide_voltage_mode_u08 = 0x01;
    ret = PFDL_Open(&descriptor);      
  return ret;
}

pfdl_status_t ErasePFDL(u16 EraseAdr)
{
    request.command_enu = PFDL_CMD_ERASE_BLOCK;
    request.index_u16   = EraseAdr >> 10;    
    ret                 = PFDL_Execute(&request);
    return ret;
}

pfdl_status_t WritePFDL(u16 addr,u8* ptr,u8 len)
{
    request.command_enu   = PFDL_CMD_WRITE_BYTES;
    request.index_u16     = addr;
    request.bytecount_u16 = len;
    request.data_pu08     = ptr;
    ret                   = PFDL_Execute(&request);
  return ret;
}

