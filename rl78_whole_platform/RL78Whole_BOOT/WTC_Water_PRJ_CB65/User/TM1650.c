#include "r_cg_macrodriver.h"
#include "mytypedefine.h"
#include "Portdefine.h"
#include "ChInvcompdriver.h"

#define nop NOP();NOP();NOP();NOP();NOP();NOP();NOP();NOP();NOP();NOP()
 
//每一段显示编码 0
u8  perseg[8]={0x01, 0x02, 0x04, 0x08, 0x10, 0x20, 0x40, 0x80}; 
//共阴驱动显示编码,0-F-灭 0
u8  DispCode[17]={0x3F,0x06,0x5B,0x4F,0x66,0x6D,0x7D,0x07,0x7F,0x6F,0x77,0x7C,0x39,0x5E,0x79,0x71,0x00}; 
//辉度调节指令,1-8级 0
u8 INTENS[8]={0x11,0x21,0x31,0x41,0x51,0x61,0x71,0x01}; 

void TM1650_START(void)
{
  SCL=1;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  SDA=1;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  SDA=0;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  SCL=0;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
}

void TM1650_STOP(void)
{
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  SDA=0;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  SCL=1;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  SDA=1;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  SCL=0;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  SDA=0;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
}

void write_8bit( u8 dat)
{
  u8 i;
  SCL=0;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  for(i=0;i<8;i++)
  {
    if(dat&0x80)
    {
      SDA=1;
      nop;
      nop;
      nop;
      nop;
      nop;
      nop;
      SCL=1;
      nop;
      nop;
      nop;
      nop;
      nop;
      nop;
      nop;
      nop;
      nop;
      SCL=0;   
    }
    else
    {
      SDA=0;
      nop;
      nop;
      nop;
      nop;
      nop;
      nop;
      SCL=1;
      nop;
      nop;
      nop;
      nop;
      nop;
      nop;
      nop;
      nop;
      nop;
      SCL=0;
    } 
    dat<<=1;
  }
  SDA=1;      //ACK信号  0
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  SCL=1;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  SCL=0;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
  nop;
}

/********发送显示数据*******/
void TM1650_send(u8 saddr,u8 sdate)
{
  TM1650_START();
  write_8bit(saddr);
  write_8bit(sdate);
  TM1650_STOP();
}

/**系统设置命令 
light -- 亮度级别(00H 8级亮度、10H为1级亮度。。。。。。70H为7级亮度) 
segMod -- 段模式设置(00H为8段模式,08H为7段模式) 
WorkMod -- 工作模式(00H为正常模式,04H为低功耗模式)  
Onoff -- 开关(00H为关显示,01H为开显示) 
例如：1级亮度,7段模式,正常工作模式,开显示则函数为 
TM1650_SystemCmd(0x10, 0x08, 0x01, 0x01 );
***/
void TM1650_SystemCmd(u8 light,u8 segMod, u8 WorkMod, u8 Onoff)
{
  TM1650_START();
  write_8bit(0x48);
  write_8bit(light | segMod | WorkMod | Onoff );
  TM1650_STOP();
}

/**4位显示数据 
0x68 对应DIG1
0x6A 对应DIG2
0x6C 对应DIG3
0x6E 对应DIG4
如果要DIG1-4显示0-3 则函数为TM1650Disp(DispCode[0],DispCode[1],DispCode[2],DispCode[3]); 
***/ 
void TM1650Disp(u8 sdate1, u8 sdate2, u8 sdate3, u8 sdate4)
{
  TM1650_send(0X68,sdate1);  //GID1-sdate1 
  TM1650_send(0X6A,sdate2);  //GID2-sdate2 
  TM1650_send(0X6C,sdate3);  //GID3-sdate3 
  TM1650_send(0X6E,sdate4);  //GID4-sdate4 
}

/***TM1650上电清零操作  
注意：对于关掉显示时,建议采用对所有显存进行清零操作,即4位显存发送0x00数据 
***/
void TM1650Init(u8 light,u8 segMod, u8 DispMod, u8 Onoff)
{
  TM1650_SystemCmd(light, segMod,DispMod, Onoff);  //8级亮度+8段模式+正常工作模式+开显示 
  //数据清零  
  TM1650Disp(0xff,0xff,0xff,0xff);
}

/***显示1-99数据***/
void TM1650Disp2Num(u8 snum)
{
   u8 i,j;
   if (snum > 99)
    snum = 99;
   
   i=snum%10;
   j=snum/10;
  
  TM1650_send(0x6a, DispCode[j]);
  TM1650_send(0x6c, DispCode[i]);
}

void DispProcess(void)
{
  TM1650Disp2Num((u8)((u16)INVComp.Current/10));
  TM1650_send(0X68, DispCode[0x0F]);
  //TM1650Disp2Num(12);
}

