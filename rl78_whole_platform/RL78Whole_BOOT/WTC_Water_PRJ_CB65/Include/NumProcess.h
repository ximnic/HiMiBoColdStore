#ifndef NUM_PROCESS_H
#define NUM_PROCESS_H

extern void ByteCpy(u8* dest, u8* src, u16 cnt);

void GetMonitorData(void);
extern void ByteCpy(u8* dest, u8* src, u16 cnt);
void simulated_data_Init(void);
s16 Getsimulated_TempPDPS(u8 TempNum);
s16 Getsimulated_In(u8 IONum);
void simulateDCFan_INV(void);
#define NOsimulated 5000

extern unsigned char  SoftTest_FanData;
extern unsigned char  SoftTest_INVData;

#endif

