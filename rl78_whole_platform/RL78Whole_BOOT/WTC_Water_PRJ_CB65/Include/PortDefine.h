#ifndef PORT_DEFINE_H
#define PORT_DEFINE_H

//Indoor and Outdoor RS485 Communication
#define IN_OUT_DRIVER      P0.4
#define XK_DRIVER          P5.5

#define POWER_RY1          P7.0       // MAIN RY

///#define HeatPump        P0.6    // K10-C 
///#define HeatPump        gTempReplace     // K10-C 
///#define IdrACFan_RY     P0.6    

///#define SV0_RY3         P7.6    // 4-way   OUT3
///#define CHi_RY5         P7.2    // TH1     OUT7
///#define CH2_RY6         P7.5    // TH2     OUT4

//#define HEAT_RY2         P7.1     // REaaa   OUT8       
//#define HEAT_RY2         gTempReplace  // REaaa   OUT8  
///#define DrainWaterHeat_RY  P7.1       // REaaa   OUT8  

///#define PUMP_RY7        P7.3    // PUMP    OUT6
///#define EVI_RY4         P7.4    // SV1     OUT5
///#define WATER_HEATER    P7.7    // TH3     OUT2
///#define SVA             P3.1    // H-FAN   OUT1
//#define SVB              P3.1    // L-FAN
///#define DC_PUMP         P5.3
///#define OUTACFAN1_RY    P3.1   
///#define OUTACFAN2_RY    P7.7    

//#define ACFAN1_RY8       P7.7
//#define ACFAN2_RY9       P3.1

#define OUT1_RY            P3.1
#define OUT2_RY            P7.7
#define OUT3_RY            P7.6
#define OUT4_RY            P7.5
#define OUT5_RY            P7.4
#define OUT6_RY            P7.3
#define OUT7_RY            P7.2
#define OUT8_RY            P7.1
#define OUT_K10_RY         P0.6

#define LED2               P0.0

#define PI_SW_TS1          P0.5
#define PI_SW_TS2          P3.0
#define PI_SW_TS3          P5.0 
#define PI_SW_TS4          P5.1
#define PI_SW_TS5          P5.2

#define SW_HP              PI_SW_TS1 //P0.5
#define SW_LP              PI_SW_TS2 //P3.0
#define SW_CP              PI_SW_TS3 //P5.0
#define SW_FLOW            PI_SW_TS4 //P5.1
#define SW_ONOFF           PI_SW_TS5 //P5.2
//#define SW_PCBTEST         P5.4

//ВІТы0
#define PI_BSW1_1          P13.7  //1.1
#define PI_BSW1_2          P12.3  //1.2
#define PI_BSW1_3          P12.4  //1.3
#define PI_BSW1_4          P4.1   //1.4
#define PI_BSW2_1          P12.2  //2.1
#define PI_BSW2_2          P12.1  //2.2
#define PI_BSW2_3          P6.3   //2.3
#define PI_BSW2_4          P1.5   //2.4

#define BSW_TRP            PI_BSW1_1 //P13.7  //1.1
#define BSW_WV4TYPE        PI_BSW1_2 //P12.3  //1.2
#define BSW_REF            PI_BSW1_3 //P12.4  //1.3
#define BSW_WATEREN        PI_BSW1_4 //P4.1   //1.4
#define BSW_FAN            PI_BSW2_1 //P12.2  //2.1
#define BSW_HP1            PI_BSW2_2 //P12.1  //2.2
#define BSW_HP2            PI_BSW2_3 //P6.3   //2.3
#define BSW_HP3            PI_BSW2_4 //P1.5   //2.4

#define SCL                P14.0
#define SDA                P14.1

#define PMV_A_1            P1.7
#define PMV_A_2            P1.6
#define PMV_A_3            P1.0
#define PMV_A_4            P14.6

#define PMV_B_1            P4.2
#define PMV_B_2            P4.3
#define PMV_B_3            P0.1
#define PMV_B_4            P13.0

#endif

