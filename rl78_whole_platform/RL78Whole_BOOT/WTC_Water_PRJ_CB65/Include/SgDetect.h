 #ifndef SG_DETECT_H
 #define SG_DETECT_H
 
 #include "mytypedefine.h"
 
 typedef enum
 {
  NO_SIGNAL = 0,  //0
  PEAK_ELEC = 1,  //25
  LOW_ELEC  = 2,  //50
  NOR_ELEC  = 3,  //75
  FREE_ELEC = 4,  //100
 }  Elec_e;
 
 extern Elec_e GetElecType(void);
 extern void SgDetech(void);
 
 #endif
 