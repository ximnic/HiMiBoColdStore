#ifndef RESOURCEMAP_INCLUDE
#define RESOURCEMAP_INCLUDE

#include "MyTypeDefine.h"
#include "Executor.h"

#define PCBVersion    3

#define MaxRSCMapSize 1
//#define DioRSCMapSize (14+4) /
#define DioRSCMapSize (11)

extern Executor* RSCMaps[MaxRSCMapSize];
extern Executor1* RSCMaps1[DioRSCMapSize];

void RSC_RefreshPort(void);
void RSC_RefreshFastPort(void);

#define RSCID_DEFAULT 65535


///#define RSCID_HEAT     1
///#define RSCID_PUMP     4
#define RSCID_DCFan1   9
#define RSCID_DCFan2   10
///#define RSCID_WATERHEATER  10
///#define RSCID_HEATPUMP 11
///#define RSCID_SVA      12
///#define RSCID_SVB      13

#define RSCID_OUTACFAN1   0
#define RSCID_OUTACFAN2   1
#define RSCID_WV4         2
#define RSCID_BTM_HEATER  3   //#define RSCID_CH2      3
//#define RSCID_SV2       5
#define RSCID_EVI         4
#define RSCID_LIQ_SV      5
#define RSCID_CRANK_HEATER   6   //#define RSCID_CHi      2
#define RSCID_DRAINWATERHEAT 7   //排水管加热,0
#define RSCID_IDRACFAN       8   //K10,内风机0

#define RSCID_INVComp  0

#endif

