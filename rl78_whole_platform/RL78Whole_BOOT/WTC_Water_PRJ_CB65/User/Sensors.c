#include "r_cg_macrodriver.h"
#include "mytypedefine.h"
#include "Sensors.h"
#include "ErrorManager.h"
#include "EEValue1.h"
#include "NumProcess.h"
#include "SysTimer.h"
#include "BitIO.h"

#define TSN_5K         0
#define TSN_50K        1
#define TSN_XITA_10K   2
#define TSN_XITA_50K   3
#define TSN_ZHOUJU_10K 4
#define TSN_ZHOUJU_50K 5
#define PS_20BAR       6
#define PS_50BAR       7

//s16 MyPd;
s16 MyPd_t;
s16 MyPs_t;
TTMR *TaoErr_TMR = TMR_NULL;

static s16 AD2PS(u16 ad_value);
static s16 AD2PD(u16 ad_value);

static s16 GetSatTemp(u16 p, u8 point);

static const struct
{
  u16 Ave;    /* 特定温度下的平均饱和压力 */
  u16 Bub;    /* 特定温度下的泡点压力 */
  u16 Dew;    /* 特定温度下的露点压力 */
} SatPress_R410[58] =
{
  {  154,  155,  152}, {  335,  337,  334}, {  532,  534,  530}, {  743,  746,  741}, {  972,  974,  969}, /* -50℃~-42℃ */
  { 1217, 1220, 1214}, { 1480, 1483, 1476}, { 1762, 1766, 1758}, { 2064, 2068, 2059}, { 2386, 2391, 2381}, /* -40℃~-32℃ */
  { 2730, 2736, 2724}, { 3097, 3104, 3091}, { 3488, 3495, 3480}, { 3903, 3911, 3895}, { 4344, 4353, 4334}, /* -30℃~-22℃ */
  { 4811, 4821, 4801}, { 5306, 5318, 5295}, { 5831, 5843, 5818}, { 6385, 6399, 6371}, { 6970, 6985, 6955}, /* -20℃~-12℃ */
  { 7588, 7604, 7571}, { 8238, 8256, 8220}, { 8924, 8944, 8904}, { 9645, 9666, 9624}, {10403, 10426, 10380}, /* -10℃~ -2℃ */
  {11199, 11224, 11175}, {12035, 12062, 12008}, {12911, 12940, 12883}, {13830, 13861, 13799}, {14791, 14824, 14758}, /*   0℃~  8℃ */
  {15797, 15832, 15762}, {16849, 16886, 16811}, {17948, 17989, 17907}, {19096, 19139, 19053}, {20294, 20339, 20248}, /*  10℃~ 18℃ */
  {21542, 21590, 21494}, {22844, 22894, 22794}, {24200, 24253, 24147}, {25611, 25667, 25555}, {27081, 27139, 27022}, /*  20℃~ 28℃ */
  {28609, 28670, 28547}, {30196, 30261, 30131}, {31846, 31912, 31779}, {33558, 33627, 33490}, {35336, 35408, 35264}, /*  30℃~ 38℃ */
  {37181, 37254, 37107}, {39094, 39170, 39018}, {41077, 41155, 40998}, {43131, 43211, 43051}, {45258, 45339, 45178}, /*  40℃~ 48℃ */
  {47462, 47544, 47379}, {49741, 49824, 49658}, {52099, 52182, 52016}, {54538, 54621, 54456}, {57060, 57141, 56979}, /*  50℃~ 58℃ */
  {59666, 59746, 59587}, {62358, 62434, 62283}, {65140, 65211, 65069}
};

static const u16 AD_TSN5K[111] =
{
  1955,
  2038,
  2122,
  2209,
  2297,
  2386,
  2477,
  2569,
  2662,
  2756,
  2852,
  2948,
  3045,
  3142,
  3240,
  3338,
  3437,
  3536,
  3635,
  3733,
  3832,
  3930,
  4028,
  4125,
  4221,
  4317,
  4412,
  4506,
  4599,
  4694,
  4782,
  4871,
  4959,
  5046,
  5131,
  5214,
  5297,
  5377,
  5456,
  5533,
  5609,
  5683,
  5755,
  5826,
  5895,
  5963,
  6022,
  6093,
  6155,
  6216,
  6275,
  6332,
  6388,
  6443,
  6496,
  6547,
  6597,
  6646,
  6692,
  6738,
  6783,
  6826,
  6867,
  6908,
  6947,
  6985,
  7021,
  7057,
  7092,
  7125,
  7157,
  7189,
  7219,
  7248,
  7277,
  7304,
  7331,
  7357,
  7382,
  7406,
  7429,
  7452,
  7473,
  7495,
  7515,
  7535,
  7554,
  7573,
  7591,
  7608,
  7618,
  7641,
  7657,
  7672,
  7687,
  7702,
  7716,
  7729,
  7742,
  7757,
  7767,
  7779,
  7791,
  7802,
  7813,
  7823,
  7833,
  7843,
  7853,
  7862,
  7871,
};

static const u16 AD_TSNXiTa5K[111] =
{
  437,
  462,
  488,
  516,
  545,
  575,
  606,
  639,
  673,
  709,
  746,
  785,
  826,
  868,
  912,
  957,
  1005,
  1054,
  1105,
  1158,
  1213,
  1269,
  1328,
  1388,
  1451,
  1515,
  1581,
  1650,
  1720,
  1792,
  1866,
  1941,
  2019,
  2098,
  2178,
  2260,
  2345,
  2429,
  2516,
  2604,
  2693,
  2783,
  2873,
  2966,
  3058,
  3152,
  3246,
  3340,
  3435,
  3530,
  3623,
  3719,
  3814,
  3908,
  4002,
  4096,
  4189,
  4282,
  4374,
  4465,
  4555,
  4644,
  4733,
  4819,
  4905,
  4990,
  5074,
  5156,
  5237,
  5316,
  5394,
  5470,
  5545,
  5619,
  5690,
  5761,
  5830,
  5897,
  5963,
  6028,
  6090,
  6152,
  6211,
  6269,
  6326,
  6381,
  6435,
  6488,
  6538,
  6588,
  6636,
  6683,
  6729,
  6773,
  6816,
  6858,
  6898,
  6937,
  6975,
  7012,
  7048,
  7083,
  7117,
  7150,
  7181,
  7212,
  7241,
  7270,
  7298,
  7325,
  7351,
};


static const u16 AD_TSN50K[140] =
{
  895,
  936,
  979,
  1023,
  1068,
  1115,
  1163,
  1213,
  1264,
  1316,
  1370,
  1425,
  1482,
  1540,
  1600,
  1661,
  1723,
  1786,
  1851,
  1917,
  1985,
  2053,
  2123,
  2194,
  2265,
  2338,
  2412,
  2487,
  2562,
  2639,
  2716,
  2794,
  2872,
  2951,
  3031,
  3111,
  3191,
  3271,
  3352,
  3433,
  3514,
  3595,
  3676,
  3757,
  3838,
  3918,
  3999,
  4078,
  4158,
  4237,
  4315,
  4393,
  4470,
  4547,
  4622,
  4698,
  4772,
  4845,
  4918,
  4989,
  5060,
  5130,
  5198,
  5266,
  5333,
  5398,
  5463,
  5526,
  5589,
  5650,
  5710,
  5769,
  5827,
  5884,
  5939,
  5994,
  6047,
  6100,
  6151,
  6201,
  6250,
  6298,
  6345,
  6391,
  6435,
  6479,
  6522,
  6564,
  6604,
  6644,
  6683,
  6721,
  6757,
  6793,
  6829,
  6863,
  6896,
  6929,
  6960,
  6991,
  7021,
  7051,
  7079,
  7107,
  7134,
  7160,
  7186,
  7211,
  7235,
  7259,
  7282,
  7305,
  7327,
  7348,
  7369,
  7389,
  7409,
  7428,
  7446,
  7464,
  7482,
  7499,
  7516,
  7532,
  7548,
  7563,
  7578,
  7593,
  7607,
  7621,
  7634,
  7648,
  7660,
  7673,
  7685,
  7697,
  7708,
  7719,
  7730,
  7741,
};

static const u16 AD_TSNXiTa50K[121] =
{
  430,
  451,
  472,
  495,
  518,
  543,
  568,
  594,
  621,
  649,
  678,
  709,
  739,
  772,
  805,
  839,
  875,
  911,
  949,
  988,
  1027,
  1068,
  1111,
  1154,
  1198,
  1244,
  1291,
  1339,
  1388,
  1438,
  1489,
  1542,
  1596,
  1650,
  1706,
  1763,
  1821,
  1880,
  1940,
  2001,
  2063,
  2126,
  2189,
  2254,
  2319,
  2386,
  2453,
  2520,
  2588,
  2657,
  2727,
  2797,
  2867,
  2938,
  3010,
  3082,
  3153,
  3225,
  3298,
  3371,
  3443,
  3516,
  3590,
  3662,
  3734,
  3807,
  3879,
  3952,
  4024,
  4094,
  4165,
  4236,
  4307,
  4376,
  4446,
  4514,
  4582,
  4650,
  4717,
  4783,
  4849,
  4913,
  4978,
  5041,
  5103,
  5165,
  5226,
  5286,
  5346,
  5404,
  5461,
  5518,
  5574,
  5629,
  5683,
  5736,
  5788,
  5839,
  5890,
  5939,
  5988,
  6036,
  6083,
  6129,
  6174,
  6218,
  6261,
  6304,
  6345,
  6387,
  6426,
  6466,
  6504,
  6542,
  6578,
  6614,
  6650,
  6684,
  6718,
  6751,
  6784,
};


static const u16 AD_TSN10KZHOUJU[140] =
{
  226, //-40
  241, //-39
  257, //-38
  274, //-37
  293, //-36
  312, //-35
  332, //-34
  353, //-33
  376, //-32
  400, //-31
  424, //-30
  451, //-29
  478, //-28
  507, //-27
  537, //-26
  569, //-25
  602, //-24
  636, //-23
  678, //-22
  717, //-21
  752, //-20
  793, //-19
  835, //-18
  880, //-17
  926, //-16
  973, //-15
  1023,  //-14
  1074,  //-13
  1127,  //-12
  1182,  //-11
  1239,  //-10
  1298,  //-9
  1358,  //-8
  1420,  //-7
  1484,  //-6
  1550,  //-5
  1618,  //-4
  1687,  //-3
  1758,  //-2
  1830,  //-1
  1905,  //0
  1981,  //1
  2059,  //2
  2138,  //3
  2218,  //4
  2301,  //5
  2384,  //6
  2469,  //7
  2554,  //8
  2641,  //9
  2728,  //10
  2817,  //11
  2906,  //12
  2996,  //13
  3086,  //14
  3177,  //15
  3268,  //16
  3360,  //17
  3452,  //18
  3544,  //19
  3636,  //20
  3791,  //21
  3819,  //22
  3910,  //23
  4002,  //24
  4092,  //25
  4182,  //26
  4271,  //27
  4360,  //28
  4448,  //29
  4535,  //30
  4621,  //31
  4706,  //32
  4790,  //33
  4873,  //34
  4955,  //35
  5035,  //36
  5115,  //37
  5193,  //38
  5269,  //39
  5345,  //40
  5419,  //41
  5492,  //42
  5563,  //43
  5633,  //44
  5702,  //45
  5769,  //46
  5834,  //47
  5899,  //48
  5962,  //49
  6023,  //50
  6083,  //51
  6141,  //52
  6198,  //53
  6254,  //54
  6308,  //55
  6361,  //56
  6413,  //57
  6463,  //58
  6512,  //59
  6559,  //60
  6606,  //61
  6651,  //62
  6694,  //63
  6737,  //64
  6779,  //65
  6294,  //66
  6858,  //67
  6896,  //68
  6992,  //69
  6969,  //70
  7004,  //71
  7038,  //72
  7089,  //73
  7102,  //74
  7133,  //75
  7163,  //76
  7193,  //77
  7221,  //78
  7248,  //79
  7275,  //80
  7301,  //81
  7325,  //82
  7350,  //83
  7374,  //84
  7396,  //85
  7418,  //86
  7440,  //87
  7461,  //88
  7481,  //89
  7501,  //90
  7520,  //91
  7538,  //92
  7556,  //93
  7573,  //94
  7590,  //95
  7606,  //96
  7622,  //97
  7638,  //98
  7652,  //99
};

static const u16 AD_TSN50K_ZHOUJU[140] =
{
  282, //-10
  297, //-9
  313, //-8
  330, //-7
  347, //-6
  365, //-5
  384, //-4
  404, //-3
  424, //-2
  446, //-1
  468, //-0
  491, //-1
  515, //-2
  541, //-3
  566, //-4
  593, //-5
  621, //-6
  651, //-7
  681, //-8
  712, //-9
  744, //-10
  778, //-11
  812, //-12
  847, //-13
  884, //-14
  922, //-15
  961, //-16
  1000,  //-17
  1042,  //-18
  1085,  //-19
  1128,  //-20
  1173,  //-21
  1219,  //-22
  1266,  //-23
  1315,  //-24
  1364,  //-25
  1415,  //-26
  1466,  //-27
  1519,  //-28
  1574,  //-29
  1629,  //-30
  1685,  //-31
  1743,  //-32
  1801,  //-33
  1861,  //-34
  1922,  //-35
  1983,  //-36
  2045,  //-37
  2109,  //-38
  2173,  //-39
  2239,  //-40
  2305,  //-41
  2371,  //-42
  2439,  //-43
  2507,  //-44
  2576,  //-45
  2646,  //-46
  2715,  //-47
  2787,  //-48
  2858,  //-49
  2929,  //-50
  3001,  //-51
  3073,  //-52
  3145,  //-53
  3218,  //-54
  3291,  //-55
  3364,  //-56
  3437,  //-57
  3509,  //-58
  3583,  //-59
  3655,  //-60
  3728,  //-61
  3801,  //-62
  3875,  //-63
  3946,  //-64
  4018,  //-65
  4090,  //-66
  4162,  //-67
  4233,  //-68
  4303,  //-69
  4373,  //-70
  4442,  //-71
  4510,  //-72
  4578,  //-73
  4646,  //-74
  4713,  //-75
  4779,  //-76
  4845,  //-77
  4909,  //-78
  4974,  //-79
  5036,  //-80
  5099,  //-81
  5160,  //-82
  5221,  //-83
  5282,  //-84
  5340,  //-85
  5398,  //-86
  5456,  //-87
  5513,  //-88
  5568,  //-89
  5623,  //-90
  5677,  //-91
  5729,  //-92
  5781,  //-93
  5832,  //-94
  5883,  //-95
  5932,  //-96
  5980,  //-97
  6028,  //-98
  6074,  //-99
  6120,  //-100
  6165,  //-101
  6209,  //-102
  6252,  //-103
  6294,  //-104
  6335,  //-105
  6376,  //-106
  6416,  //-107
  6455,  //-108
  6493,  //-109
  6530,  //-110
  6566,  //-111
  6602,  //-112
  6637,  //-113
  6671,  //-114
  6704,  //-115
  6737,  //-116
  6769,  //-117
  6800,  //-118
  6831,  //-119
  6861,  //-120
  6890,  //-121
  6919,  //-122
  6947,  //-123
  6974,  //-124
  7000,  //-125
  7027,  //-126
  7052,  //-127
  7077,  //-128
  7101,  //-129
};

#define AD_ErrMin     (6)
#define AD_ErrMax     (u16)((1012))

//static void SensorRun(TSensor * SENSORx);

static s16 AD2Temp(u8 type, u16 ad_value);

TSensor Sensors[SNS_COUNT];

void SENSOR_Init(/*TSensor * const SENSORx, const u16 failure_set_time, const u16 failure_clr_time*/)
{
  SNS_Td.num = 0;
  SNS_Td.DataVal        = -500;
  SNS_Td.s16LastDataVal    = -500;
  SNS_Td.FailureFlg     = 0;
  SNS_Td.FinalADVal     = 0;
  SNS_Td.SamplADVal     = 0;
  SNS_Td.TimeCnt        = 0;
  SNS_Td.Type           = TSN_ZHOUJU_50K;
  SNS_Td.isRev          = 0; 
  SNS_Td.isReplaceEn    = 1; //0;
  SNS_Td.WarnFlg        = 0;

  SNS_Ts.num = 1;
  SNS_Ts.DataVal        = -500;
  SNS_Ts.s16LastDataVal    = -500;
  SNS_Ts.FailureFlg     = 0;
  SNS_Ts.FinalADVal     = 0;
  SNS_Ts.SamplADVal     = 0;
  SNS_Ts.TimeCnt        = 0;
  SNS_Ts.Type           = TSN_ZHOUJU_10K;
  SNS_Ts.isRev          = 0; 
  SNS_Ts.isReplaceEn    = 1; //0;
  SNS_Ts.WarnFlg        = 0;

  SNS_Tao.num = 2;
  SNS_Tao.DataVal        = -500;
  SNS_Tao.s16LastDataVal    = -500;
  SNS_Tao.FailureFlg     = 0;
  SNS_Tao.FinalADVal     = 0;
  SNS_Tao.SamplADVal     = 0;
  SNS_Tao.TimeCnt        = 0;
  SNS_Tao.Type           = TSN_ZHOUJU_10K;
  SNS_Tao.isRev          = 0; 
  SNS_Tao.isReplaceEn    = 1;
  SNS_Tao.WarnFlg        = 0;

  /*
  SNS_Tdef.num = 3;
  SNS_Tdef.DataVal        = -500;
  SNS_Tdef.FailureFlg     = 0;
  SNS_Tdef.FinalADVal     = 0;
  SNS_Tdef.SamplADVal     = 0;
  SNS_Tdef.TimeCnt        = 0;
  SNS_Tdef.Type           = TSN_ZHOUJU_10K;
  */
  SNS_Tcm.num = 3;
  SNS_Tcm.DataVal        = -500;
  SNS_Tcm.s16LastDataVal    = -500;
  SNS_Tcm.FailureFlg     = 0;
  SNS_Tcm.FinalADVal     = 0;
  SNS_Tcm.SamplADVal     = 0;
  SNS_Tcm.TimeCnt        = 0;
  SNS_Tcm.Type           = TSN_ZHOUJU_10K;
  SNS_Tcm.isRev          = 0; 
  SNS_Tcm.isReplaceEn    = 1; //0;
  SNS_Tcm.WarnFlg        = 0;

  /*
  SNS_Tliq.num = 4;
  SNS_Tliq.DataVal        = -500;
  SNS_Tliq.FailureFlg     = 0;
  SNS_Tliq.FinalADVal     = 0;
  SNS_Tliq.SamplADVal     = 0;
  SNS_Tliq.TimeCnt        = 0;
  SNS_Tliq.Type           = TSN_ZHOUJU_10K;
  */
  SNS_TidrEm.num = 4;
  SNS_TidrEm.DataVal        = -500;
  SNS_TidrEm.s16LastDataVal    = -500;
  SNS_TidrEm.FailureFlg     = 0;
  SNS_TidrEm.FinalADVal     = 0;
  SNS_TidrEm.SamplADVal     = 0;
  SNS_TidrEm.TimeCnt        = 0;
  SNS_TidrEm.Type           = TSN_ZHOUJU_10K;
  SNS_TidrEm.isRev          = 1; 
  SNS_TidrEm.isReplaceEn    = 0;
  SNS_TidrEm.WarnFlg        = 0;
  
  SNS_ToutDef.num = 5;
  SNS_ToutDef.DataVal        = -500;
  SNS_ToutDef.s16LastDataVal    = -500;
  SNS_ToutDef.FailureFlg     = 0;
  SNS_ToutDef.FinalADVal     = 0;
  SNS_ToutDef.SamplADVal     = 0;
  SNS_ToutDef.TimeCnt        = 0;
  SNS_ToutDef.Type           = TSN_ZHOUJU_10K;
  SNS_ToutDef.isRev          = 1;
  SNS_ToutDef.isReplaceEn    = 0;
  SNS_ToutDef.WarnFlg        = 0;
  
  /* 
  SNS_Tin.num=6;
  SNS_Tin.DataVal        = -500;
  SNS_Tin.FailureFlg     = 0;
  SNS_Tin.FinalADVal     = 0;
  SNS_Tin.SamplADVal     = 0;
  SNS_Tin.TimeCnt        = 0;
  SNS_Tin.Type           = TSN_ZHOUJU_10K;
  */

  SNS_Tindoor.num = 6;
  SNS_Tindoor.DataVal        = -500;
  SNS_Tindoor.s16LastDataVal    = -500;
  SNS_Tindoor.FailureFlg     = 0;
  SNS_Tindoor.FinalADVal     = 0;
  SNS_Tindoor.SamplADVal     = 0;
  SNS_Tindoor.TimeCnt        = 0;
  SNS_Tindoor.Type           = TSN_ZHOUJU_10K;
  SNS_Tindoor.isRev          = 0; 
  SNS_Tindoor.isReplaceEn    = 1;
  SNS_Tindoor.WarnFlg        = 0;

  /* 
  SNS_Tout.num=7;
  SNS_Tout.DataVal        = -500;
  SNS_Tout.FailureFlg     = 0;
  SNS_Tout.FinalADVal     = 0;
  SNS_Tout.SamplADVal     = 0;
  SNS_Tout.TimeCnt        = 0;
  SNS_Tout.Type           = TSN_ZHOUJU_10K;
  */
  
  SNS_TidrFanout.num = 7;
  SNS_TidrFanout.DataVal        = -500;
  SNS_TidrFanout.s16LastDataVal    = -500;
  SNS_TidrFanout.FailureFlg     = 0;
  SNS_TidrFanout.FinalADVal     = 0;
  SNS_TidrFanout.SamplADVal     = 0;
  SNS_TidrFanout.TimeCnt        = 0;
  SNS_TidrFanout.Type           = TSN_ZHOUJU_10K;
  SNS_TidrFanout.isRev          = 1; 
  SNS_TidrFanout.isReplaceEn    = 0;
  SNS_TidrFanout.WarnFlg        = 0;

  /* 
  if(E2Data.Variables.UsePressureHigh == 0)
  {
    SNS_Ttank.num = 8;
    SNS_Ttank.DataVal        = -500;
    SNS_Ttank.FailureFlg     = 0;
    SNS_Ttank.FinalADVal     = 0;
    SNS_Ttank.SamplADVal     = 0;
    SNS_Ttank.TimeCnt        = 0;
    SNS_Ttank.Type           = TSN_ZHOUJU_10K;
  }
  else
  */
  {
    SNS_Pd.num = 12;
    SNS_Pd.DataVal        = 0;
    SNS_Pd.s16LastDataVal    = 0;
    SNS_Pd.FailureFlg     = 0;
    SNS_Pd.FinalADVal     = 0;
    SNS_Pd.SamplADVal     = 0;
    SNS_Pd.TimeCnt        = 0;
    SNS_Pd.Type           = PS_50BAR;
    SNS_Pd.isRev          = 0; 
    SNS_Pd.isReplaceEn    = 1;
    SNS_Pd.WarnFlg        = 0;
  }

  SNS_Ps.num = 13;
  SNS_Ps.DataVal        = 0;
  SNS_Ps.s16LastDataVal    = 0;
  SNS_Ps.FailureFlg     = 0;
  SNS_Ps.FinalADVal     = 0;
  SNS_Ps.SamplADVal     = 0;
  SNS_Ps.TimeCnt        = 0;
  SNS_Ps.Type           = PS_20BAR;
  SNS_Ps.isRev          = 0; 
  SNS_Ps.isReplaceEn    = 1;
  SNS_Ps.WarnFlg        = 0;
}

/**********************************************************
Description:
Input:      None
Output:     None
Return:     None
**********************************************************/
void SENSOR_Run(void)
{
  TSensor *SENSORx;
  for(SENSORx = Sensors; SENSORx < (Sensors + SNS_COUNT); SENSORx++)
  {
    SensorRun(SENSORx);
  }
}

/**********************************************************
Description:
Input:
Output:     None
Return:     None
**********************************************************/
void SensorRun(TSensor *SENSORx)
{
  u16 Ad_sm = 0;
  u8 IsADValOK = 0;

  /*00上位机模拟温度00*/
  if(Getsimulated_TempPDPS(SENSORx->num) != NOsimulated)
  {
    if (SENSORx->num == 13)
    {
      SENSORx->DataVal = Getsimulated_TempPDPS(SENSORx->num);
      MyPs_t = GetSatTemp(SENSORx->DataVal, AvePoint);
    }
    else if (SENSORx->num == 12)
    {
      SENSORx->DataVal = Getsimulated_TempPDPS(SENSORx->num);
      MyPd_t = GetSatTemp(SENSORx->DataVal, AvePoint);
    }
    else
      SENSORx->DataVal = Getsimulated_TempPDPS(SENSORx->num);

    SENSORx->TimeCnt = 0;
    SENSORx->FailureFlg = RESET;
    SENSORx->WarnFlg = 0; //append,Leo

    return ;
  }

  IsADValOK = (u8)(SENSORx->SamplADVal > AD_ErrMin && SENSORx->SamplADVal < AD_ErrMax);

  if(RESET == IsADValOK)
  {
    if(SENSORx->TimeCnt < 5)
      SENSORx->TimeCnt++;
    else
    {
      ///SENSORx->FailureFlg = SET;
      if ( SENSORx->isRev ) 
      {
        SENSORx->FailureFlg = RESET; 
        SENSORx->WarnFlg = RESET;
      }
      else if ( SENSORx->isReplaceEn )
      {
        SENSORx->WarnFlg = SET;
      }
      else
      {
        SENSORx->FailureFlg = SET;
      }
    }
  }
  else
  {
    if(SENSORx->TimeCnt > 3)
      SENSORx->TimeCnt--;
    else
    {
      SENSORx->TimeCnt = 0;
      SENSORx->FailureFlg = RESET;
      SENSORx->WarnFlg = RESET;
      
      /*
      Ad_sm = SENSORx->FinalADVal<<2;
      Ad_sm -= SENSORx->FinalADVal;
      Ad_sm += SENSORx->SamplADVal;
      //Ad_sm >>= 3;
      Ad_sm = (Ad_sm + 2) >> 2;
      */

      Ad_sm = SENSORx->SamplADVal;

      if (SENSORx->FinalADVal != Ad_sm)
      {
        SENSORx->FinalADVal = Ad_sm;

        if (SENSORx->Type == PS_20BAR)
        {
          SENSORx->DataVal = AD2PS(Ad_sm);
          //SENSORx->LastDataVal = SENSORx->DataVal;
          MyPs_t = GetSatTemp(SENSORx->DataVal, AvePoint);
        }
        else if (SENSORx->Type == PS_50BAR)
        {
          SENSORx->DataVal = AD2PD(Ad_sm);
          //SENSORx->LastDataVal = SENSORx->DataVal;
          MyPd_t = GetSatTemp(SENSORx->DataVal, AvePoint);
        }
        else
        {
          SENSORx->DataVal = AD2Temp(SENSORx->Type, Ad_sm);
          //SENSORx->LastDataVal = SENSORx->DataVal;
        }
      }
    }
  }

  if (SENSORx->FailureFlg) 
  {
    if ((SENSORx->Type == PS_20BAR) || (SENSORx->Type == PS_50BAR))
      SENSORx->DataVal = 0;
    else
      SENSORx->DataVal = -500;
  }
}

s16 GetSatTemp(u16 p, u8 point)
{
  u16 idx, start = 0, end = 57;
  u16 temp = 0;
  u32 p32 = p;

  //-50℃泡点压力9.69kPa(乘以16等于155),露点9.51kPa(乘以16等于152) 0
  // 64℃泡点压力4075.7kPa(乘以16等于65211),露点4066.8kPa(乘以16等于65069) 0
  p32 <<= 4;
  switch(point)
  {
    case AvePoint:
      //平均值 0
      if(p32 <= 154)return -500;
      else if(p32 >= 65140)return 640;

      while(end > (start + 1))
      {
        idx = start + end;
        idx >>= 1;
        if(p32 < SatPress_R410[idx].Ave)end  = idx;
        else start = idx;
      }

      p32 -= SatPress_R410[start].Ave;
      temp = SatPress_R410[end].Ave - SatPress_R410[start].Ave;
      break;

    case BubPoint:
      //蒸发过程 0
      if(p32 <= 155)return -500;
      else if(p32 >= 65211)return 640;

      while(end > (start + 1))
      {
        idx = start + end;
        idx >>= 1;
        if(p32 < SatPress_R410[idx].Bub)end  = idx;
        else start = idx;
      }

      p32 -= SatPress_R410[start].Bub;
      temp = SatPress_R410[end].Bub - SatPress_R410[start].Bub;
      break;

    case DewPoint:
      //冷凝过程   0
      if(p32 <= 152)return -500;
      else if(p32 >= 65069)return 640;

      while(end > (start + 1))
      {
        idx = start + end;
        idx >>= 1;
        if(p32 < SatPress_R410[idx].Dew)end  = idx;
        else start = idx;
      }

      p32 -= SatPress_R410[start].Dew;
      temp = SatPress_R410[end].Dew - SatPress_R410[start].Dew;
  }

  if(p32 && temp)
  {
    p32 *= 20;
    p32 += temp / 2;
    p32 /= temp;
  }
  else p32 = 0;
  p32 += start * 20;

  return ((s16)p32 - 500);
}

/**********************************************************
Description:
Input:
Output:     None
Return:
***********************************************************/

s16 AD2PS(u16 ad_value)
{
  s16 ret = 0;
  s16 temp = 0;

  if (ad_value < 103) ret = 0;
  else if (ad_value > 920) ret = (u16)E2Data.Variables.PressureLowSize * 100;
  else
  {
    ret = (s16)((s32)2500*(s32)ad_value/1023) - 250;
    //ret = (s16)(((s32)E2Data.Variables.PressureLowSize * 100 * (s32)ad_value) / (920 - 103) - (s32)E2Data.Variables.PressureLowSize * 100 * 103 / (920 - 103));
  }

  return ret;
}

s16 AD2PD(u16 ad_value)
{
  s16 ret;
  s16 temp;
  if (ad_value < 103) ret = 0;
  else if (ad_value > 920) ret = (u16)E2Data.Variables.PressureHighSize * 100;
  else
  {
    ret = (s16)(((s32)E2Data.Variables.PressureHighSize * 100 * (s32)ad_value) / (920 - 103) - (s32)E2Data.Variables.PressureHighSize * 100 * 103 / (920 - 103));
  }
  return ret;
}


/**********************************************************
Description:
Input:
Output:     None
Return:
***********************************************************/
s16 AD2Temp(u8 type, u16 ad_value)
{
  u16 start = 0, end, mid;
  s16 offset;
  u16 val, t;
  const u16 *p = NULL;

  ad_value <<= 3;
  if (type == TSN_5K)
  {
    offset = 300;
    end = 110;
    p = (const u16*)AD_TSN5K;
  }
  else if (type == TSN_XITA_10K)
  {
    offset = 300;
    end = 110;
    p = (const u16*)AD_TSNXiTa5K;
  }
  else if (type == TSN_XITA_50K)
  {
    offset = 0;
    end = 120;
    p = (const u16*)AD_TSN50K_ZHOUJU;
  }
  else if (type == TSN_ZHOUJU_10K)
  {
    offset = 400;
    end = 139;
    p = (const u16*)AD_TSN10KZHOUJU;
  }
  else if (type == TSN_ZHOUJU_50K)
  {
    offset = 100;
    end = 139;
    p = (const u16*)AD_TSN50K_ZHOUJU;
  }
  else
  {
    offset = 0;
    end = 139;
    p = (const u16*)AD_TSN50K;
  }

  if (ad_value >= (u16)AD_ErrMax * 8) return -500;
  else if(ad_value >= p[end])return (s16)(end - offset);
  else if(ad_value <= p[0])return (s16)(0 - offset);

  while(1)
  {
    mid = (start + end) >> 1;
    if(ad_value < p[mid]) end  = mid;
    else start = mid;

    if(end <= (start + 1))
      break;
  }

  t = p[end] - p[start];
  val = (ad_value - p[start]) * 10;
  val += (t >> 1);
  val /= t;

  return ((s16)(val + start * 10) - offset);
}

void TSensorReplace(void)
{
  static u16 TaoErrHoldTime = 0;
  static u16 TcmErrHoldTime = 0;
  u8 i = 0;
 
  if ( SwType.SwTest ) 
  {
    for ( i = 0; i < SNS_COUNT; i++ ) 
    {
      Sensors[i].isReplaceEn = 0;
      Sensors[i].isRev = 0;
    }
    return; 
  }

  if ( TaoErr_TMR == TMR_NULL ) TaoErr_TMR = TMR_Get(TMR_1SEC, TMR_DIR_INC, TMR_STATE_RUNNING, 0);

  //温度传感器替代 0
  //1.
  if ( SNS_Tindoor.isReplaceEn )
  {
    if ( SNS_Tindoor.WarnFlg )
    {
      MyTindoor = MyPs_t + 10 degree; 

      if ( SNS_Ps.isReplaceEn && SNS_Ps.WarnFlg )
       SNS_Tindoor.FailureFlg = 1;
    }
  }
  
  //2.
  if ( SNS_Tao.isReplaceEn )
  {
    if ( SNS_Tao.WarnFlg )
    {
      SNS_Tao.DataVal = SNS_Tao.s16LastDataVal;
      TaoErrHoldTime = 0;
      TMR_Start(TaoErr_TMR);
      if ( TMR_GetVal(TaoErr_TMR) > (u32)12*3600 )
      {
        //SNS_Tao.FailureFlg = 1; 
        TMR_Stop(TaoErr_TMR);  
        TMR_SetVal(TaoErr_TMR,0);
      }
    }
    else
    {
      TMR_Stop(TaoErr_TMR);  
      TMR_SetVal(TaoErr_TMR,0);

      TaoErrHoldTime++;
      if ( TaoErrHoldTime > 2500 )
      {
        SNS_Tao.s16LastDataVal = SNS_Tao.DataVal;
        TaoErrHoldTime = 0;
      }
    }
  }
  else
  {
    TMR_Stop(TaoErr_TMR);  
    TMR_SetVal(TaoErr_TMR,0);
    TaoErrHoldTime = 0;
  }

  //3.
  if ( SNS_Pd.isReplaceEn )
  {
    if ( SNS_Pd.WarnFlg && SNS_Tcm.FailureFlg == 0 )
    {
      MyPd_t = MyTcm;
    }
  }

  //4.
  if ( SNS_Ps.isReplaceEn )
  {
    if ( SNS_Ps.WarnFlg && SNS_Tindoor.FailureFlg == 0 && SNS_Tindoor.WarnFlg == 0 )
    {
      MyPs_t = MyTindoor - 10 degree; 
    }
  }

  //5.排气故障,按90度  0
  if ( SNS_Td.isReplaceEn )
  {
    if ( SNS_Td.WarnFlg )
    {
      MyTd = 90 degree;
    }
  }

  //6.吸气故障, 0
  if ( SNS_Ts.isReplaceEn )
  {
    if ( SNS_Ts.WarnFlg )
    {
      MyTs = MyTindoor - 5 degree; 

      if ( SNS_Tindoor.WarnFlg )
      {
        SNS_Ts.FailureFlg = 1;
      }
    }
  }

  //7.外盘管故障, 0
  if ( SNS_Tcm.isReplaceEn )
  {
    if ( SNS_Tcm.WarnFlg )
    {
      SNS_Tcm.DataVal = SNS_Tcm.s16LastDataVal;
      TcmErrHoldTime = 0;
    }
    else
    {
      TcmErrHoldTime++;
      if ( TcmErrHoldTime > 2500 )
      {
        SNS_Tcm.s16LastDataVal = SNS_Tcm.DataVal;
        TcmErrHoldTime = 0;
      }
    }
  }
}

//DefineError(TdefSSError, "A2-0",
DefineError(ToutDefSSError, "A2-0",
            ERR_Owner_System,
            ERR_Valid_Always,
            ERR_TimerClear,
            LockCount(0), LockTime(0),
            CheckPointCount(1))
{
  10
}
EndErrorDefine

//CheckErrorFor(TdefSSError)
CheckErrorFor(ToutDefSSError)
if(SNS_ToutDef.isRev) return NoCheckPoint;
if(SNS_ToutDef.FailureFlg)
  return CheckPoint(1);
else
  return NoCheckPoint;
EndCheckError

DefineError(TcmSSError, "A8-0",
            ERR_Owner_System,
            ERR_Valid_Always,
            ERR_TimerClear,
            LockCount(0), LockTime(0),
            CheckPointCount(1))
{
  10
}
EndErrorDefine

CheckErrorFor(TcmSSError)
if(SNS_Tcm.isRev) return NoCheckPoint;
if(SNS_Tcm.FailureFlg)return CheckPoint(1);
else return NoCheckPoint;
EndCheckError

DefineError(TdSSError, "A4-0",
            ERR_Owner_System,
            ERR_Valid_Always,
            ERR_TimerClear,
            LockCount(0), LockTime(0),
            CheckPointCount(1))
{
  10
}
EndErrorDefine

CheckErrorFor(TdSSError)
if(SNS_Td.FailureFlg)return CheckPoint(1);
else return NoCheckPoint;
EndCheckError

DefineError(TsSSError, "A7-0",
            ERR_Owner_System,
            ERR_Valid_Always,
            ERR_TimerClear,
            LockCount(0), LockTime(0),
            CheckPointCount(1))
{
  10
}
EndErrorDefine

CheckErrorFor(TsSSError)
if(SNS_Ts.isRev) return NoCheckPoint;
if(SNS_Ts.FailureFlg)return CheckPoint(1);
else return NoCheckPoint;
EndCheckError

DefineError(TaoSSError, "A1-0",
            ERR_Owner_System,
            ERR_Valid_Always,
            ERR_TimerClear,
            LockCount(0), LockTime(0),
            CheckPointCount(1))
{
  10
}
EndErrorDefine

CheckErrorFor(TaoSSError)
if(SNS_Tao.isRev) return NoCheckPoint;
if(SNS_Tao.FailureFlg)return CheckPoint(1);
else return NoCheckPoint;
EndCheckError

DefineError(PsSError, "AC-0",
            ERR_Owner_System,
            ERR_Valid_Always,
            ERR_TimerClear,
            LockCount(0), LockTime(0),
            CheckPointCount(1))
{
  10
}
EndErrorDefine

CheckErrorFor(PsSError)
if(SNS_Ps.isRev) return NoCheckPoint;

if(SNS_Ps.FailureFlg && E2Data.Variables.UsePressureLow)
  return CheckPoint(1);
else
  return NoCheckPoint;
EndCheckError

DefineError(PdSError, "AB-0",
            ERR_Owner_System,
            ERR_Valid_Always,
            ERR_TimerClear,
            LockCount(0), LockTime(0),
            CheckPointCount(1))
{
  10
}
EndErrorDefine

CheckErrorFor(PdSError)
if(SNS_Pd.isRev) return NoCheckPoint;

if(SNS_Pd.FailureFlg && E2Data.Variables.UsePressureHigh)
  return CheckPoint(1);
else
  return NoCheckPoint;
EndCheckError


