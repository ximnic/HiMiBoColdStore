#include "r_cg_macrodriver.h"
#include "mytypedefine.h"
#include "PortDefine.h"
#include "PmvBsp.h"
#include "PmvDriver.h"

void PMV1_Step1(void)
{
  PMV_A_4 = 0;
  PMV_A_3 = 0;
  PMV_A_2 = 0;
  PMV_A_1 = 1;
}

void PMV1_Step2(void)
{
  PMV_A_4 = 0;
  PMV_A_3 = 0;
  PMV_A_2 = 1;
  PMV_A_1 = 1;
}

void PMV1_Step3(void)
{
  PMV_A_4 = 0;
  PMV_A_3 = 0;
  PMV_A_2 = 1;
  PMV_A_1 = 0;
}

void PMV1_Step4(void)
{
  PMV_A_4 = 0;
  PMV_A_3 = 1;
  PMV_A_2 = 1;
  PMV_A_1 = 0;
}

void PMV1_Step5(void)
{
  PMV_A_4 = 0;
  PMV_A_3 = 1;
  PMV_A_2 = 0;
  PMV_A_1 = 0;
}

void PMV1_Step6(void)
{
  PMV_A_4 = 1;
  PMV_A_3 = 1;
  PMV_A_2 = 0;
  PMV_A_1 = 0;
}

void PMV1_Step7(void)
{
  PMV_A_4 = 1;
  PMV_A_3 = 0;
  PMV_A_2 = 0;
  PMV_A_1 = 0;
}

void PMV1_Step8(void)
{
  PMV_A_4 = 1;
  PMV_A_3 = 0;
  PMV_A_2 = 0;
  PMV_A_1 = 1;
}

void PMV1_Shutdown(void)
{
  PMV_A_4 = 0;
  PMV_A_3 = 0;
  PMV_A_2 = 0;
  PMV_A_1 = 0;
}


void PMV2_Step1(void)
{
  PMV_B_4 = 0;
  PMV_B_3 = 0;
  PMV_B_2 = 0;
  PMV_B_1 = 1;
}

void PMV2_Step2(void)
{
  PMV_B_4 = 0;
  PMV_B_3 = 0;
  PMV_B_2 = 1;
  PMV_B_1 = 1;
}

void PMV2_Step3(void)
{
  PMV_B_4 = 0;
  PMV_B_3 = 0;
  PMV_B_2 = 1;
  PMV_B_1 = 0;
}

void PMV2_Step4(void)
{
  PMV_B_4 = 0;
  PMV_B_3 = 1;
  PMV_B_2 = 1;
  PMV_B_1 = 0;
}

void PMV2_Step5(void)
{
  PMV_B_4 = 0;
  PMV_B_3 = 1;
  PMV_B_2 = 0;
  PMV_B_1 = 0;
}

void PMV2_Step6(void)
{
  PMV_B_4 = 1;
  PMV_B_3 = 1;
  PMV_B_2 = 0;
  PMV_B_1 = 0;
}

void PMV2_Step7(void)
{
  PMV_B_4 = 1;
  PMV_B_3 = 0;
  PMV_B_2 = 0;
  PMV_B_1 = 0;
}

void PMV2_Step8(void)
{
  PMV_B_4 = 1;
  PMV_B_3 = 0;
  PMV_B_2 = 0;
  PMV_B_1 = 1;
}

void PMV2_Shutdown(void)
{
  PMV_B_4 = 0;
  PMV_B_3 = 0;
  PMV_B_2 = 0;
  PMV_B_1 = 0;
}


