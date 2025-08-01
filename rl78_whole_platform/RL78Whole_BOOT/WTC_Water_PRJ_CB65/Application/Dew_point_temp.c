#include "r_cg_macrodriver.h"
//#include "mytypedefine.h"
//#include "DCPump.h"
//#include "RunStsMk.h"
//#include "MdMake.h"
//#include "EeValue1.h"
//#include "Sensors.h"
#include "Dew_point_temp.h"


#define C_OFFSET ((float)273.15)

#define n1 ((float)0.11670521452767e4)
#define n6 ((float)0.14915108613530e2)
#define n2 ((float)-0.72421316703206e6)
#define n7 ((float)-0.48232657361591e4)
#define n3 ((float)-0.17073846940092e2)
#define n8 ((float)0.40511340542057e6)
#define n4 ((float)0.12020824702470e5)
#define n9 ((float)-0.23855557567849)
#define n5  ((float)-0.32325550322333e7)
#define n10 ((float) 0.65017534844798e3)

double my_log(double x)
{
    double result = 0.0;
    double term = (x-1)/(x+1);
    double term_squared = term*term;
    double term_power = term;
    int i;
    for (i = 1; i < 50; i += 2)
    {
        result += term_power/i;
        term_power *= term_squared;
    }
    return 2 * result;
}

double myexp(double x)
{
    int i,k,m,t;
    int xm=(int)x; 
    double sum;
    double e ;
    double ef;
    double z ;
    double sub=x-xm;
    m=1;      //阶乘算法分母   
    e=1.0;  //e的xm   
    ef=1.0;  
    t=10;      //算法精度   
    z=1;  //分子初始化   
    sum=1;   

    if (xm<0)
    {       
        xm=(-xm);
        for(k=0;k<xm;k++){ef*=2.718281;}
        e/=ef;
    }
    else 
    { 
        for(k=0;k<xm;k++)
        {e*=2.718281;}
    }

    for(i=1;i<t;i++)
    {
      m*=i;
      z*=sub;  
      sum+=z/m;
    }
    return sum*e;
}

float  mysqrt(float m)
{
  float i=0;
  float x1,x2;
  while ((i*i)<=m)
  {
    i+=0.1;
  }
  x1=i;
    
  for (i=0;i<10;i++)
  {
    x2=m;
    x2/=x1;
    x2+=x1;
    x2/=2;
    x1=x2;

  }
  return x2;

}


float pvsWater(float T)
{
  //char TempStr[32];
  float th = T+n9/(T-n10);
  float A = (th+n1)*th+n2;
  float B = (n3*th+n4)*th+n5;
  float C = (n6*th+n7)*th+n8;
  float p = 2*C/(-B+mysqrt(B*B-4*A*C));
  p *= p;
  p *= p;
  
  return p*1e6;
}


#define k0 ((float)-5.8666426e3)
#define k1 ((float)2.232870244e1)
#define k2 ((float)1.39387003e-2)
#define k3 ((float)-3.4262402e-5)
#define k4 ((float)2.7040955e-8)
#define k5 ((float)6.7063522e-1)

float pvsIce(float T)
{
  float lnP;
  lnP = k0/T + k1 + (k2 + (k3 + (k4*T))*T)*T + k5*my_log(T);
  return myexp(lnP);
}
#define minT ((float)173.0) // -100 Deg. C.
#define maxT ((float)678)

float PVS(float T) {
  
  if (T<minT || T>maxT) return 0;
  else if (T<C_OFFSET)
    return pvsIce(T);
  else
    return pvsWater(T);
}


float solve(float y, float x0) 
{
  float x = x0;
  float maxCount = 10;
  int count = 0;
  float xNew;
  float dx;
  float z;
   float Temp;

  
  do {
    dx = x/1000;
    z=PVS(x);
    xNew = x + dx*(y-z)/(PVS(x+dx)-z);


    if(xNew>x)
        Temp=xNew-x;
    else
        Temp=x-xNew;
    
    if ((Temp/xNew)<0.0001) 
      return xNew;
    else if (count>maxCount)
    {
      xNew = 0;
    }
    
    x = xNew;
    count ++;
  } while (1);
  
  return xNew;
}

/*注意：这里的温度是绝对温度,如果是摄氏温度,要加上273.15
同样,得出的露点也是绝对露点温度,要减去273.15
*/
float dewPoint(float RH, float T)
{
  return solve(RH/100*PVS(T), T);
}

