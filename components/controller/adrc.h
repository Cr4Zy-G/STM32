#ifndef __ADRC_H_
#define __ADRC_H_
#include "arm_math.h"
/*****	 fhan	 ******
@parameters: r —— 速度因子，一般为期望输入的倍数
			 c —— 滤波因子
*/
typedef struct 
{
	float r;
	float T;
}Fhan_t;

typedef struct 
{
	float T;
	float x1;//跟踪的量
	float x2;//跟踪的微分量
}TDState_t;

static float fhan(float x1, float x2, Fhan_t *para);
#endif

