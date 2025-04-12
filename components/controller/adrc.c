#include "adrc.h"
#include "main.h"

static float fhan(float x1, float x2, Fhan_t *para)
{
		float h, d, d0, y, a0, r, a;
		float res;
		r = para->r;
		h = para->h;
		d = r * h;
		d0 = h * d;
	
		y = x1 + h * x2;
		arm_sqrt_f32(d*d + 8 * r * fabs(y),&a0);

		if (fabs(y) < d0)
				a = x2 + y / h;
	 else
		{
			if (y >= 0.0f)
				a = x2 + (a0 - d) / 2;
			else
				a = x2 - (a0 - d) / 2;
		}
		
		if (fabs(a) > d)
		{
			if (a > 0)
				res = -r;
			else
				res = r;
		}
		else
				res = -r * a / d;

		return res;
}

void TD_Cal(TDState_t *state, Fhan_t *para)
{
	float fh;
	float x1, x2;
	x1 = state->x1;
	x2 = state->x2;
	fh = fhan(x1 , x2, para);
	state->x1 = x1 + x2 * state->T;
	state->x2 = x2 + fh * state->T;
}

static void fhan_Init(Fhan_t *fhan)				//fhan()函数：自抗扰技术中，离散系统最速控制综合函数的一种简化
{
	fhan->T = 0.005;
	fhan->r = 50;
}

void TD_Init(TDState_t *TDstate)
{
	TDstate->T = 0.005;
	TDstate->x1 = 0;
	TDstate->x2 = 0;
}

