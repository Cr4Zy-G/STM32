#include "bsp_servo_pwm.h"
#include "main.h"

extern TIM_HandleTypeDef htim8;


void cabin_open(void)
{
    __HAL_TIM_SetCompare(&htim8, TIM_CHANNEL_1, 600);
}
void cabin_close(void)
{
    __HAL_TIM_SetCompare(&htim8, TIM_CHANNEL_1,1500);
}

