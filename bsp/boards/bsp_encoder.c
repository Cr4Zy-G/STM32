//#include "bsp_encoder.h"
//#include "main.h"
//extern TIM_HandleTypeDef htim1,htim8;
//short Encoder_Left,Encoder_Right;             //左右编码器的脉冲计数

//void Read_Encoder(void)
//{
//    if(__HAL_TIM_IS_TIM_COUNTING_DOWN(&htim1))
//        Encoder_Left = (short)(__HAL_TIM_GET_COUNTER(&htim1));
//    else 
//        Encoder_Left = -(short) __HAL_TIM_GET_COUNTER(&htim1);
//    if(__HAL_TIM_IS_TIM_COUNTING_DOWN(&htim8))
//        Encoder_Right = (short)(__HAL_TIM_GET_COUNTER(&htim8));
//    else
//        Encoder_Right = -(short)(__HAL_TIM_GET_COUNTER(&htim8));
//    __HAL_TIM_SET_COUNTER(&htim1,0);
//    __HAL_TIM_SET_COUNTER(&htim8,0);
//}

