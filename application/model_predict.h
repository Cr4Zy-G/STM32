//
// Created by LQuadratic on 24-5-5.
//

#ifndef BALANCE_INFANTRY_2024_NEW_MODEL_PREDICT_H
#define BALANCE_INFANTRY_2024_NEW_MODEL_PREDICT_H

#include "main.h"
#include "arm_math.h"
#include "bsp_usart.h"
#include "cmsis_os.h"

//创建一个浮点型矩阵
#define mat arm_matrix_instance_f32
//初始化矩阵A，指定行和列
#define Matrix_Init arm_mat_init_f32
// 计算矩阵A和矩阵B的和
#define Matrix_Add arm_mat_add_f32
// 计算矩阵A和矩阵B的差
#define Matrix_Subtract arm_mat_sub_f32
// 计算矩阵A和矩阵B的乘积
#define Matrix_Multiply arm_mat_mult_f32
// 计算矩阵A的转置
#define Matrix_Transpose arm_mat_trans_f32
 // 计算矩阵A的逆
#define Matrix_Inverse arm_mat_inverse_f32

#define user_malloc pvPortMalloc

typedef struct
{
    float* StateNow;
		float* expectNow;

    uint8_t x_dot_size, u_size;

    mat x_k,u_k;
		mat x_expect, x_state;
    mat x_kminus,u_kminus;
    mat state_space_A;
    mat state_space_B;
    mat LQR_K;
    mat temp_matrix;

    int8_t Mat_status;

    float * x_data, *u_data;
    float * x_kminus_data, *u_kminus_data;
		float * exp_data, *x_state_data;
    float * ss_A_data;
    float * ss_B_data;
    float * K_data;
    float * temp_matrix_data;
    float * first_data;
}model_predict_t;

void ModelPredictInit(model_predict_t *mpc, uint8_t xdot_size, uint8_t u_size);
void ModelPredictCalc(model_predict_t *mpc);
void ModelPredictReset(model_predict_t *mpc);

#endif //BALANCE_INFANTRY_2024_NEW_MODEL_PREDICT_H
