//
// Created by LQuadratic on 24-5-5.
//

#include "model_predict.h"
#include <string.h>
#include "user_lib.h"

uint16_t size_of_float = sizeof(float);

void ModelPredictInit(model_predict_t *mpc, uint8_t xdot_size, uint8_t u_size)
{
    mpc->x_dot_size = xdot_size;
    mpc->u_size = u_size;

    mpc->first_data = (float *)user_malloc(size_of_float * xdot_size);
    mpc->StateNow = (float *)user_malloc(size_of_float * xdot_size);
		mpc->expectNow = (float *)user_malloc(size_of_float * xdot_size);
    memset(mpc->StateNow, 0, size_of_float * mpc->x_dot_size);
		memset(mpc->expectNow, 0, size_of_float * mpc->x_dot_size);
	
		mpc->x_state_data = (float *)user_malloc(size_of_float * xdot_size);
		memset(mpc->x_state_data, 0, size_of_float * mpc->x_dot_size);
		Matrix_Init(&mpc->x_state, mpc->x_dot_size, 1, mpc->x_state_data);
	
		mpc->exp_data = (float *)user_malloc(size_of_float * xdot_size);
		memset(mpc->exp_data, 0, size_of_float * mpc->x_dot_size);
		Matrix_Init(&mpc->x_expect, mpc->x_dot_size, 1, mpc->exp_data);

    mpc->x_data = (float *)user_malloc(size_of_float * xdot_size);
    memset(mpc->x_data, 0, size_of_float * xdot_size);
    Matrix_Init(&mpc->x_k, mpc->x_dot_size, 1, mpc->x_data);

    mpc->u_data = (float *)user_malloc(size_of_float * u_size);
    memset(mpc->u_data, 0, size_of_float * u_size);
    Matrix_Init(&mpc->u_k, u_size, 1, mpc->u_data);

    mpc->x_kminus_data = (float *)user_malloc(size_of_float * xdot_size);
    memset(mpc->x_kminus_data, 0, size_of_float * xdot_size);
    Matrix_Init(&mpc->x_kminus, xdot_size, 1, mpc->x_kminus_data);

    mpc->temp_matrix_data = (float *)user_malloc(size_of_float * xdot_size);
    memset(mpc->temp_matrix_data, 0, size_of_float * xdot_size);
    Matrix_Init(&mpc->temp_matrix, xdot_size, 1, mpc->temp_matrix_data);

    mpc->u_kminus_data = (float *)user_malloc(size_of_float * u_size);
    memset(mpc->u_kminus_data, 0, size_of_float * u_size);
    Matrix_Init(&mpc->u_kminus, u_size, 1, mpc->u_kminus_data);

    mpc->ss_A_data = (float *)user_malloc(size_of_float * xdot_size * xdot_size);
    memset(mpc->ss_A_data, 0, size_of_float * xdot_size * xdot_size);
    Matrix_Init(&mpc->state_space_A, xdot_size, xdot_size, mpc->ss_A_data);

    mpc->ss_B_data = (float *)user_malloc(size_of_float * xdot_size * u_size);
    memset(mpc->ss_B_data, 0, size_of_float * xdot_size * u_size);
    Matrix_Init(&mpc->state_space_B, xdot_size, u_size, mpc->ss_B_data);

    mpc->K_data = (float *)user_malloc(size_of_float * u_size * xdot_size);
    memset(mpc->K_data, 0, size_of_float * u_size * xdot_size);
    Matrix_Init(&mpc->LQR_K, u_size, xdot_size, mpc->K_data);

}

void ModelPredictCalc(model_predict_t *mpc)
{
    memcpy(mpc->x_kminus_data, mpc->StateNow, size_of_float*mpc->x_dot_size);
		memcpy(mpc->x_state_data, mpc->StateNow, size_of_float*mpc->x_dot_size);
    memset(mpc->StateNow, 0, size_of_float*mpc->x_dot_size);
		memcpy(mpc->exp_data, mpc->expectNow, size_of_float*mpc->x_dot_size);
		memset(mpc->expectNow, 0, size_of_float*mpc->x_dot_size);

		for(int i = 0; i < 2; i++)
    {
				memcpy(mpc->x_state_data, mpc->x_kminus_data, size_of_float*mpc->x_dot_size);
				mpc->Mat_status = Matrix_Subtract(&mpc->x_kminus, &mpc->x_expect, &mpc->x_kminus);
        mpc->Mat_status = Matrix_Multiply(&mpc->LQR_K, &mpc->x_kminus, &mpc->u_kminus);
        mpc->Mat_status = Matrix_Multiply(&mpc->state_space_A, &mpc->x_state, &mpc->x_k);
        mpc->Mat_status = Matrix_Multiply(&mpc->state_space_B, &mpc->u_kminus, &mpc->temp_matrix);
        mpc->Mat_status = Matrix_Add(&mpc->x_k, &mpc->temp_matrix, &mpc->x_k); // xk = Axk-1 + Buk-1
        memcpy(mpc->x_kminus_data, mpc->x_data, size_of_float*mpc->x_dot_size);
    }
	
}

void ModelPredictReset(model_predict_t *mpc)
{
    memset(mpc->x_data, 0, size_of_float*mpc->x_dot_size);
    memset(mpc->x_kminus_data, 0, size_of_float*mpc->x_dot_size);
    memset(mpc->u_data, 0, size_of_float*mpc->u_size);
    memset(mpc->u_kminus_data, 0, size_of_float*mpc->u_size);
    memset(mpc->first_data, 0, size_of_float*mpc->u_size);
}