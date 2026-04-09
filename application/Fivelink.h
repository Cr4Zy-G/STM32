#ifndef FIVELINK_H
#define FIVELINK_H

#include "arm_math.h"
#include "struct_typedef.h"
#include "bsp_delay.h"
#include "user_lib.h"
#include "CAN_receive.h"


//关节电机间距
#define Joint_Distance 0.226f

typedef struct
{
    float l1, l2;//
    float xc, yc;//
    float vxc, vyc;
    float phi1, phi2, phi3, phi4, phi0;
    float phi0_dot;
    float length,length_dot,length_ddot;
    float phi1_bias, phi4_bias;
    float jacobian11, jacobian12, jacobian21, jacobian22;
    arm_matrix_instance_f32  jacobian, inv_jacobian;
    float *jacobian_data;
    float *inv_jacobian_data;
    float L_torque, R_torque;
    float x_force, y_force;
    float w1, w4, w2, w3;
    float T1, T4;
    float real_x_force, real_y_force;
    joint_motor_recv motor_rx[2];
    first_order_filter_type_t Lw1, Lw4;
		first_order_filter_type_t Ltheta_ddot;
		first_order_filter_type_t Llength_ddot;

} fivelink_t;

void Fivelink_VMC_Control(fivelink_t *Fivelink, fp32 x_Force, fp32 y_Force) ;
void FivelinkForwardKinematics(fivelink_t *Fivelink);
void FivelinkDataUpdate(fivelink_t *Fivelink_Left, fivelink_t *Fivelink_Right);
float Phi0DotCal(fivelink_t *Fivelink);
#endif

