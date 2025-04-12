#include "Fivelink.h"


//五连杆前向运动学计算
void FivelinkForwardKinematics(fivelink_t *Fivelink)
{
    fp32 sinphi, cosphi;
    fp32 A0, B0, C0;
    fp32 xb, yb, xd, yd;
    fp32 vxb, vyb, vxd, vyd;
    fp32 tmp;
    fp32 sinphi3, cosphi3, sinphi2, cosphi2, sinphi32;
		fp32 last_lengthdot;

    arm_sin_cos_f32(Fivelink->phi1 * RAD_TO_ANGLE, &sinphi, &cosphi); //degree phi1
    xb = -0.5f * Joint_Distance + Fivelink->l1 * cosphi;
    yb = Fivelink->l1 * sinphi;
    vxb = -Fivelink->l1 * sinphi * Fivelink->w1;
    vyb = Fivelink->l1 * cosphi * Fivelink->w1;

    arm_sin_cos_f32(Fivelink->phi4 * RAD_TO_ANGLE, &sinphi, &cosphi); //degree phi4
    xd = 0.5f * Joint_Distance + Fivelink-> l1 * cosphi;
    yd = Fivelink->l1 * sinphi;
    vxd = -Fivelink->l1 * sinphi * Fivelink->w4;
    vyd = Fivelink->l1 * cosphi * Fivelink->w4;

    A0 = 2.0f * Fivelink->l2 * (xd - xb);
    B0 = 2.0f * Fivelink->l2 * (yd - yb);
    C0 = (xd - xb) * (xd - xb) + (yd - yb) * (yd - yb);
    arm_sqrt_f32(A0 * A0 + B0 * B0 - C0 * C0, &tmp);
    arm_atan2_f32(B0 + tmp, A0 + C0, &Fivelink->phi2);
    Fivelink->phi2 = 2 * Fivelink->phi2;

    arm_sin_cos_f32(Fivelink->phi2 * RAD_TO_ANGLE, &sinphi, &cosphi); //degree phi2
    Fivelink->xc = xb + Fivelink->l2 * cosphi;
    Fivelink->yc = yb + Fivelink->l2 * sinphi;

    arm_atan2_f32(Fivelink->yc, Fivelink->xc, &Fivelink->phi0);
    arm_sqrt_f32(pow(Fivelink->xc, 2) + pow(Fivelink->yc, 2), &Fivelink->length);
    arm_atan2_f32((Fivelink->yc - yd), (Fivelink->xc - xd), &Fivelink->phi3);

    arm_sin_cos_f32(Fivelink->phi3 * RAD_TO_ANGLE, &sinphi3, &cosphi3); //degree phi3
    arm_sin_cos_f32(Fivelink->phi2 * RAD_TO_ANGLE, &sinphi2, &cosphi2); //degree phi2
    sinphi32 = arm_sin_f32(Fivelink->phi3 - Fivelink->phi2);
    Fivelink->w2 = ((vxd - vxb) * cosphi3 + (vyd - vyb) * sinphi3) / (Fivelink->l2 * sinphi32);
    Fivelink->w3 = ((vxd - vxb) * cosphi2 + (vyd - vyb) * sinphi2) / (Fivelink->l2 * sinphi32);

    Fivelink->vxc = vxb - Fivelink->w2 * Fivelink->l2 * sinphi ;
    Fivelink->vyc = vyb + Fivelink->w2 * Fivelink->l2 * cosphi;

    arm_sqrt_f32(pow(Fivelink->vxc, 2) + pow(Fivelink->vyc, 2), &tmp);
    Fivelink->phi0_dot = tmp / Fivelink->length;
    if(Fivelink->vxc > 0)  Fivelink->phi0_dot = -Fivelink->phi0_dot;
	
		Fivelink->length_dot = (Fivelink->xc * Fivelink->vxc + Fivelink->yc * Fivelink->vyc) / Fivelink->length;
		Fivelink->length_ddot  = (Fivelink->length_dot-last_lengthdot)/0.001f;
		first_order_filter_cali(&Fivelink->Llength_ddot,Fivelink->length_ddot);
		last_lengthdot=Fivelink->length_dot;
}


void Fivelink_VMC_Control(fivelink_t *Fivelink, fp32 x_Force, fp32 y_Force)//VMC数据坐标变换 解算出车体坐标系下期望足端力Fx Fy
{
    fp32 sinphi3, cosphi3;
    fp32 sinphi2, cosphi2;
    fp32 sinphi23, sinphi12, sinphi34;

    arm_sin_cos_f32(Fivelink->phi3 * RAD_TO_ANGLE, &sinphi3, &cosphi3); //degree phi1
    arm_sin_cos_f32(Fivelink->phi2 * RAD_TO_ANGLE, &sinphi2, &cosphi2); //degree phi2
    sinphi23 = arm_sin_f32(Fivelink->phi2 - Fivelink->phi3);
    sinphi12 = arm_sin_f32(Fivelink->phi1 - Fivelink->phi2);
    sinphi34 = arm_sin_f32(Fivelink->phi3 - Fivelink->phi4);

    Fivelink->jacobian_data[0] = Fivelink->l1 * sinphi12 * sinphi3 / sinphi23 ;
    Fivelink->jacobian_data[1] = Fivelink->l1 *  sinphi34 * sinphi2 / sinphi23 ;
    Fivelink->jacobian_data[2] = -Fivelink->l1 * sinphi12 * cosphi3 / sinphi23 ;
    Fivelink->jacobian_data[3] = -Fivelink->l1 * sinphi34 * cosphi2 / sinphi23 ;

    Fivelink->L_torque = Fivelink->jacobian_data[0] * x_Force + Fivelink->jacobian_data[2] * y_Force;
    Fivelink->R_torque = Fivelink->jacobian_data[1] * x_Force + Fivelink->jacobian_data[3] * y_Force;

    arm_mat_inverse_f32(&Fivelink->jacobian, &Fivelink->inv_jacobian);

    Fivelink->real_x_force = Fivelink->inv_jacobian_data[0] * Fivelink->T1 + Fivelink->inv_jacobian_data[2] * Fivelink->T4;
    Fivelink->real_y_force = Fivelink->inv_jacobian_data[1] * Fivelink->T1 + Fivelink->inv_jacobian_data[3] * Fivelink->T4;

}



void FivelinkDataUpdate(fivelink_t *Fivelink_Left, fivelink_t *Fivelink_Right) //五连杆关节电机数据更新
{

    Fivelink_Left->phi1 = Fivelink_Left->motor_rx[0].Pos + Fivelink_Left->phi1_bias;
    Fivelink_Left->phi4 = Fivelink_Left->motor_rx[1].Pos + Fivelink_Left->phi4_bias;

//    Fivelink_Left->w1 = -Fivelink_Left->motor_rx[0].LW;
//    Fivelink_Left->w4 = -Fivelink_Left->motor_rx[1].LW;

    first_order_filter_cali(&Fivelink_Left->Lw1, Fivelink_Left->motor_rx[0].W);
    first_order_filter_cali(&Fivelink_Left->Lw4, Fivelink_Left->motor_rx[1].W);
    Fivelink_Left->w1 = Fivelink_Left->Lw1.out;
    Fivelink_Left->w4 = Fivelink_Left->Lw4.out;

    Fivelink_Left->T1 = Fivelink_Left->motor_rx[0].T;
    Fivelink_Left->T4 = Fivelink_Left->motor_rx[1].T;
	
    Fivelink_Right->phi1 = Fivelink_Right->motor_rx[1].Pos + Fivelink_Right->phi1_bias;
    Fivelink_Right->phi4 = Fivelink_Right->motor_rx[0].Pos + Fivelink_Right->phi4_bias;

//    Fivelink_Right->w1 = -Fivelink_Right->motor_rx[0].LW;
//    Fivelink_Right->w4 = -Fivelink_Right->motor_rx[1].LW;

    first_order_filter_cali(&Fivelink_Right->Lw1, Fivelink_Right->motor_rx[1].W);
    first_order_filter_cali(&Fivelink_Right->Lw4, Fivelink_Right->motor_rx[0].W);
    Fivelink_Right->w1 = Fivelink_Right->Lw1.out;
    Fivelink_Right->w4 = Fivelink_Right->Lw4.out;

    Fivelink_Right->T1 = Fivelink_Right->motor_rx[1].T;
    Fivelink_Right->T4 = Fivelink_Right->motor_rx[0].T;
}


float Phi0DotCal(fivelink_t *Fivelink)
{
    float t1, t2, t3, t4, t5, t6, t7, t8, t9, t10, t11, t12;
    float sq1, sq2;
    float phi1_dot, phi4_dot;
    float phi0_dot;
    float sinphi1, cosphi1;
    float sinphi4, cosphi4;
    float atant89;

    phi1_dot = Fivelink->w1;
    phi4_dot = Fivelink->w4;

    arm_sin_cos_f32(Fivelink->phi1 * RAD_TO_ANGLE, &sinphi1, &cosphi1); //degree phi1
    arm_sin_cos_f32(Fivelink->phi4 * RAD_TO_ANGLE, &sinphi4, &cosphi4); //degree phi2

    t12 = Fivelink->l1 * sinphi1 - Fivelink->l1 * sinphi4;
    t11 = 0.108f	- Fivelink->l1 * cosphi1 + Fivelink->l1 * cosphi4;
    t10 = 4 * Fivelink->l2 * Fivelink->l2 * t12 * t12 - ((t12 * t12 + t11 * t11) * (t12 * t12 + t11 * t11)) + 4 * Fivelink->l2 * Fivelink->l2 * t11 * t11;
    arm_sqrt_f32(t10, &t10);
    t9 = t12 * t12 + t11 * t11 + 2 * Fivelink->l2 * t11;
    t8 = 2 * Fivelink->l2 * t12 - t10;
    arm_atan2_f32(t8, t9, &atant89);
    t7 = Fivelink->l1 * sinphi1 * phi1_dot - Fivelink->l1 * sinphi4 * phi4_dot;
    t6 = Fivelink->l1 * cosphi1 * phi1_dot - Fivelink->l1 * cosphi4 * phi4_dot;
    t5 = Fivelink->l2 * arm_sin_f32(2 * atant89) - Fivelink->l1 * sinphi1;
    t4 = Fivelink->l2 * arm_cos_f32(2 * atant89) - 0.108f / 2 + Fivelink->l1 * cosphi1;
    t3 = ((((-(t12 * t12 + t11 * t11) * (2 * t12 * t6 + 2 * t7 * t11) * 2 + Fivelink->l2 * Fivelink->l2 * t7 * t11 * 8 + Fivelink->l2 * Fivelink->l2 * t12 * t6 * 8) / (2 * t10)) - (Fivelink->l2 * t6 * 2)) / t9) + (t8 * (t12 * t6 * 2 + t7 * t11 * 2 + Fivelink->l2 * t7 * 2) / (t9 * t9));
    t2 = t4 * t4 + t5 * t5;
    t1 = Fivelink->l1 * sinphi1 * phi1_dot - (Fivelink->l2 * arm_sin_f32(2 * atant89) * t3 * 2) / (((t8 * t8) / (t9 * t9)) + 1);
    sq1 = t2;
    arm_sqrt_f32(sq1, &sq1);
    sq2 = (1 - ((t4 * t4) / t2));
    arm_sqrt_f32(sq2, &sq2);
    phi0_dot = -((t1 / sq1) - (t4 * ((Fivelink->l1 * cosphi1 * phi1_dot + (Fivelink->l2 * arm_cos_f32(2 * atant89) * 2 * t3) / ((t8 * t8 / (t9 * t9)) + 1)) * (2 * t5 + t1 * t4 * 2)) / (2 * sq1 * sq1 * sq1))) / sq2;
    return phi0_dot;
}

