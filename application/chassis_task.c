/**
  ****************************(C) COPYRIGHT 2077 CKYF****************************
  * @file       chassis.c/h
  * @brief      chassis control task,
  *
  * @note
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Oct-19-2022     RM              1. done
  *  V1.1.0     Feb-18-2023     RM              1. add inertia odom
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2077 CKYF****************************
  */
#include "chassis_task.h"
#include "cmsis_os.h"
#include "arm_math.h"
#include "INS_task.h"
#include "tim.h"
#include "math.h"
#include "can.h"
#include "stdlib.h"
#include <string.h>
#include "bsp_ina226.h"
#include "Referee.h"
#include "SelfCheck_Task.h"
#include "dm_motor.h"

#define Get_BYTE0(dwTemp)	(*(char *)(&dwTemp))    
#define Get_BYTE1(dwTemp)	(*((char *)(&dwTemp) + 1))   
#define Get_BYTE2(dwTemp)	(*((char *)(&dwTemp) + 2))   
#define Get_BYTE3(dwTemp)	(*((char *)(&dwTemp) + 3))   


#define yaw_deadband_limit(input, output, dealine)			\
	{														\
		if ((input) > (dealine) || (input) < -(dealine))	\
		{													\
			(output) = (input);								\
		}													\
		else												\
		{													\
			(output) = 0;									\
		}													\
	}


fp32 K11,K12,K13,K14,K15,K16,K17,K18,K19,K110; // LQR state feedback matrix
fp32 K21,K22,K23,K24,K25,K26,K27,K28,K29,K210;
fp32 K31,K32,K33,K34,K35,K36,K37,K38,K39,K310;
fp32 K41,K42,K43,K44,K45,K46,K47,K48,K49,K410;
chassis_move_t 		chassis_move;

//Velocity feedback control
speed_feedback_PID_t L_y_pos_speed_pid; //leg length controller
speed_feedback_PID_t R_y_pos_speed_pid;
speed_feedback_PID_t Roll_speed_pid;
speed_feedback_PID_t yaw_speed_pid;
pid_type_def Creep_speed_pid;
speed_feedback_PID_t Creep_yaw_pid;
		
pid_type_def predict_pid;


const static fp32 Creep_pid_para[3] = {CREEP_PID_KP, CREEP_PID_KI, CREEP_PID_KD};
const static fp32 yaw_speed_pid_para[3] = {YAW_SPEED_PID_KP, YAW_SPEED_PID_KI, YAW_SPEED_PID_KD};
const static fp32 Predict_pid_para[3] = {PREDICT_PID_KP, PREDICT_PID_KI,PREDICT_PID_KD};

extern uint8_t Data_Enable[8];

fp32 L_wheel_thetal_torque=0, L_joint_thetal_torque=0;
fp32 R_wheel_thetal_torque=0, R_joint_thetal_torque=0;
fp32 L_wheel_psi_torque=0, L_joint_psi_torque=0, R_wheel_psi_torque=0, R_joint_psi_torque=0;
fp32 L_wheel_x_torque = 0,R_wheel_x_torque = 0,L_wheel_yaw_torque = 0,R_wheel_yaw_torque = 0;//轮无关平衡力矩

fp32 L_joint_yaw_torque = 0,  R_joint_yaw_torque = 0;

uint8_t stop_flag, safe_flag, buffer_flag;
uint8_t up_flag;
int8_t brake_flag = 0;
uint8_t success = 0;
uint16_t safe_cnt,wait_cnt,wait_time;
uint8_t second_jump = 0;
uint16_t second_jump_cnt = 0;
uint8_t cap_flag = 0;	//根据超电容量控制加速度，0阶跃1斜坡
uint16_t yaw_limit_cnt = 0;//yaw轴从移动旋转到原地旋转切换延时

fp32 vx_set_channel, last_vx_channel;  //remote_control
fp32 x_pos = 0.0f, v_set = 0.0f; 			
fp32 y_pos = 0.25f; 									//腿长期望值
fp32 yaw_pos = 0.0f, yaw_dot_pos = 0.0f;
fp32 L_thetal_pos = 0.0f, R_thetal_pos = 0.0f,psi_pos = 0.0f;
fp32 L_ypos = 20.0f, R_ypos = 20.0f;
fp32 vset = 0;					//底盘速度期望值
fp32 give_ele[4] = {0};
fp32 x_dot_last;



//娱乐参数
//fp32 dance_cnt = 0.0f;
//fp32 dance_length_cnt = 0.0f;
//fp32 dance_pos = 0.0f;

uint8_t save_flag = 0;		//自救标志位
uint16_t save_cnt = 0;		//自救收腿时间
int trans_joint_cnt = 0;	//转变到轮腿模式过渡计数值
uint16_t rotate_cnt = 0;	//小陀螺伸缩腿计时
fp32 rotate_offset = 0.0f;//补偿腿长，为区分上下幅度

uint16_t send_cnt = 0;	//can发送延时
uint8_t send_flag = 0;	//发送数据标志，0发轮毂，1发关节12，2发关节34
uint8_t shrink_flag = 0;	//joint_stop模式下先缓冲后收腿切换标志位,0缓冲1收腿

uint8_t ClearFlag = 2;


//功率
fp32 Ppre,Perr,get_power,Pmax,Ppre0,Ppre1;
fp32 ct = 0.000001996f;
fp32 c10 = 0.0f,c20 = 0.0f;
fp32 c11 = 0.0f,c21 = 0.0f;
fp32 I0,I1,w0,w1,T0,T1;
fp32 a0,a1,b0,b1,c0,c1,Icmd0,Icmd1;




fp32 run_ele[2] = {0.0f,0.0f};



/**
  * @brief          Chassis control task
  * @param[out]     chassis move data
  * @retval         none
  */
void chassis_task(void const *pvParameters)
{
    //wait a time
    vTaskDelay(CHASSIS_TASK_INIT_TIME);
    //chassis init
    ChassisInit(&chassis_move);
    FivelinkInit(&chassis_move, L1, L2);
		INA226_init();
    while (1)
    {
			if(send_cnt < 1)
				send_cnt ++;
			if(lost_count[CAN_MCU_UP] >= 10)
			{
				chassis_ctrl_data.vx_set = chassis_ctrl_data.vy_set = chassis_ctrl_data.wz_set = 0;
				chassis_ctrl_data.mode = 0;
				chassis_ctrl_data.jump_mode = 0;
			}
        ChassisModeSet(&chassis_move); // 
        ChassisCtrlSet(&chassis_move, &chassis_ctrl_data); //set the expection of state
        FivelinkDataUpdate(&chassis_move.Left_leg, &chassis_move.Right_leg);  //Fivelink data update
        FivelinkForwardKinematics(&chassis_move.Left_leg); //fivelink calc
        FivelinkForwardKinematics(&chassis_move.Right_leg);
        ChassisFeedbackUpdate(&chassis_move); 
        LQRParaSet(&chassis_move); // set LQR mode 
        JumpSetMode(&chassis_move);
				ChassisSafeDetect(&chassis_move);
        if (chassis_move.chassis_mode == CHASSIS_SAFE) //safe
        {
            x_pos = 0;
            yaw_pos = 0;
            yaw_dot_pos = 0;
            chassis_move.Tbl = 0;
            chassis_move.Tbr = 0;
						safe_cnt = 0;
            KalmanFilterReset(&chassis_move.chassis_KF);
            speed_feedback_PID_clear(&L_y_pos_speed_pid);
            speed_feedback_PID_clear(&R_y_pos_speed_pid);
            chassis_move.lqr_mode = LQR_NORMAL;
					if(chassis_move.chassis_safe != SAFE_WAIT)
						chassis_move.chassis_safe = SAFE_NULL;
//        ClearFlag = 0;

            Fivelink_VMC_Control(&chassis_move.Left_leg, 0, 0);
            Fivelink_VMC_Control(&chassis_move.Right_leg, 0, 0);        //The expected foot force Fx Fy in vehicle body coordinate system is calculated by VMC data coordinate transformation
						if(up_flag && fabs(chassis_move.psi) < 0.30f && chassis_move.length < 0.20f)
						{
							chassis_move.chassis_mode = CHASSIS_JOINT_POWER;
							up_flag = 0;
						}

//            PID_calc(&Creep_speed_pid, v_set * 0.5f, chassis_move.xb_dot);
//						Speed_Feedback_PID_Calc(&Creep_yaw_pid, chassis_ctrl_data.dire_err*ANGLE_TO_RAD, 0, chassis_move.yaw_dot);
//            chassis_move.Twl = -Creep_speed_pid.out - Creep_yaw_pid.out;
//            chassis_move.Twr = -Creep_speed_pid.out + Creep_yaw_pid.out;
						chassis_move.Twl = 0.0f;
						chassis_move.Twr = 0.0f;
						
            //if(v_set == 0 && fabs(chassis_move.xb_dot) < 0.05f) {chassis_move.Twl = 0;chassis_move.Twr = 0;}
						
				    //翻倒自救
//						if(chassis_ctrl_data.get_save == 1 && fabs(chassis_move.psi) > 1.30f)
//						{
//							save_flag = 1;
//						}
//						else
//						{
//							save_flag = 0;
//						}
        }
        else if (chassis_move.chassis_mode == CHASSIS_ZERO_FORCE)     //Complete motor torque free output
        {
            x_pos = 0;
            yaw_pos = chassis_move.yaw;
            chassis_move.Twl = 0;
            chassis_move.Twr = 0;
            chassis_move.Tbl = 0;
            chassis_move.Tbr = 0;
						safe_cnt = 0;
						chassis_move.chassis_safe = SAFE_NULL;
            KalmanFilterReset(&chassis_move.chassis_KF);
            speed_feedback_PID_clear(&L_y_pos_speed_pid);
            speed_feedback_PID_clear(&R_y_pos_speed_pid);
            chassis_move.lqr_mode = LQR_NORMAL;

            chassis_move.Twl = 0;chassis_move.Twr = 0;
						if(chassis_ctrl_data.get_save != 0 && fabs(chassis_move.psi) > 1.30f)
						{
							save_flag = 1;
						}
						else
						{
							save_flag = 0;
						}
        }
        else if (chassis_move.chassis_mode == CHASSIS_WHEEL_POWER)     //Only the wheel motor is powerful
        {
            chassis_move.lqr_mode = LQR_NORMAL;
					
					if(chassis_ctrl_data.lqr_switch == 0)
						v_set *= 0.5f;
					
						PID_calc(&Creep_speed_pid, chassis_move.xb_dot, v_set);
						if(chassis_ctrl_data.follow_gimbal == 0)	//非跟头模式清除pid
							Speed_Feedback_PID_Calc(&Creep_yaw_pid, chassis_ctrl_data.dire_err*ANGLE_TO_RAD, 0, chassis_move.yaw_dot);
						else
						{
							speed_feedback_PID_clear(&Creep_yaw_pid);
							speed_feedback_PID_init(&Creep_yaw_pid, CREEP_YAW_PID_MAX_OUT, CREEP_YAW_PID_MAX_IOUT, CREEP_YAW_PID_KP, CREEP_YAW_PID_KI, -CREEP_YAW_PID_KD);
						}
						if( fabs(chassis_ctrl_data.dire_err) < 1.0f)
							Creep_yaw_pid.out = 0;
            chassis_move.Twl = -Creep_speed_pid.out - Creep_yaw_pid.out;
            chassis_move.Twr = -Creep_speed_pid.out + Creep_yaw_pid.out;
//            LQRCalc(&chassis_move, &chassis_ctrl_data);
            Fivelink_VMC_Control(&chassis_move.Left_leg, 0, 0);
            Fivelink_VMC_Control(&chassis_move.Right_leg, 0, 0);                                    //The expected foot force Fx Fy in vehicle body coordinate system is calculated by VMC data coordinate transformation
        }
        else if (chassis_move.chassis_mode == CHASSIS_JOINT_POWER)     //The whole car motor is powerful
        {
            ChassisSupportiveCal(&chassis_move);                                                                                        //Support force calculate
            if(chassis_move.jump_mode == JUMP_STOP)
						{
							GroundAngleCal(&chassis_move);  						
						}	
						else
						{
							chassis_move.L_length_offset = 0;
							chassis_move.R_length_offset = 0;
						}
						//Calculate the ground roll Angle
            JumpModeCtrl(&chassis_move);
						
						
            Speed_Feedback_PID_Calc(&L_y_pos_speed_pid, chassis_move.Left_leg.length, (y_pos + chassis_move.L_length_offset), chassis_move.Left_leg.length_dot);
            Speed_Feedback_PID_Calc(&R_y_pos_speed_pid, chassis_move.Right_leg.length, (y_pos + chassis_move.R_length_offset), chassis_move.Right_leg.length_dot);
						//小陀螺伸缩腿
						if(chassis_ctrl_data.rotate_length_flag == 1)
						{
							if(arm_sin_f32(rotate_cnt/100.0f) > 0)
								rotate_offset = 0.4f * arm_sin_f32(rotate_cnt/100.0f);
							else
								rotate_offset = 0.1f * arm_sin_f32(rotate_cnt/100.0f);
							Speed_Feedback_PID_Calc(&L_y_pos_speed_pid, chassis_move.Left_leg.length, (y_pos + chassis_move.L_length_offset + rotate_offset), chassis_move.Left_leg.length_dot);
							Speed_Feedback_PID_Calc(&R_y_pos_speed_pid, chassis_move.Right_leg.length, (y_pos + chassis_move.R_length_offset + rotate_offset), chassis_move.Right_leg.length_dot);
						}
				
//						if(chassis_ctrl_data.dance_flag == 1)
//						{
//							dance_length_cnt++;
//							if(dance_length_cnt >= 628)
//							{
//								if(dance_pos == 0.0f)
//								{
//									dance_pos = 0.05f;
//								}
//								else if(dance_pos == 0.05f)
//								{
//									dance_pos = 0.0f;
//								}
//								dance_length_cnt = 0;
//							}
//							
//							L_ypos = y_pos + 0.1f * arm_sin_f32(dance_cnt/100.0f) + dance_pos;
//							R_ypos = y_pos - 0.1f * arm_sin_f32(dance_cnt/100.0f) + dance_pos;
//							dance_cnt ++;
//							if(dance_cnt == 6280000){dance_cnt = 0;}
//							
//							Speed_Feedback_PID_Calc(&L_y_pos_speed_pid, chassis_move.Left_leg.length, (L_ypos + chassis_move.L_length_offset), chassis_move.Left_leg.length_dot);
////							 Speed_Feedback_PID_Calc(&L_y_pos_speed_pid, chassis_move.Left_leg.length, (y_pos + chassis_move.L_length_offset), chassis_move.Left_leg.length_dot);
//							Speed_Feedback_PID_Calc(&R_y_pos_speed_pid, chassis_move.Right_leg.length, (R_ypos + chassis_move.R_length_offset), chassis_move.Right_leg.length_dot);
//						}
//						else
//						{
//							dance_cnt = 0;
//							dance_length_cnt = 0;
//						}
						
						if(chassis_ctrl_data.tan_flag != 0)	//探头
						{
							if(chassis_ctrl_data.tan_flag == 1)	//左
							{
								L_ypos = y_pos - TAN_OFFSET;
								R_ypos = y_pos + TAN_OFFSET;
							}
							if(chassis_ctrl_data.tan_flag == 2)	//右
							{
								L_ypos = y_pos + TAN_OFFSET;
								R_ypos = y_pos - TAN_OFFSET;
							}
							Speed_Feedback_PID_Calc(&L_y_pos_speed_pid, chassis_move.Left_leg.length, (L_ypos + chassis_move.L_length_offset), chassis_move.Left_leg.length_dot);
							Speed_Feedback_PID_Calc(&R_y_pos_speed_pid, chassis_move.Right_leg.length, (R_ypos + chassis_move.R_length_offset), chassis_move.Right_leg.length_dot);
						}
						
            if (chassis_move.jump_mode == JUMP_SHRINK || chassis_move.jump_mode == JUMP_SHRINK_2)
            {
                L_y_pos_speed_pid.out -= Gravity_offset;
                R_y_pos_speed_pid.out -= Gravity_offset;
            }
						
            LQRCalc(&chassis_move, &chassis_ctrl_data);


            VMCDataCalc(&chassis_move, L_y_pos_speed_pid.out, R_y_pos_speed_pid.out);                                                                                                   //Foot force Fx Fy was obtained by VMC calculation

            Fivelink_VMC_Control(&chassis_move.Left_leg, chassis_move.LFx, chassis_move.LFy);
            Fivelink_VMC_Control(&chassis_move.Right_leg, chassis_move.RFx, chassis_move.RFy);
                                                                                                           //YAW pid calculate
        }
				else if (chassis_move.chassis_mode == CHASSIS_JOINT_STOP)   //The joint motor has no power to lock the leg
        {
//            Fivelink_VMC_Control(&chassis_move.Left_leg, 0, 0);
//            Fivelink_VMC_Control(&chassis_move.Right_leg, 0, 0);                                                                              //The expected foot force Fx Fy in vehicle body coordinate system is calculated by VMC data coordinate transformation
						if(chassis_ctrl_data.lqr_switch == 0)
							v_set *= 0.5f;
						
						PID_calc(&Creep_speed_pid, chassis_move.xb_dot, v_set);
						if(chassis_ctrl_data.follow_gimbal == 0)	//非跟头模式清除pid
							Speed_Feedback_PID_Calc(&Creep_yaw_pid, chassis_ctrl_data.dire_err*ANGLE_TO_RAD, 0, chassis_move.yaw_dot);
						else
						{
							speed_feedback_PID_clear(&Creep_yaw_pid);
							speed_feedback_PID_init(&Creep_yaw_pid, CREEP_YAW_PID_MAX_OUT, CREEP_YAW_PID_MAX_IOUT, CREEP_YAW_PID_KP, CREEP_YAW_PID_KI, -CREEP_YAW_PID_KD);
						}
						
            chassis_move.Twl = -Creep_speed_pid.out - Creep_yaw_pid.out;
            chassis_move.Twr = -Creep_speed_pid.out + Creep_yaw_pid.out;
//            LQRCalc(&chassis_move, &chassis_ctrl_data);
        }
				else if(chassis_move.chassis_mode == CHASSIS_SAVE)		//翻倒自救（测试代码，为保障安全加了很多不必要部分）
				{
					chassis_move.lqr_mode = LQR_LIFTOFF;
					y_pos = 0.45f;
					//可拟合一条合适曲线控腿长和角度关系
					if(fabs(chassis_move.psi) >= 1.2f && save_cnt < 500)
					{
						save_cnt++;
						y_pos = 0;
					}
					else if( fabs(chassis_move.psi) < 1.2f)
					{
						y_pos = 0.15f;
					}
					else if( fabs(chassis_move.psi) < 1.1f)
					{
						y_pos = 0;
					}
					else if( fabs(chassis_move.psi) < 0.45f)
					{
						save_flag = 0;
					}
					ChassisSupportiveCal(&chassis_move); 
					Speed_Feedback_PID_Calc(&L_y_pos_speed_pid, chassis_move.Left_leg.length,y_pos , chassis_move.Left_leg.length_dot);//(y_pos + chassis_move.L_length_offset)
          Speed_Feedback_PID_Calc(&R_y_pos_speed_pid, chassis_move.Right_leg.length,y_pos , chassis_move.Right_leg.length_dot);//(y_pos + chassis_move.R_length_offset)

					if(fabs(chassis_move.psi) < 1.1f)
					{
					  L_y_pos_speed_pid.out -= Gravity_offset;
            R_y_pos_speed_pid.out -= Gravity_offset;
					}
					
					LQRCalc(&chassis_move, &chassis_ctrl_data);
					
          VMCDataCalc(&chassis_move, L_y_pos_speed_pid.out, R_y_pos_speed_pid.out);                                                                                                   //Foot force Fx Fy was obtained by VMC calculation

					if(save_cnt < 500 && fabs(chassis_move.psi) > 1.1f)
					{
						chassis_move.LFy -= 100.0f;
						chassis_move.RFy -= 100.0f;
					}
					else if(fabs(chassis_move.psi) > 1.1f)
					{
					  chassis_move.LFy += 80.0f;
						chassis_move.RFy += 80.0f;
					}
					else if(fabs(chassis_move.psi) < 1.1f)
					{
						chassis_move.LFy -= 100.0f;
						chassis_move.RFy -= 100.0f;
					}
					
          Fivelink_VMC_Control(&chassis_move.Left_leg, chassis_move.LFx, chassis_move.LFy);
          Fivelink_VMC_Control(&chassis_move.Right_leg, chassis_move.RFx, chassis_move.RFy);
					chassis_move.Twl = 0;chassis_move.Twr = 0;
					
					
					if(chassis_ctrl_data.get_save == 0)	//预防不测
					{
						save_flag = 0;
						chassis_move.Twl = 0;chassis_move.Twr = 0;
						chassis_move.Tbl = 0;
            chassis_move.Tbr = 0;
						Fivelink_VMC_Control(&chassis_move.Left_leg, 0, 0);
            Fivelink_VMC_Control(&chassis_move.Right_leg, 0, 0); 
					}
				}

        ChassisMotoSend(&chassis_move);
        vTaskDelay(1);  //Chassis control frequency is 1kHz
    }
}

/**
  * @brief        chassis state machine switch
* @param[in]         chassis_move_t:"chassis_move_mode".Chassis control struct
  * @retval         void
  */
static void ChassisModeSet(chassis_move_t *chassis_move_mode)
{
    static int8_t last_gimpower_output_state;

    if (chassis_ctrl_data.mode == 0 && save_flag == 0)
    {
			chassis_move_mode->chassis_mode = CHASSIS_ZERO_FORCE;
    }
		else if (chassis_ctrl_data.mode == 0 && save_flag == 1)
    {
			chassis_move_mode->chassis_mode = CHASSIS_SAVE;
    }
    else if (chassis_ctrl_data.mode == 1  && chassis_move_mode->chassis_mode != CHASSIS_SAFE && save_flag == 0)
    {
        chassis_move_mode->chassis_mode = CHASSIS_WHEEL_POWER;
    }
    else if (chassis_ctrl_data.mode == 2  && chassis_move_mode->chassis_mode != CHASSIS_SAFE && chassis_ctrl_data.StandFlag == 0 && save_flag == 0)
    {
        chassis_move_mode->chassis_mode = CHASSIS_JOINT_POWER;
    }
    else if (chassis_ctrl_data.mode == 3  && chassis_move_mode->chassis_mode != CHASSIS_SAFE && save_flag == 0)
    {
       chassis_move_mode->chassis_mode = CHASSIS_JOINT_STOP;
    }
    else if ((chassis_move_mode->chassis_mode == CHASSIS_SAFE || chassis_move_mode->chassis_mode == CHASSIS_ZERO_FORCE) && chassis_ctrl_data.StandFlag != 0)
    {
        chassis_move_mode->chassis_mode = CHASSIS_WHEEL_POWER;
    }
    else if (chassis_move_mode->chassis_mode == CHASSIS_WHEEL_POWER && chassis_ctrl_data.StandFlag != 0 && fabs(chassis_move_mode->psi * RAD_TO_ANGLE) <= 5.0f)
    {
        chassis_move_mode->chassis_mode = CHASSIS_JOINT_POWER;
    }

    last_gimpower_output_state = Robot_Status.robot_level;
}

/**
  * @brief         Chassis control setting and state machine switching
  * @param[out]     chassis move data
  * @retval         none
  */
void ChassisCtrlSet(chassis_move_t *chassis_move_ctrl, chassis_ctrl_t * chassis_ctrl_data)
{
		arm_sqrt_f32((chassis_ctrl_data->vx_set * chassis_ctrl_data->vx_set + chassis_ctrl_data->vy_set * chassis_ctrl_data->vy_set), &chassis_ctrl_data->v_set);
		if(chassis_ctrl_data->vy_set != 0 || chassis_ctrl_data->vx_set != 0) arm_atan2_f32(chassis_ctrl_data->vy_set, chassis_ctrl_data->vx_set, &chassis_ctrl_data->dire_set);
		else chassis_ctrl_data->dire_set = 0;
		chassis_ctrl_data->dire_set *= RAD_TO_ANGLE;
		Chassis_setmode(chassis_ctrl_data);
		if(chassis_ctrl_data->follow_gimbal == 0) Chassis_follow_gimbal(chassis_move_ctrl, chassis_ctrl_data);

    vx_set_channel = chassis_ctrl_data->v_set * chassis_move.MaxSpeed;
		v_set = vx_set_channel;

		if (v_set > vx_set_channel)   // slow down
		{
				chassis_move.chassis_cmd_slow_set_v.max_value = chassis_move.MaxSpeed;
				chassis_move.chassis_cmd_slow_set_v.min_value = -fabs(vx_set_channel);
				ramp_calc(&chassis_move.chassis_cmd_slow_set_v, -chassis_move.MaxDv);    //Ramp function slow start
		}
		else if (v_set < vx_set_channel)     //speed up
		{
				chassis_move.chassis_cmd_slow_set_v.max_value = fabs(vx_set_channel);
				chassis_move.chassis_cmd_slow_set_v.min_value = -chassis_move.MaxSpeed;
				ramp_calc(&chassis_move.chassis_cmd_slow_set_v, chassis_move.MaxDv);    //Ramp function slow start
		}
    

//    v_set = chassis_move.chassis_cmd_slow_set_v.out;

    if (v_set != 0)
    {
        x_pos = chassis_move_ctrl->chassis_KF.xhat.pData[0];	//有速度时，位移设定值为卡尔曼滤波计算出的位移，即关闭位移环
    }

    if (v_set == 0 && last_vx_channel != 0)		//上一时刻设定速度不为0，当前时刻设定速度为0，判定刹车
    {
        brake_flag = 1; //brake
    }

		if (brake_flag == 1 && chassis_move_ctrl->chassis_KF.xhat.pData[1] * x_dot_last <= 0.0f)
		{
				brake_flag = 0;
				x_pos = chassis_move_ctrl->chassis_KF.xhat.pData[0];
		}
				
			x_dot_last =  chassis_move_ctrl->chassis_KF.xhat.pData[1];
			last_vx_channel = v_set;
    }


    


/**
  * @brief           LQRParaSet
  * @param[out]     chassis move data
  * @retval         none
  */
void LQRParaSet(chassis_move_t *chassis_move_LQR)
{
    fp32 LQR_para[14];
    fp32 x3 = chassis_move_LQR->length * chassis_move_LQR->length * chassis_move_LQR->length;
    fp32 x2 = chassis_move_LQR->length * chassis_move_LQR->length;
    fp32 x = chassis_move_LQR->length;
//    LQR_para[0] =  271.11f * x3 - 272.77f * x2 + 116.46f * x + 17.952f;
//    LQR_para[1] = -10.296f * x3 + 8.3643f * x2 - 1.105f * x + 2.9519f;
//    LQR_para[2] =  6.3926f * x3 - 21.756f * x2 + 15.395f * x + 11.931f;
//    LQR_para[3] =  -94.052f * x3 + 72.286f * x2 - 16.537f * x + 16.024f;
//    LQR_para[4] = 118.91f * x3 - 211.22f * x2 + 147.3f * x - 48.203f;
//    LQR_para[5] = 63.267f * x3 - 68.021f * x2 + 30.349f * x - 7.8371f;
//    LQR_para[12] = -0.6741f * x3 + 1.4843f * x2 - 0.9391f * x - 0.6374f;

//    LQR_para[6] = -184.11f * x3 + 93.377f * x2 + 28.934f * x - 26.553f;
//    LQR_para[7] =  30.578f * x3 - 36.353f * x2 + 17.854f * x - 4.2325f;
//    LQR_para[8] =  -60.267f * x3 + 6.5329f * x2 + 34.088f * x - 17.182f;
//    LQR_para[9] =  79.719f * x3 - 118.04f * x2 + 71.521f * x - 20.469f;
//    LQR_para[10] =  -436.91f * x3 + 492.06f * x2 - 208.19f * x - 56.117f;
//    LQR_para[11] =  -87.296f * x3 + 90.999f * x2 - 35.685f * x - 2.1266f;
//    LQR_para[13] = 3.7333f * x3 - 0.7557f * x2 - 1.7378f * x + 0.9259f;


    if (chassis_move_LQR->lqr_mode == LQR_NORMAL)		//LQR参数正常模式，各部分均有力
    {
			if(chassis_move_LQR->chassis_mode == CHASSIS_WHEEL_POWER)
			{
				K11=  0.4204f,K12=  0.0800f,K13= -3.9141f,K14= -1.1843f,K15=-19.3580f,K16= -1.0984f,K17= 11.6242f,K18=  0.1344f,K19=  6.9824f,K110=  0.2762f;
				K21=  0.4204f,K22=  0.0800f,K23=  3.9141f,K24=  1.1843f,K25=-19.3580f,K26= -1.0984f,K27=  6.9824f,K28=  0.2762f,K29= 11.6242f,K210=  0.1344f;
				K31= 15.7169f,K32= 13.9124f,K33=-17.0407f,K34= -5.1054f,K35= 71.1218f,K36=  5.8101f,K37= 43.7246f,K38=  5.4313f,K39=  1.2821f,K310= -0.3881f;
				K41= 15.7169f,K42= 13.9124f,K43= 17.0407f,K44=  5.1054f,K45= 71.1218f,K46=  5.8101f,K47=  1.2821f,K48= -0.3881f,K49= 43.7246f,K410=  5.4313f;
			}
			else if(chassis_move_LQR->chassis_mode == CHASSIS_JOINT_POWER)
			{
				if(chassis_ctrl_data.lqr_switch == 1)	//爬坡挡位
				{
					K11=  7.1795f,K12=  7.5892f,K13= -2.7826f,K14= -2.3901f,K15=-40.5009f,K16= -3.5217f,K17=-25.2099f,K18= -2.2569f,K19=-15.9787f,K110= -0.3988f;
					K21=  7.1795f,K22=  7.5892f,K23=  2.7826f,K24=  2.3901f,K25=-40.5009f,K26= -3.5217f,K27=-15.9787f,K28= -0.3988f,K29=-25.2099f,K210= -2.2569f;
					K31= -5.7145f,K32= -5.9116f,K33=-12.7737f,K34=-11.4634f,K35=-76.6656f,K36= -7.8557f,K37= 13.2515f,K38=  2.2870f,K39=-15.8373f,K310= -0.5254f;
					K41= -5.7145f,K42= -5.9116f,K43= 12.7737f,K44= 11.4634f,K45=-76.6656f,K46= -7.8557f,K47=-15.8373f,K48= -0.5254f,K49= 13.2515f,K410=  2.2870f;
				}
				else	//正常挡位
				{
					K11=  6.0091f,K12=  7.2916f,K13= -2.7826f,K14= -2.3901f,K15=-40.1205f,K16= -3.5055f,K17=-24.9857f,K18= -2.2520f,K19=-15.7545f,K110= -0.3939f;
					K21=  6.0091f,K22=  7.2916f,K23=  2.7826f,K24=  2.3901f,K25=-40.1205f,K26= -3.5055f,K27=-15.7545f,K28= -0.3939f,K29=-24.9857f,K210= -2.2520f;
					K31= -4.7637f,K32= -5.6750f,K33=-12.7737f,K34=-11.4634f,K35=-76.9659f,K36= -7.8684f,K37= 13.0746f,K38=  2.2832f,K39=-16.0142f,K310= -0.5293f;
					K41= -4.7637f,K42= -5.6750f,K43= 12.7737f,K44= 11.4634f,K45=-76.9659f,K46= -7.8684f,K47=-16.0142f,K48= -0.5293f,K49= 13.0746f,K410=  2.2832f;
				}
			}
    }
    else if (chassis_move_LQR->lqr_mode == LQR_LIFTOFF)		//离地模式，仅保持腿摆角收敛
    {
			K11=  0.0f,K12= 0.0f,K13=  0.0f,K14=  0.0f,K15=  0.0f,K16=  0.0f,K17=  0.0f,    K18=  0.0f,   K19= 0.0f,    K110=  0.0f;
			K21=  0.0f,K22= 0.0f,K23=  0.0f,K24=  0.0f,K25=  0.0f,K26=  0.0f,K27=  0.0f,    K28=  0.0f,   K29= 0.0f,    K210=  0.0f;
			K31=  0.0f,K32= 0.0f,K33=  0.0f,K34=  0.0f,K35=  0.0f,K36=  0.0f,K37= 13.4018f,K38=  2.3154f,K39=-15.6870f,K310= -0.4971f;
			K41=  0.0f,K42= 0.0f,K43=  0.0f,K44=  0.0f,K45=  0.0f,K46=  0.0f,K47=-15.6870f,K48= -0.4971f,K49= 13.4018f,K410=  2.3154f;
    }
   else if(chassis_move_LQR->lqr_mode == LQR_theta_psi)		//保持车体姿态和腿摆角收敛
	 {
			K11=  0.0f,K12= 0.0f,K13= 0.0f,K14= 0.0f,K15=      0.0f,K16=     0.0f,K17=      0.0f,K18=     0.0f,K19=      0.0f,K110=     0.0f;
			K21=  0.0f,K22= 0.0f,K23= 0.0f,K24= 0.0f,K25=      0.0f,K26=     0.0f,K27=      0.0f,K28=     0.0f,K29=      0.0f,K210=     0.0f;
			K31=  0.0f,K32= 0.0f,K33= 0.0f,K34= 0.0f,K35=-66.2418f,K36= -7.2518f,K37= 13.4018f,K38=  2.3154f,K39=-15.6870f,K310= -0.4971f;
			K41=  0.0f,K42= 0.0f,K43= 0.0f,K44= 0.0f,K45=-66.2418f,K46= -7.2518f,K47=-15.6870f,K48= -0.4971f,K49= 13.4018f,K410=  2.3154f;
	 }
	 else if(chassis_move_LQR->chassis_mode == LQR_LEFT_LIFTOFF)
 	 {
			K11=  0.0f,K12= 0.0f,K13=  0.0f,K14=  0.0f,K15=  0.0f,K16=  0.0f,K17=  0.0f,    K18=  0.0f,   K19= 0.0f,    K110=  0.0f;
			K21=  0.0f,K22= 0.0f,K23=  0.0f,K24=  0.0f,K25=  0.0f,K26=  0.0f,K27=  0.0f,    K28=  0.0f,   K29= 0.0f,    K210=  0.0f;
			K31=  0.0f,K32= 0.0f,K33=  0.0f,K34=  0.0f,K35=  0.0f,K36=  0.0f,K37=  0.0f,		K38=  0.0f,		K39= 0.0f,		K310=  0.0f;
			K41=  0.0f,K42= 0.0f,K43=  0.0f,K44=  0.0f,K45=  0.0f,K46=  0.0f,K47=-15.6870f,	K48= -0.4971f,K49= 13.4018f,K410=  2.3154f;
	 }
	 else if(chassis_move_LQR->chassis_mode == LQR_RIGHT_LIFTOFF)
	 {
			K11=  0.0f,K12= 0.0f,K13=  0.0f,K14=  0.0f,K15=  0.0f,K16=  0.0f,K17=  0.0f,    K18=  0.0f,   K19= 0.0f,    K110=  0.0f;
			K21=  0.0f,K22= 0.0f,K23=  0.0f,K24=  0.0f,K25=  0.0f,K26=  0.0f,K27=  0.0f,    K28=  0.0f,   K29= 0.0f,    K210=  0.0f;
			K31=  0.0f,K32= 0.0f,K33=  0.0f,K34=  0.0f,K35=  0.0f,K36=  0.0f,K37= 13.4018f, K38=  2.3154f,K39=-15.6870f,K310= -0.4971f;
			K41=  0.0f,K42= 0.0f,K43=  0.0f,K44=  0.0f,K45=  0.0f,K46=  0.0f,K47=  0.0f,		K48=  0.0f,		K49= 0.0f,		K410=  0.0f;
	 }
	 else if(chassis_move_LQR->lqr_mode == LQR_theta)		//保持车体姿态和腿摆角收敛
	 {
			K11=  0.0f,K12= 0.0f,K13= 0.0f,K14= 0.0f,K15= 0.0f,K16= 0.0f,K17=     0.0f,K18=     0.0f,K19=     0.0f,K110=     0.0f;
			K21=  0.0f,K22= 0.0f,K23= 0.0f,K24= 0.0f,K25= 0.0f,K26= 0.0f,K27=     0.0f,K28=     0.0f,K29=     0.0f,K210=     0.0f;
			K31=  0.0f,K32= 0.0f,K33= 0.0f,K34= 0.0f,K35= 0.0f,K36= 0.0f,K37= 13.4018f,K38=  2.3154f,K39=-15.6870f,K310= -0.4971f;
			K41=  0.0f,K42= 0.0f,K43= 0.0f,K44= 0.0f,K45= 0.0f,K46= 0.0f,K47=-15.6870f,K48= -0.4971f,K49= 13.4018f,K410=  2.3154f;
	 }

}


/**
  * @brief          Chassis control initialization
  * @param[out]     chassis move data
  * @retval         none
  */
static void ChassisInit(chassis_move_t *chassis_move_init)
{
    const float qq = 5.0f; //Q矩阵参数，对模型信任程度
    const float rv = 0.1f; //R矩阵参数，对测速信任程度
    const float ra = 2.5f; //R矩阵参数，对加速度计信任程度

    const float A_Init[9] = {1, t, t2 / 2, 0, 1, t, 0, 0, 1};
    const float Q_Init[9] = {t5 / 20 * qq, t4 / 8 * qq, t3 / 6 * qq, t4 / 8 * qq, t3 / 3 * qq, t2 / 2 * qq, t3 / 6 * qq, t2 / 2 * qq, t * qq};
    const float H_Init[6] = {0, 1, 0, 0, 0, 1};
    const float P_Init[9] = {10, 0, 0, 0, 10, 0, 0, 0, 10};
    const float R_Init[4] = {rv, 0, 0, ra};
    const float Rs_Init[4] = {1, 0, 0, 1 };
		const float ss_A_Init[100] =   {1.0f,    0.001f, 0.0f,    0.0f,    6.94004945106334e-08f,    3.47002472553167e-11f,    1.51800904813991e-06,    7.59004524069955e-10f,    1.51800904813991e-06f,    7.59004524069955e-10f,
																  	0.0f,    1.0f,    0.0f,    0.0f,    0.000138800989021267,    6.94004945106334e-08f,    0.00303601809627982f,    1.51800904813991e-06f,    0.00303601809627982f,    1.51800904813991e-06f,
																  	0.0f,    0.0f,    1.0f,    0.001f, 0.0f,    0.0f,    -1.10382242998042e-05,    -5.51911214990210e-09,    1.10382242998042e-05f,    5.51911214990210e-09f,
																  	0.0f,    0.0f,    0.0f,    1.0f,    0.0f,    0.0f,    -0.0220764485996084f,    -1.10382242998042e-05,    0.0220764485996084f,    1.10382242998042e-05f,
																  	0.0f,    0.0f,    0.0f,    0.0f,    1.00000422645923f,    0.00100000211322961f,    1.29105290998588e-06,    6.45526454992942e-10f,    1.29105290998588e-06f,    6.45526454992942e-10f,
																  	0.0f,    0.0f,    0.0f,    0.0f,    0.00845291845460815f,    1.00000422645923f,    0.00258210581997177f,    1.29105290998588e-06f,    0.00258210581997177f,    1.29105290998588e-06f,
																  	0.0f,    0.0f,    0.0f,    0.0f,    2.29159391420035e-07f,    1.14579695710018e-10f,    1.00008184110740f,    0.00100004092055370f,    -4.10028540336764e-06f,    -2.05014270168382e-09f,
																  	0.0f,    0.0f,    0.0f,    0.0f,    0.000458318782840070f,    2.29159391420035e-07f,    0.163682214798897f,    1.00008184110740f,    -0.00820057080673528f,    -4.10028540336764e-06f,
																  	0.0f,    0.0f,    0.0f,    0.0f,    2.29159391420035e-07f,    1.14579695710018e-10f,    -4.10028540336764e-06,    -2.05014270168382e-09f,    1.00008184110740f,    0.00100004092055370f,
																  	0.0f,    0.0f,    0.0f,    0.0f,    0.000458318782840070f,    2.29159391420035e-07f,    -0.00820057080673528f,    -4.10028540336764e-06f,    0.163682214798897f,    1.00008184110740f};
		const float ss_B_Init[40] = {-3.56382350029706e-08f,    -3.56382350029706e-08f,    -7.14535663215295e-08f,    -7.14535663215295e-08f,
                             -7.12764700059412e-05f,    -7.12764700059412e-05f,    -0.000142907132643059f,    -0.000142907132643059f,
                              2.59315506532319e-07f,    -2.59315506532319e-07f,     6.99680064535570e-07f,    -6.99680064535570e-07f,
                              0.000518631013064638f,    -0.000518631013064638f,      0.00139936012907114f,  -0.00139936012907114f,
                             -3.03400572176898e-08f,    -3.03400572176898e-08f,     1.42759994159084e-06f,     1.42759994159084e-06f,
                             -6.06801144353796e-05f,    -6.06801144353796e-05f,      0.00285519988318168f,      0.00285519988318168f,
                              1.54062302046733e-05f,     9.63223555394502e-08f,    -5.10585946298478e-06f,     3.41724613438258e-07f,
                                0.0308124604093467f,     0.0001926447110789f,      -0.0102117189259696f,  0.000683449226876515f,
                              9.63223555394502e-08f,     1.54062302046733e-05f,     3.41724613438258e-07f,    -5.10585946298478e-06f,
                                0.0001926447110789f,     0.0308124604093467f,  0.000683449226876515f,      -0.0102117189259696f };
		const float LQR_K_Init[40] ={ -4.1920f,   -5.7990f, -3.7130f,   -2.7452f,  -14.1840f,  -1.7993f,   -16.0311f,   -2.0534f,   -6.2955f,   -0.1697f,
																	-4.1920f,   -5.7990f,  3.7130f,    2.7452f,  -14.1840f,  -1.7993f,   -6.2955f,    -0.1697f,  -16.0311f,   -2.0534f,
																	 8.6183f,   11.5068f, -15.3992f, -11.4105f,  -57.8699f,  -4.5688f,  35.8688f,    4.3338f,   	 -3.3817f,  -0.2462f,
																	 8.6183f,   11.5068f, 15.3992f,   11.4105f,  -57.8699f,  -4.5688f,    -3.3817f,   -0.2462f,  35.8688f,    4.3338f };
																	
																	 
    if (chassis_move_init == NULL)
    {
        return;
    }

    //get remote control point
    chassis_move_init->chassis_RC = get_remote_control_point();
    //get gyro sensor euler angle point
    chassis_move_init->chassis_INS_angle = get_INS_angle_point();
    chassis_move_init->chassis_INS_gyro = get_gyro_data_point();
    chassis_move_init->chassis_quat = get_INS_quat_point();
    chassis_move_init->chassis_accel = get_accel_data_point();

    //get chassis motor data point
    for (uint8_t i = 0; i < 2; i++)
    {
        chassis_move_init->motor_chassis[i].chassis_motor_measure = get_chassis_motor_measure_point(i);
    }
		
		Tof_Usart_Init(Tof_rx_buf[0], Tof_rx_buf[1], TOF_UART_RX_BUF_LENGTH);

    chassis_move_init->Left_leg.jacobian_data = (float *)pvPortMalloc(sizeof(float) * 4);
    memset(chassis_move_init->Left_leg.jacobian_data, 0, sizeof(float) * 4);
    arm_mat_init_f32(&chassis_move_init->Left_leg.jacobian, 2, 2, chassis_move_init->Left_leg.jacobian_data);

    chassis_move_init->Right_leg.jacobian_data = (float *)pvPortMalloc(sizeof(float) * 4);
    memset(chassis_move_init->Right_leg.jacobian_data, 0, sizeof(float) * 4);
    arm_mat_init_f32(&chassis_move_init->Right_leg.jacobian, 2, 2, chassis_move_init->Right_leg.jacobian_data);

    chassis_move_init->Left_leg.inv_jacobian_data = (float *)pvPortMalloc(sizeof(float) * 4);
    memset(chassis_move_init->Left_leg.inv_jacobian_data, 0, sizeof(float) * 4);
    arm_mat_init_f32(&chassis_move_init->Left_leg.inv_jacobian, 2, 2, chassis_move_init->Left_leg.inv_jacobian_data);

    chassis_move_init->Right_leg.inv_jacobian_data = (float *)pvPortMalloc(sizeof(float) * 4);
    memset(chassis_move_init->Right_leg.inv_jacobian_data, 0, sizeof(float) * 4);
    arm_mat_init_f32(&chassis_move_init->Right_leg.inv_jacobian, 2, 2, chassis_move_init->Right_leg.inv_jacobian_data);

    speed_feedback_PID_init(&L_y_pos_speed_pid, Y_POS_PID_MAX_OUT, Y_POS_PID_MAX_IOUT, Y_POS_PID_KP, Y_POS_PID_KI, -Y_POS_PID_KD);
    speed_feedback_PID_init(&R_y_pos_speed_pid, Y_POS_PID_MAX_OUT, Y_POS_PID_MAX_IOUT, Y_POS_PID_KP, Y_POS_PID_KI, -Y_POS_PID_KD);
    speed_feedback_PID_init(&Roll_speed_pid, ROLL_PID_MAX_OUT, ROLL_PID_MAX_IOUT, ROLL_PID_KP, ROLL_PID_KI, -ROLL_PID_KD);
    speed_feedback_PID_init(&yaw_speed_pid, YAW_SPEED_PID_MAX_OUT, YAW_SPEED_PID_MAX_IOUT, YAW_SPEED_PID_KP, YAW_SPEED_PID_KI, -YAW_SPEED_PID_KD);
    PID_init(&Creep_speed_pid, PID_POSITION, Creep_pid_para, CREEP_PID_MAX_OUT, CREEP_PID_MAX_IOUT);
		PID_init(&predict_pid, PID_POSITION, Predict_pid_para, PREDICT_PID_MAX_OUT, CREEP_PID_MAX_IOUT);
		speed_feedback_PID_init(&Creep_yaw_pid, CREEP_YAW_PID_MAX_OUT, CREEP_YAW_PID_MAX_IOUT, CREEP_YAW_PID_KP, CREEP_YAW_PID_KI, -CREEP_YAW_PID_KD);

    ramp_init(&chassis_move_init->chassis_cmd_slow_set_v, 0.001f, 0, 0);
    KalmanFilterInit(&chassis_move_init->chassis_KF, 3, 2); //Inertia odome 3 State 2 observation
		ModelPredictInit(&chassis_move_init->chassis_MP, 10, 4);
    memcpy(chassis_move_init->chassis_KF.P_data, P_Init, sizeof(P_Init));
    memcpy(chassis_move_init->chassis_KF.A_data, A_Init, sizeof(A_Init));
    memcpy(chassis_move_init->chassis_KF.Q_data, Q_Init, sizeof(Q_Init));
    memcpy(chassis_move_init->chassis_KF.H_data, H_Init, sizeof(H_Init));
    memcpy(chassis_move_init->chassis_KF.R_data, R_Init, sizeof(R_Init));
    memcpy(chassis_move_init->chassis_KF.Rs_data, Rs_Init, sizeof(Rs_Init));
		memcpy(chassis_move_init->chassis_MP.ss_A_data, ss_A_Init, sizeof(ss_A_Init));
		memcpy(chassis_move_init->chassis_MP.ss_B_data, ss_B_Init, sizeof(ss_B_Init));
		memcpy(chassis_move_init->chassis_MP.K_data, LQR_K_Init, sizeof(LQR_K_Init));

    first_order_filter_init(&chassis_move_init->Left_leg.Lw1, 0.001f, 0.0001f);
    first_order_filter_init(&chassis_move_init->Left_leg.Lw4, 0.001f, 0.0001f);
    first_order_filter_init(&chassis_move_init->Right_leg.Lw1, 0.001f, 0.0001f);
    first_order_filter_init(&chassis_move_init->Right_leg.Lw4, 0.001f, 0.0001f);

    first_order_filter_init(&chassis_move_init->Left_leg.Ltheta_ddot, 0.001f, 0.1f);
    first_order_filter_init(&chassis_move_init->Right_leg.Ltheta_ddot, 0.001f, 0.1f);

    first_order_filter_init(&chassis_move_init->Left_leg.Llength_ddot, 0.001f, 0.1f);
    first_order_filter_init(&chassis_move_init->Right_leg.Llength_ddot, 0.001f, 0.1f);

    chassis_move_init->MaxSpeed = NORMAL_MAX_CHASSIS_SPEED_X;
    chassis_move_init->MaxDv = CHASSIS_ACCEL_X_NUM;
}


/**
 * @brief         Fivelink initialization
 * @param[1]       chassis move data
 * @param[2]        Thigh length
 * @param[3]       Calf length
 */
static void FivelinkInit(chassis_move_t *chassis_move_init, fp32 l1, fp32 l2)
{
    if (chassis_move_init == NULL)
    {
        return;
    }

    chassis_move_init->Left_leg.l1 = l1;
    chassis_move_init->Left_leg.l2 = l2;
    chassis_move_init->Right_leg.l1 = l1;
    chassis_move_init->Right_leg.l2 = l2;

    chassis_move_init->Left_leg.R_torque = 0;
    chassis_move_init->Right_leg.L_torque = 0;
    chassis_move_init->Right_leg.R_torque = 0;
    chassis_move_init->Left_leg.R_torque = 0;
    chassis_move.Twl = 0;
    chassis_move.Twr = 0;

    for (int i = 0; i < 1000; i++)
    {
			//关节电机偏置
				chassis_move_init->Left_leg.phi1_bias	 =  5.31933817f;
        chassis_move_init->Right_leg.phi1_bias =  0.55318293f;
        chassis_move_init->Left_leg.phi4_bias	 = -1.35246408f;
        chassis_move_init->Right_leg.phi4_bias =  2.71788089f;
        vTaskDelay(1);
    }
}

/**
  * @brief        Chassis control data update
  * @param[in]     chassis_move_data
  * @retval         none
  */
static void ChassisFeedbackUpdate(chassis_move_t *chassis_move_update)
{
    static fp32 Last_R_theta_dot, Last_L_theta_dot;   //Angle between left swing rod and vertical direction
    fp32 sinLtheta, cosLtheta, bata_ground;
		fp32 sinRtheta, cosRtheta;
    const float gravity[3] = {0, 0, 9.7949f};
    fp32 gravity_b[3];

    if (chassis_move_update == NULL)
    {
        return;
    }

    EarthFrameToBodyFrame(gravity, gravity_b, chassis_move_update->chassis_quat);


    for (uint8_t i = 0; i < 3; i++)   //get  the acceleration of motion in the machine system
    {
        chassis_move_update->MotionAccel_b[i] = (chassis_move_update->chassis_accel[i] - gravity_b[i]);
    }


    BodyFrameToEarthFrame(chassis_move_update->MotionAccel_b, chassis_move_update->MotionAccel_n, chassis_move_update->chassis_quat);
		
    chassis_move_update->yaw = *(chassis_move_update->chassis_INS_angle + INS_YAW_ADDRESS_OFFSET);
		
    chassis_move_update->psi_dot = -(*(chassis_move_update->chassis_INS_gyro + INS_GYRO_Y_ADDRESS_OFFSET));
    chassis_move_update->psi = -(*(chassis_move_update->chassis_INS_angle + INS_PITCH_ADDRESS_OFFSET));

    //Angle between lrg and vertical direction and angular_velocity
		//腿摆角依靠机体姿态及phi0计算，正负需根据实车状况改变
    chassis_move_update->L_theta_dot = -Phi0DotCal(&chassis_move_update->Left_leg) - chassis_move_update->psi_dot;
    chassis_move_update->R_theta_dot = Phi0DotCal(&chassis_move_update->Right_leg) - chassis_move_update->psi_dot;
//    chassis_move_update->L_theta_dot = -chassis_move_update->Left_leg.phi0_dot  - chassis_move_update->psi_dot;
//    chassis_move_update->R_theta_dot = chassis_move_update->Right_leg.phi0_dot  - chassis_move_update->psi_dot;
		
//    chassis_move_update->L_theta = chassis_move_update->Left_leg.phi0 - PI / 2 - chassis_move_update->psi;
//    chassis_move_update->R_theta = -chassis_move_update->Right_leg.phi0 + PI / 2 - chassis_move_update->psi;
		chassis_move_update->L_theta = chassis_move_update->Left_leg.phi0 - PI / 2 - chassis_move_update->psi;
    chassis_move_update->R_theta = -chassis_move_update->Right_leg.phi0 + PI / 2 - chassis_move_update->psi;

    arm_sin_cos_f32(chassis_move_update->L_theta * RAD_TO_ANGLE, &sinLtheta, &cosLtheta); //degree theta
		arm_sin_cos_f32(chassis_move_update->R_theta * RAD_TO_ANGLE, &sinRtheta, &cosRtheta);

    chassis_move_update->R_theta_ddot = (chassis_move_update->R_theta_dot - Last_R_theta_dot) / 0.001f;
    chassis_move_update->L_theta_ddot = (chassis_move_update->L_theta_dot - Last_L_theta_dot) / 0.001f;
    first_order_filter_cali(&chassis_move_update->Left_leg.Ltheta_ddot, chassis_move_update->L_theta_ddot);
    first_order_filter_cali(&chassis_move_update->Right_leg.Ltheta_ddot, chassis_move_update->R_theta_ddot);
    Last_R_theta_dot = chassis_move_update->R_theta_dot;
    Last_L_theta_dot = chassis_move_update->L_theta_dot;

    chassis_move_update->motor_chassis[0].speed = chassis_move_update->motor_chassis[0].chassis_motor_measure->speed /REDUCTION;
    chassis_move_update->motor_chassis[1].speed = chassis_move_update->motor_chassis[1].chassis_motor_measure->speed /REDUCTION;
    chassis_move_update->x_dot = 0.5f * (-(chassis_move_update->motor_chassis[0].speed + chassis_move_update->psi_dot) + \
                                         chassis_move_update->motor_chassis[1].speed - chassis_move_update->psi_dot) * Diameter;

    chassis_move_update->xb_dot = chassis_move_update->x_dot + 0.5f * (chassis_move_update->Left_leg.length*cosLtheta*chassis_move_update->L_theta_dot + chassis_move_update->Right_leg.length*cosRtheta*chassis_move_update->R_theta_dot) + \
                                  0.5f * (chassis_move_update->Left_leg.length_dot*sinLtheta + chassis_move_update->Right_leg.length_dot*sinRtheta);
		chassis_move_update->yaw_dot = *(chassis_move_update->chassis_INS_gyro + INS_GYRO_Z_ADDRESS_OFFSET);
//		chassis_move_update->yaw_dot =	(-arm_sin_f32(chassis_move_update->roll_dot) / arm_cos_f32(chassis_move_update->psi_dot)) * chassis_move_update->psi_dot + arm_cos_f32(chassis_move_update->roll_dot) / arm_cos_f32(chassis_move_update->psi_dot) * chassis_move_update->yaw_dot;
		
		chassis_move_update->cen_accel = chassis_move_update->yaw_dot * chassis_move_update->yaw_dot * 0.208f;
		
    chassis_move_update->chassis_KF.MeasuredVector[0] = chassis_move_update->xb_dot;
    chassis_move_update->chassis_KF.MeasuredVector[1] = chassis_move_update->MotionAccel_b[0] - chassis_move_update->cen_accel;
    KalmanFilterCalc(&chassis_move_update->chassis_KF);
		
		ModelPredictGetState(chassis_move_update, &chassis_move_update->chassis_MP);
		
    chassis_move_update->roll = -*(chassis_move_update->chassis_INS_angle + INS_ROLL_ADDRESS_OFFSET);
    chassis_move_update->roll_dot = -*(chassis_move_update->chassis_INS_gyro + INS_GYRO_X_ADDRESS_OFFSET);
    arm_atan2_f32(chassis_move_update->Right_leg.yc - chassis_move_update->Left_leg.yc, 0.5f, &bata_ground);
    chassis_move_update->ground_angle = -bata_ground + chassis_move_update->roll;
    chassis_move_update->length = 0.5f * (chassis_move_update->Left_leg.length + chassis_move_update->Right_leg.length);
		chassis_move_update->slipping_calc = chassis_move_update->yaw_dot * (chassis_move_update->Right_leg.length - chassis_move_update->Left_leg.length - 0.495f) \
																					- chassis_move_update->Left_leg.length*cosLtheta*chassis_move_update->L_theta_dot + chassis_move_update->Right_leg.length*cosRtheta*chassis_move_update->R_theta_dot \
																					+ (chassis_move_update->motor_chassis[0].speed + chassis_move_update->motor_chassis[1].speed) * 0.06f;
		if(chassis_move_update->length > 0.27f && fabs(chassis_move_update->chassis_KF.xhat.pData[1]) > 1.0f) up_flag = 1;
//功率预测
		ina226_data.current=INA226_GetCurrent();
//		ina226_data.power=ina226_data.current*24.0f;
		get_power=ina226_data.current*24.0f;
		ina226_data.power=INA226_GetPower();
		w0 = chassis_move_update->motor_chassis[0].chassis_motor_measure->speed;
		w1 = -chassis_move_update->motor_chassis[1].chassis_motor_measure->speed;		
//使用发送电流做功率拟合
		I0 = chassis_move_update->Twr/Torque_Constant*819.2f;
		I1 = -chassis_move_update->Twl/Torque_Constant*819.2f;
		
		Ppre0 = ct*I0*w0+c10*w0*w0+c20*I0*I0;
		Ppre1 = ct*I1*w1+c11*w1*w1+c21*I1*I1;
		Ppre = Ppre0+Ppre1;
//		//广工经验公式
//		It0 = 20.0f/16384.0f*chassis_move_update->motor_chassis[0].chassis_motor_measure->current;
//		It1 = 20.0f/16384.0f*(-chassis_move_update->motor_chassis[1].chassis_motor_measure->current);
//		T0 = KT * It0;
//		T1 = KT * It1;

//		Pm0 = T0*w0/9.55f;
//		Pm1 = T1*w1/9.55f;
//		
//		d1 = m10*w0*w0;
//		d2 = m20*T0*T0;
//		d3 = m11*w1*w1;
//		d4 = m21*T1*T1;
//		
//		Ppre = Pm0+Pm1+m10*w0*w0+m20*T0*T0+m11*w1*w1+m21*T1*T1+c;
//		Perr = ina226_data.power - Ppre;
		
		//最大功率设置
		Pmax = Robot_Status.chassis_power_limit;
		if(chassis_ctrl_data.jump_mode == 1)
			success = 1;
}


/**
  * @brief          Protection state detection
  * @param[out]     chassis_move_mode: "chassis_move" Structure
  * @retval         none
  */
void ChassisSafeDetect(chassis_move_t *chassis_move_check)
{
	if(chassis_move_check->chassis_mode != CHASSIS_JOINT_POWER)		//转换到轮腿模式0.5s内不会由于姿态进入保护
	{
		trans_joint_cnt = 0;
	}
	else if(trans_joint_cnt < 500)
	{
		trans_joint_cnt++;
	}
	
//  if( chassis_move_check->chassis_mode == CHASSIS_JOINT_STOP)		//板凳和轮腿结束保护
//	{
//		if(fabs(chassis_move_check->psi) > 0.27f)	//约15°
//		{
//			if(safe_cnt >= 150)
//			{				
//				chassis_move_check->chassis_safe = SAFE_ZERO_FORCE;
//			}
//			else
//			{
//				chassis_move.chassis_cmd_slow_set_v.out = 0;
//				chassis_move_check->chassis_safe = SAFE_BALANCE;
//				safe_cnt++;	
//			}				
//		}
//		else
//		{
//			safe_cnt = 0;
//			if(chassis_move_check->chassis_safe == SAFE_BALANCE && fabs(chassis_move_check->psi) < 0.025f)
//			{
//				chassis_move_check->chassis_safe = SAFE_NULL;
//			}
//		}
//	}
//	else 
	if(chassis_move_check->chassis_mode == CHASSIS_JOINT_POWER && trans_joint_cnt >= 500)		//轮腿模式下保护，进入轮腿模式0.5s内不会进入保护
	{
		if(fabs(chassis_move_check->psi) >= 0.15f)	//约8°
		{
			if(wait_cnt > 100)		//暂入无力0.5s
			{
				chassis_move_check->chassis_safe = SAFE_WAIT;
			}
			else if(wait_cnt <= 100)		//检测到姿态超限进入限幅状态
			{
				chassis_move_check->chassis_safe = SAFE_BALANCE;
				wait_cnt++;
			}
		}
		else if(chassis_move_check->chassis_safe != SAFE_WAIT)
		{
			if(fabs(chassis_move_check->psi) < 0.1f)
			{
				chassis_move_check->chassis_safe = SAFE_NULL;
			}
			wait_cnt = 0;
		}
		
		//24赛季保护策略
//		if(fabs(chassis_move_check->psi) >= 0.30f)
//		{
//			if(safe_cnt >= 1250 || chassis_move_check->Left_leg.length > 0.27f || chassis_move_check->Right_leg.length > 0.27f)
//			{					
//				chassis_move_check->chassis_safe = SAFE_ZERO_FORCE;			
//			}
//			else
//			{
//				safe_cnt++;
//				chassis_move_check->chassis_safe = SAFE_BALANCE;
//				chassis_move.chassis_cmd_slow_set_v.out = 0;
//				
//			}
//		}
//		else
//		{
//			if(fabs(chassis_move_check->psi) < 0.15f)
//			{
//				chassis_move_check->chassis_safe = SAFE_NULL;
//			}
//					safe_cnt = 0;
//		}		
	}
	
	
	if(chassis_move_check->chassis_safe == SAFE_ZERO_FORCE) //若血量为零同样进入无力保护，2025赛季关节电机与底盘通电保持一致，无需此部分//|| chassis_ctrl_data.HpFlag == 1		
	{
		if(save_flag == 0)		//标志位不为零进入自救状态
      chassis_move_check->chassis_mode = CHASSIS_SAFE;
		else
			chassis_move_check->chassis_mode = CHASSIS_SAVE;
	}
	else if(chassis_move_check->chassis_safe == SAFE_WAIT && wait_time <= 500)	//装死策略
	{
		chassis_move_check->chassis_mode = CHASSIS_SAFE;
		wait_time++;
	}
	else if(chassis_move_check->chassis_safe == SAFE_WAIT && wait_time > 500)		//装死0.5s后恢复有力模式
	{
		chassis_move_check->chassis_mode = CHASSIS_JOINT_POWER;
		chassis_move_check->chassis_safe = SAFE_NULL;
		wait_time = 0;
	}
	
//底盘电机丢失进入无力模式，清除位移环
	if(chassis_move.chassis_mode == CHASSIS_JOINT_POWER && (lost_count[CAN_M3508_CHASSIS_WHEEL_1] >= 10 || lost_count[CAN_M3508_CHASSIS_WHEEL_2] >= 10 || lost_count[CAN_DM8009P_CHASSIS_JOINT_1] >= 10 || lost_count[CAN_DM8009P_CHASSIS_JOINT_2] >= 10 || lost_count[CAN_DM8009P_CHASSIS_JOINT_3] >= 10 || lost_count[CAN_DM8009P_CHASSIS_JOINT_4] >= 10))
	{
		chassis_move_check->chassis_mode = CHASSIS_ZERO_FORCE;
		 x_pos = chassis_move.chassis_KF.xhat.pData[0];
	}

}


/**

 * @brief         VMC  virtual force coordinate transformation
 * @param[1]       chassis move data
 * @param[2]        Left vertical force in INS
 * @param[3]       Right vertical force in INS
 */
void VMCDataCalc(chassis_move_t *chassis_move_data, fp32 L_PID_Fy, fp32 R_PID_Fy)
{
    fp32 Ralpha = chassis_move_data->R_theta + chassis_move_data->psi;
    fp32 Lalpha = chassis_move_data->L_theta + chassis_move_data->psi;
    fp32 sinLalpha, cosLalpha;
    fp32 sinRalpha, cosRalpha;
    arm_sin_cos_f32(Lalpha * RAD_TO_ANGLE, &sinLalpha, &cosLalpha);
    arm_sin_cos_f32(Ralpha * RAD_TO_ANGLE, &sinRalpha, &cosRalpha);
    fp32 Fpl = (-chassis_move_data->Tbl) / chassis_move_data->Left_leg.length;
    fp32 Fpr = (chassis_move_data->Tbr) / chassis_move_data->Right_leg.length;
	
	
  if(chassis_move_data->lqr_mode != LQR_LIFTOFF && chassis_ctrl_data.tan_flag == 0 && chassis_move_data->lqr_mode != LQR_theta_psi && chassis_move_data->lqr_mode != LQR_theta && chassis_move_data->lqr_mode != LQR_LEFT_LIFTOFF && chassis_move_data->lqr_mode != LQR_RIGHT_LIFTOFF)
	{
    L_PID_Fy += Speed_Feedback_PID_Calc(&Roll_speed_pid, chassis_move_data->roll, 0, chassis_move_data->roll_dot);// + 0.5f * 22.221f * 0.5f / chassis_move.length * chassis_move.yaw_dot * chassis_move.chassis_KF.xhat.pData[1];
    R_PID_Fy -= Speed_Feedback_PID_Calc(&Roll_speed_pid, chassis_move_data->roll, 0, chassis_move_data->roll_dot);// + 0.5f * 22.221f * 0.5f / chassis_move.length * chassis_move.yaw_dot * chassis_move.chassis_KF.xhat.pData[1];
	}

    L_PID_Fy += Gravity_offset * cosLalpha;	
    R_PID_Fy += Gravity_offset * cosRalpha;

	//正反两种方向VMC解算
//	chassis_move_data->LFx = Fpl * cosLalpha - L_PID_Fy * sinLalpha;
//	chassis_move_data->LFy = -Fpl * sinLalpha + L_PID_Fy * cosLalpha;
//	chassis_move_data->RFx = Fpr * cosRalpha + R_PID_Fy * sinRalpha;
//	chassis_move_data->RFy = -Fpr * sinRalpha + R_PID_Fy * cosRalpha;
	  chassis_move_data->LFx = Fpl * cosLalpha + L_PID_Fy * sinLalpha;
    chassis_move_data->LFy = -Fpl * sinLalpha + L_PID_Fy * cosLalpha;
    chassis_move_data->RFx = Fpr * cosRalpha - R_PID_Fy * sinRalpha;
    chassis_move_data->RFy = Fpr * sinRalpha + R_PID_Fy * cosRalpha;
}

/**
  * @brief        Joint motor torque value USART sending
* @param[in]         chassis_move_t:"chassis_move".Chassis control struct
  * @retval         void
  */
//底盘电机信号发送函数，由于单电机控制降频将其移植至单独任务内，后续改为一拖四程序可继续放至主循环
void ChassisMotoSend(chassis_move_t *chassis_move)
{
if(chassis_ctrl_data.reset_flag == 1)	//软重启
	{
		CAN_cmd_joint_1(0.0f, 0.0f);
		vTaskDelay(1);
		CAN_cmd_joint_2(0.0f, 0.0f);
		vTaskDelay(1);
		CAN_cmd_chassis(0.0f, 0.0f);
		vTaskDelay(10);
		__set_FAULTMASK(1);
		NVIC_SystemReset();
		
	}
		if(send_cnt >= 1 && send_flag != 0)	//发送间隔到达1ms且为发送关节电机模式时
		{
			if(chassis_move->Left_leg.motor_rx[1].err == 0)
			{
				CANx_SendStdData(&hcan2,0x01,Data_Enable,8);
				send_cnt = 0;
			}
			else if(chassis_move->Left_leg.motor_rx[0].err == 0)
			{
				CANx_SendStdData(&hcan2,0x02,Data_Enable,8);
				send_cnt = 0;
			}
			else if(chassis_move->Right_leg.motor_rx[1].err == 0)
			{
				CANx_SendStdData(&hcan2,0x03,Data_Enable,8);
				send_cnt = 0;
			}
			else if(chassis_move->Right_leg.motor_rx[0].err == 0)
			{
				CANx_SendStdData(&hcan2,0x04,Data_Enable,8);
				send_cnt = 0;
			}
			else if (chassis_move->chassis_mode == CHASSIS_JOINT_POWER || chassis_move->chassis_mode == CHASSIS_REINIT || chassis_move->chassis_mode == CHASSIS_SAVE)
			{
				if(send_flag == 1)
				{
					CAN_cmd_joint_1( -chassis_move->Left_leg.R_torque, -chassis_move->Left_leg.L_torque);
					send_flag = 2;
				}
				else if(send_flag == 2)
				{
					CAN_cmd_joint_2( -chassis_move->Right_leg.L_torque , -chassis_move->Right_leg.R_torque);
					send_flag = 0;
				}
				send_cnt = 0;
				shrink_flag = 0;
//				CAN_cmd_joint( -chassis_move->Left_leg.R_torque, -chassis_move->Left_leg.L_torque, -chassis_move->Right_leg.L_torque , -chassis_move->Right_leg.R_torque);
//				CAN_cmd_joint(give_ele[0], give_ele[1], give_ele[2], give_ele[3]);
			}
			else if (chassis_move->chassis_mode == CHASSIS_JOINT_STOP )
			{
				if(chassis_move->length > 0.11f && shrink_flag == 0)
				{
					if(send_flag == 1)
					{
						CAN_cmd_joint_1( 5.0f*chassis_move->Left_leg.motor_rx[1].speed, 5.0f*chassis_move->Left_leg.motor_rx[0].speed);
						send_flag = 2;
					}
					else if(send_flag == 2)
					{
						CAN_cmd_joint_2( 5.0f*chassis_move->Right_leg.motor_rx[1].speed, 5.0f*chassis_move->Right_leg.motor_rx[0].speed);
						send_flag = 0;
					}
				}
				else
				{
					shrink_flag = 1;
					if(send_flag == 1)
					{
						CAN_cmd_joint_1(SAFE_Torque, -SAFE_Torque);
						send_flag = 2;
					}
					else if(send_flag == 2)
					{
						CAN_cmd_joint_2(-SAFE_Torque, SAFE_Torque);
						send_flag = 0;
					}
				}
				send_cnt = 0;
//					CAN_cmd_joint(2.5f*chassis_move->Left_leg.motor_rx[1].speed, 2.5f*chassis_move->Left_leg.motor_rx[0].speed, 2.5f*chassis_move->Right_leg.motor_rx[1].speed, 2.5f*chassis_move->Right_leg.motor_rx[0].speed);		
//				CAN_cmd_joint(0, 0, 0, 0);
			}
			else if(chassis_move->chassis_mode == CHASSIS_ZERO_FORCE)
			{
				if(send_flag == 1)
				{
					CAN_cmd_joint_1(0.0f, 0.0f);
					send_flag = 2;
				}
				else if(send_flag == 2)
				{
					CAN_cmd_joint_2(0.0f, 0.0f);
					send_flag = 0;
				}
				send_cnt = 0;
			}
			else if (chassis_move->chassis_mode == CHASSIS_SAFE || chassis_move->chassis_mode == CHASSIS_WHEEL_POWER)
			{
				if(send_flag == 1)
				{
					CAN_cmd_joint_1(SAFE_Torque, -SAFE_Torque);
					send_flag = 2;
				}
				else if(send_flag == 2)
				{
					CAN_cmd_joint_2(-SAFE_Torque, SAFE_Torque);
					send_flag = 0;
				}
				send_cnt = 0;	
			}
		}

//if(chassis_move->Left_leg.motor_rx[1].err == 0)
//		{
//			CANx_SendStdData(&hcan2,0x01,Data_Enable,8);
//			vTaskDelay(1);
//		}
//		else if(chassis_move->Left_leg.motor_rx[0].err == 0)
//		{
//			CANx_SendStdData(&hcan2,0x02,Data_Enable,8);
//			vTaskDelay(1);
//		}
//		else if(chassis_move->Right_leg.motor_rx[1].err == 0)
//		{
//			CANx_SendStdData(&hcan2,0x03,Data_Enable,8);
//			vTaskDelay(1);
//		}
//		else if(chassis_move->Right_leg.motor_rx[0].err == 0)
//		{
//			CANx_SendStdData(&hcan2,0x04,Data_Enable,8);
//			vTaskDelay(1);
//		}
//		else if (chassis_move->chassis_mode == CHASSIS_JOINT_POWER || chassis_move->chassis_mode == CHASSIS_REINIT || chassis_move->chassis_mode == CHASSIS_SAVE)
//    {
//				CAN_cmd_joint( -chassis_move->Left_leg.R_torque, -chassis_move->Left_leg.L_torque, -chassis_move->Right_leg.L_torque , -chassis_move->Right_leg.R_torque);
////			CAN_cmd_joint(give_ele[0], give_ele[1], give_ele[2], give_ele[3]);
//		}
//    else if (chassis_move->chassis_mode == CHASSIS_JOINT_STOP )
//    {
//				CAN_cmd_joint(2.5f*chassis_move->Left_leg.motor_rx[1].speed, 2.5f*chassis_move->Left_leg.motor_rx[0].speed, 2.5f*chassis_move->Right_leg.motor_rx[1].speed, 2.5f*chassis_move->Right_leg.motor_rx[0].speed);		
////			CAN_cmd_joint(0, 0, 0, 0);
//    }
//		else if(chassis_move->chassis_mode == CHASSIS_ZERO_FORCE)
//		{
//			CAN_cmd_joint(0, 0, 0, 0);
//		}
//    else if (chassis_move->chassis_mode == CHASSIS_SAFE || chassis_move->chassis_mode == CHASSIS_WHEEL_POWER)
//    {
//       CAN_cmd_joint(0, 0, 0, 0);	
//    }
		
		//功率控制
		if(Ppre > Pmax)
		{
			//计算等比例缩放两轮功率，求得两轮最大功率，和为Pmax，反解发送电流最大值，得扭矩最大值，减去平衡必须扭矩，对yaw和x扭矩等比例限制
			fp32 A0,B0,A1,B1;	//解算公式的两部分
			fp32 k0,k1;				//缩放系数
			fp32 Twheel0 = L_wheel_x_torque + L_wheel_yaw_torque;
			fp32 Twheel1 = R_wheel_x_torque + R_wheel_yaw_torque;
			//将电流视为未知量，由功率逆解电流大小
			a0 = c20;
			a1 = c21;
			b0 = ct * w0;
			b1 = ct * w1;
			c0 = c10*w0*w0 - Ppre0;
			c1 = c11*w1*w1 - Ppre1;
			A0 = -b0 / (2*a0);
			B0 = sqrt(b0*b0 - 4*a0*c0) / (2*a0);
			A1 = -b1 / (2*a1);
			B1 = sqrt(b1*b1 - 4*a1*c1) / (2*a1);
			if(chassis_move->Twr > 0)
			{
				Icmd0 = A0 + B0;
				T0 = (Icmd0 - Start_Current) * Torque_Constant / 819.2f;
			} 
			else
			{
				Icmd0 = A0 - B0;
				T0 = (Icmd0 + Start_Current) * Torque_Constant / 819.2f;
			}
			if(chassis_move->Twl > 0)
			{
				Icmd1 = A1 + B1;
				T1 = (Icmd1 - Start_Current) * Torque_Constant / 819.2f;
			}
			else
			{
				Icmd1 = A1 - B1;
				T1 = (Icmd1 + Start_Current) * Torque_Constant / 819.2f;
			}
			//（非平衡力矩）缩放系数 = （最大力矩 - （当前力矩 - 非平衡力矩）） / 非平衡力矩
			k0 = (T0 - (chassis_move->Twr - Twheel0)) / Twheel0;
			k1 = (T1 - (chassis_move->Twl - Twheel1)) / Twheel1;
			if(k0 < 0 || k1 < 0)	//即最大力矩不足以维持平衡
			{
				//进入无力模式
			}
			else
			{
				if(k0 > k1)	//两轮非平衡力矩乘一个相同的较小的系数
					k0 = k1;
				//缩放力矩
//				chassis_move->Twr = chassis_move->Twr - Twheel0 + k0*Twheel0;
//				chassis_move->Twl = chassis_move->Twl - Twheel1 + k0*Twheel1;
			}
		}
		
		if(send_cnt >= 1 && send_flag == 0)	//发射间隔大于1ms且为发送轮毂模式
		{
			if(chassis_move->Twl > 0.0f && chassis_move->Twr > 0.0f)				{CAN_cmd_chassis( Start_Current + chassis_move->Twr / Torque_Constant * 819.2f, -Start_Current-chassis_move->Twl / Torque_Constant * 819.2f);}
			else if(chassis_move->Twl < 0.0f && chassis_move->Twr > 0.0f)		{CAN_cmd_chassis( Start_Current + chassis_move->Twr / Torque_Constant * 819.2f,  Start_Current-chassis_move->Twl / Torque_Constant * 819.2f);}
			else if (chassis_move->Twl > 0.0f && chassis_move->Twr < 0.0f)	{CAN_cmd_chassis(-Start_Current + chassis_move->Twr / Torque_Constant * 819.2f, -Start_Current-chassis_move->Twl / Torque_Constant * 819.2f);}
			else if(chassis_move->Twl < 0.0f && chassis_move->Twr < 0.0f)		{CAN_cmd_chassis(-Start_Current + chassis_move->Twr / Torque_Constant * 819.2f,  Start_Current-chassis_move->Twl / Torque_Constant * 819.2f);}
			else CAN_cmd_chassis(0, 0);
			send_flag = 1;
		}

//		CAN_cmd_chassis(0, 0);								//无力调试时使用
//		CAN_cmd_chassis(run_ele[0], run_ele[1]);		//跑合轮子时使用
}




/**
 * @brief          Transform 3dvector from BodyFrame to EarthFrame
 * @param[1]       vector in BodyFrame
 * @param[2]       vector in EarthFrame
 * @param[3]       quaternion
 */
void BodyFrameToEarthFrame(const float *vecBF, float *vecEF, const float *q)
{
    vecEF[0] = 2.0f * ((0.5f - q[2] * q[2] - q[3] * q[3]) * vecBF[0] +
                       (q[1] * q[2] - q[0] * q[3]) * vecBF[1] +
                       (q[1] * q[3] + q[0] * q[2]) * vecBF[2]);

    vecEF[1] = 2.0f * ((q[1] * q[2] + q[0] * q[3]) * vecBF[0] +
                       (0.5f - q[1] * q[1] - q[3] * q[3]) * vecBF[1] +
                       (q[2] * q[3] - q[0] * q[1]) * vecBF[2]);

    vecEF[2] = 2.0f * ((q[1] * q[3] - q[0] * q[2]) * vecBF[0] +
                       (q[2] * q[3] + q[0] * q[1]) * vecBF[1] +
                       (0.5f - q[1] * q[1] - q[2] * q[2]) * vecBF[2]);
}

/**
 * @brief          Transform 3dvector from EarthFrame to BodyFrame
 * @param[1]       vector in EarthFrame
 * @param[2]       vector in BodyFrame
 * @param[3]       quaternion
 */
void EarthFrameToBodyFrame(const float *vecEF, float *vecBF, const float *q)
{
    vecBF[0] = 2.0f * ((0.5f - q[2] * q[2] - q[3] * q[3]) * vecEF[0] +
                       (q[1] * q[2] + q[0] * q[3]) * vecEF[1] +
                       (q[1] * q[3] - q[0] * q[2]) * vecEF[2]);

    vecBF[1] = 2.0f * ((q[1] * q[2] - q[0] * q[3]) * vecEF[0] +
                       (0.5f - q[1] * q[1] - q[3] * q[3]) * vecEF[1] +
                       (q[2] * q[3] + q[0] * q[1]) * vecEF[2]);

    vecBF[2] = 2.0f * ((q[1] * q[3] + q[0] * q[2]) * vecEF[0] +
                       (q[2] * q[3] - q[0] * q[1]) * vecEF[1] +
                       (0.5f - q[1] * q[1] - q[2] * q[2]) * vecEF[2]);
}



/**
  * @brief             Calculate the chassis supporting force
  * @param[in]   chassis_move_t:"chassis_move_data".Chassis control struct
  * @retval         none
  */
void ChassisSupportiveCal(chassis_move_t *chassis_move_data)
{
//    const float Mw = 0.215f;                                            //  wheel mass
    fp32 Pl, Pr;                                                                                    //Virtual force from joint motor
    fp32 Zw_ddot_l, Zw_ddot_r;               //The acceleration of the wheel in the vertical direction
    fp32 sinLtheta, cosLtheta;
    fp32 sinRtheta, cosRtheta;
    arm_sin_cos_f32(chassis_move_data->L_theta * RAD_TO_ANGLE, &sinLtheta, &cosLtheta);
    arm_sin_cos_f32(chassis_move_data->R_theta * RAD_TO_ANGLE, &sinRtheta, &cosRtheta);
    fp32 a0, a1, a2, a3, a4;

    Pl = chassis_move_data->Left_leg.real_y_force * cosLtheta + chassis_move_data->Left_leg.real_x_force * sinLtheta;
    Pr = chassis_move_data->Right_leg.real_y_force * cosLtheta * cosRtheta + chassis_move_data->Right_leg.real_x_force * sinRtheta;

    a0 = chassis_move_data->MotionAccel_n[2];

    a1 = chassis_move_data->Left_leg.Llength_ddot.out * cosLtheta;
    a2 = 2 * chassis_move_data->Left_leg.length_dot * chassis_move_data->L_theta_dot * sinLtheta;
    a3 = chassis_move_data->Left_leg.length * chassis_move_data->Left_leg.Ltheta_ddot.out * sinLtheta;
    a4 = chassis_move_data->Left_leg.length * chassis_move_data->L_theta_dot * chassis_move_data->L_theta_dot * cosLtheta;
    Zw_ddot_l = a0 - a1 + a2 + a3 + a4;

    a1 = chassis_move_data->Right_leg.Llength_ddot.out * cosRtheta;
    a2 = 2 * chassis_move_data->Right_leg.length_dot * chassis_move_data->R_theta_dot * sinRtheta;
    a3 = chassis_move_data->Right_leg.length * chassis_move_data->Right_leg.Ltheta_ddot.out * sinRtheta;
    a4 = chassis_move_data->Right_leg.length * chassis_move_data->R_theta_dot * cosRtheta;
    Zw_ddot_r = a0 - a1 + a2 + a3 + a4;

    chassis_move_data->L_supporting_force = Pl + (Zw_ddot_l + 9.81f) * Wheel_Mass;
    chassis_move_data->R_supporting_force = Pr + (Zw_ddot_r + 9.81f) * Wheel_Mass;
}


/**
  * @brief          Calculate ground angle
  * @param[out]    chassis_move_t:"chassis_move_data".Chassis control struct
  * @retval         none
  */
void GroundAngleCal(chassis_move_t *chassis_move_data)
{
    fp32 temp_sin, temp_cos, temp_offset;
    arm_sin_cos_f32(chassis_move_data->ground_angle * RAD_TO_ANGLE, &temp_sin, &temp_cos);                                                                  //Ground roll Angle calculation
    temp_offset = Wheel_Distance * (temp_sin / temp_cos);

    if (temp_offset > 0)
    {
        chassis_move_data->R_length_offset = temp_offset;
        chassis_move_data->L_length_offset = 0;
    }
    else
    {
        chassis_move_data->L_length_offset = -temp_offset;
        chassis_move_data->R_length_offset = 0;
    }
		
		chassis_move_data->cen_length_offset = Wheel_Distance * chassis_move_data->yaw_dot * chassis_move_data->chassis_KF.xhat.pData[1] / 9.8f;
		abs_limit(&chassis_move_data->cen_length_offset,0.25f);
		if(chassis_ctrl_data.chassis_follow_mode != CHASSIS_ROTATING)
		{
			chassis_move_data->L_length_offset += chassis_move_data->cen_length_offset * 0.5f;
			chassis_move_data->R_length_offset -= chassis_move_data->cen_length_offset * 0.5f;
		}

    if (chassis_move_data->chassis_mode != CHASSIS_JOINT_POWER)
    {
        chassis_move.R_length_offset = 0;
        chassis_move.L_length_offset = 0;
    }
		
//		chassis_move.R_length_offset = 0;
//    chassis_move.L_length_offset = 0;
}


/**
  * @brief        Robot jump state machine switch
* @param[in]         chassis_move_t:"chassis_jump_mode".Chassis control struct
  * @retval         void
  */
static void JumpSetMode(chassis_move_t *chassis_jump_mode)
{
    static int8_t last_s = RC_SW_DOWN;
		
		if(second_jump_cnt > 0)
			second_jump_cnt++;
	
    if (chassis_ctrl_data.jump_mode == 0)
    {
        chassis_jump_mode->jump_mode = JUMP_STOP;
        stop_flag = 0;
    }
    else if (chassis_ctrl_data.jump_mode == 1 && chassis_jump_mode->last_jump_mode == JUMP_STOP && second_jump_cnt == 0)
    {
        chassis_jump_mode->jump_mode = JUMP_CONSTANT;
    }
    else if ((chassis_ctrl_data.jump_mode == 1) && chassis_jump_mode->last_jump_mode == JUMP_CONSTANT && !switch_is_mid(last_s) && chassis_jump_mode->length >= 0.08f   && fabs(chassis_move.chassis_KF.xhat.pData[1]) >= 1.5f)		// last_s != 3 && abs(motor_measure_gimbal[0].ecd - 33150) < 1000
    {
        chassis_jump_mode->jump_mode = JUMP_READY;
    }
			else if ((chassis_ctrl_data.jump_mode == 1) && chassis_jump_mode->last_jump_mode == JUMP_CONSTANT && (Tof_data.dis < 30) && (chassis_jump_mode->length < 0.08f  || fabs(chassis_move.chassis_KF.xhat.pData[1]) < 1.5f))		// last_s != 3 || abs(motor_measure_gimbal[0].ecd - 33150) >= 1000
    {
        chassis_jump_mode->jump_mode = JUMP_STOP;
        stop_flag = 1;
				x_pos = chassis_move.chassis_KF.xhat.pData[0];
    }
    else if ((chassis_ctrl_data.jump_mode == 1) && chassis_jump_mode->last_jump_mode == JUMP_READY && chassis_jump_mode->length <= 0.17f && (Tof_data.dis <= 45 && Tof_data.dis >= 30))
    {
			if(second_jump_cnt == 0)
				second_jump_cnt = 1;
       chassis_jump_mode->jump_mode = JUMP_STRETCH;//Stretch leg
    }
    else if ((chassis_ctrl_data.jump_mode == 1) && chassis_jump_mode->last_jump_mode == JUMP_STRETCH && chassis_jump_mode->length >= 0.30f)
    {
        chassis_jump_mode->jump_mode = JUMP_SHRINK;//Shrink leg
    }
    else if ((chassis_ctrl_data.jump_mode == 1) && chassis_jump_mode->last_jump_mode == JUMP_SHRINK && chassis_jump_mode->length <= 0.16f)
    {
        chassis_jump_mode->jump_mode = JUMP_LANDING;//Jump-landing stage
    }
    else if ((chassis_ctrl_data.jump_mode == 1) && chassis_jump_mode->last_jump_mode == JUMP_LANDING && (chassis_jump_mode->L_supporting_force > 30.0f || chassis_jump_mode->R_supporting_force > 30.0f))
    {
        chassis_jump_mode->jump_mode = JUMP_STOP;
				x_pos = chassis_move.chassis_KF.xhat.pData[0];
				if(second_jump == 0)
				{
					second_jump_cnt = 0;
					stop_flag = 1;
				}
				else if(second_jump == 1)
				{
					v_set = -1.6f;
				}
    }
		else if ((chassis_ctrl_data.jump_mode == 1) && chassis_jump_mode->last_jump_mode == JUMP_STOP && second_jump_cnt >= 400 && second_jump == 1)//second_jump_cnt >= 320
		{
			  chassis_jump_mode->jump_mode = JUMP_STRETCH_2;
				second_jump_cnt = 0;
		}
		else if ((chassis_ctrl_data.jump_mode == 1) && chassis_jump_mode->last_jump_mode == JUMP_STRETCH_2 && chassis_jump_mode->length >= 0.24f)
    {
        chassis_jump_mode->jump_mode = JUMP_SHRINK_2;//Shrink leg
    }
		else if ((chassis_ctrl_data.jump_mode == 1) && chassis_jump_mode->last_jump_mode == JUMP_SHRINK_2 && chassis_jump_mode->length <= 0.12f)
    {
        chassis_jump_mode->jump_mode = JUMP_LANDING_2;//Jump-landing stage
    }
		else if ((chassis_ctrl_data.jump_mode == 1) && chassis_jump_mode->last_jump_mode == JUMP_LANDING_2 && (chassis_jump_mode->L_supporting_force > 30.0f || chassis_jump_mode->R_supporting_force > 30.0f))
    {
        chassis_jump_mode->jump_mode = JUMP_STOP;
        stop_flag = 1;
				x_pos = chassis_move.chassis_KF.xhat.pData[0];
    }

    chassis_jump_mode->last_jump_mode = chassis_jump_mode->jump_mode;
    last_s = (chassis_ctrl_data.jump_mode);
}

/**
  * @brief        Robot jump state machine parameter Settings
* @param[in]         chassis_move_t:"chassis_jump_mode".Chassis control struct
  * @retval         void
  */
void JumpModeCtrl(chassis_move_t *chassis_jump_mode)
{
    if (chassis_jump_mode->jump_mode == JUMP_STOP)
    {
				y_pos = ((float)(chassis_ctrl_data.length) / 100.0f);
				if(chassis_ctrl_data.LeapFlag == 0)
				{
					chassis_move.MaxSpeed = NORMAL_MAX_CHASSIS_SPEED_X;
				}
				else if(chassis_ctrl_data.LeapFlag != 0)	//飞坡
				{
					chassis_move.MaxSpeed = NORMAL_MAX_CHASSIS_SPEED_X;
					chassis_move.MaxSpeed = 3.0f;
				}
				//根据支持力判断离地状态
				if (chassis_jump_mode->L_supporting_force < 30.0f && chassis_jump_mode->R_supporting_force < 30.0f)
        {
           chassis_move.lqr_mode = LQR_LIFTOFF;
					if(chassis_move.lqr_mode_last == LQR_NORMAL) buffer_flag = 1;
        }
				else if (chassis_jump_mode->L_supporting_force < 30.0f && chassis_jump_mode->R_supporting_force >= 30.0f)
				{
					chassis_move.lqr_mode = LQR_LEFT_LIFTOFF;
					if(chassis_move.lqr_mode_last == LQR_NORMAL) buffer_flag = 3;
				}
				else if (chassis_jump_mode->L_supporting_force >= 30.0f && chassis_jump_mode->R_supporting_force < 30.0f)
				{
					chassis_move.lqr_mode = LQR_RIGHT_LIFTOFF;
					if(chassis_move.lqr_mode_last == LQR_NORMAL) buffer_flag = 4;
				}
				else if(chassis_jump_mode->L_supporting_force > 30.0f && chassis_jump_mode->R_supporting_force > 30.0f)
				{
					chassis_move.lqr_mode = LQR_NORMAL;
					
					if(chassis_jump_mode->length > 0.15f && (chassis_move.lqr_mode_last == LQR_LIFTOFF || chassis_move.lqr_mode_last == LQR_LEFT_LIFTOFF || chassis_move.lqr_mode_last == LQR_RIGHT_LIFTOFF)) buffer_flag = 2;
					else buffer_flag = 0;
				}
				if(buffer_flag == 1)	//离地
				{
					L_y_pos_speed_pid.kp = Y_POS_PID_KP;
					L_y_pos_speed_pid.kd = -300.0f;
					L_y_pos_speed_pid.ki = 0.0f;
					R_y_pos_speed_pid.kp = Y_POS_PID_KP;
					R_y_pos_speed_pid.kd = -300.0f;
					R_y_pos_speed_pid.ki = 0.0f;
					L_y_pos_speed_pid.max_out = Y_POS_PID_MAX_OUT;
					R_y_pos_speed_pid.max_out = Y_POS_PID_MAX_OUT;
				}
				else if(buffer_flag == 2)	//离地切换至正常
				{
					R_y_pos_speed_pid.kd = -300.0f;
					L_y_pos_speed_pid.kd = -300.0f;
					R_y_pos_speed_pid.kp =  600.0f;
					L_y_pos_speed_pid.kp =  600.0f;
					R_y_pos_speed_pid.ki =  0.0f;
					L_y_pos_speed_pid.ki =  0.0f;
					R_y_pos_speed_pid.max_out = 300.0f;
					L_y_pos_speed_pid.max_out = 300.0f;
				}
				else if(buffer_flag == 0)	//正常
				{
					L_y_pos_speed_pid.kp = Y_POS_PID_KP;
					L_y_pos_speed_pid.kd = -Y_POS_PID_KD;
					L_y_pos_speed_pid.ki = Y_POS_PID_KI;
					R_y_pos_speed_pid.kp = Y_POS_PID_KP;
					R_y_pos_speed_pid.kd = -Y_POS_PID_KD;
					R_y_pos_speed_pid.ki = Y_POS_PID_KI;
					L_y_pos_speed_pid.max_out = Y_POS_PID_MAX_OUT;
					R_y_pos_speed_pid.max_out = Y_POS_PID_MAX_OUT;
				}
				else if(buffer_flag == 3)	//左腿离地
				{
					L_y_pos_speed_pid.kp = Y_POS_PID_KP;
					L_y_pos_speed_pid.kd = -300.0f;
					L_y_pos_speed_pid.ki = 0.0f;
					R_y_pos_speed_pid.kp = Y_POS_PID_KP;
					R_y_pos_speed_pid.kd = -Y_POS_PID_KD;
					R_y_pos_speed_pid.ki = 0.0f;
					L_y_pos_speed_pid.max_out = Y_POS_PID_MAX_OUT;
					R_y_pos_speed_pid.max_out = Y_POS_PID_MAX_OUT;
				}
				else if(buffer_flag == 4)	//右腿离地
				{
					L_y_pos_speed_pid.kp = Y_POS_PID_KP;
					L_y_pos_speed_pid.kd = -Y_POS_PID_KD;
					L_y_pos_speed_pid.ki = 0.0f;
					R_y_pos_speed_pid.kp = Y_POS_PID_KP;
					R_y_pos_speed_pid.kd = -300.0f;
					R_y_pos_speed_pid.ki = 0.0f;
					L_y_pos_speed_pid.max_out = Y_POS_PID_MAX_OUT;
					R_y_pos_speed_pid.max_out = Y_POS_PID_MAX_OUT;
				}
				
				chassis_move.lqr_mode_last = chassis_move.lqr_mode;
    }
    else if (chassis_jump_mode->jump_mode == JUMP_CONSTANT)	//加速
    {
			
//				if(chassis_jump_mode->chassis_KF.xhat.pData[1] > 0.5f)
//					y_pos = 0.14f;
//			if(abs(motor_measure_gimbal[0].ecd - YAW_ECD_ZEROPOINT_FRONT) < 1000)
//			{
        v_set = -2.0f;	//助跑速度
				x_pos = chassis_move.chassis_KF.xhat.pData[0];
//			}
    }
    else if (chassis_jump_mode->jump_mode == JUMP_READY) //收腿
    {
        y_pos = 0.14f;
        speed_feedback_PID_clear(&L_y_pos_speed_pid);
        speed_feedback_PID_clear(&R_y_pos_speed_pid);
        L_y_pos_speed_pid.kp = 450.0f;
        L_y_pos_speed_pid.kd = -30.0f;
        L_y_pos_speed_pid.ki = 0.0f;
        R_y_pos_speed_pid.kp = 450.0f;
        R_y_pos_speed_pid.kd = -30.0f;
        R_y_pos_speed_pid.ki = 0.0f;

        R_y_pos_speed_pid.max_out = 150.0f;
        L_y_pos_speed_pid.max_out = 150.0f;

        L_thetal_pos = 0.0f;
				R_thetal_pos = 0.0f;
        //ready
        chassis_jump_mode->lqr_mode = LQR_NORMAL;
        v_set = -1.6f;
				x_pos = chassis_move.chassis_KF.xhat.pData[0];
        //x_pos -= chassis_ctrl_data.vx_set; //ready
    }
    else if (chassis_jump_mode->jump_mode == JUMP_STRETCH)	//起跳
    {
				v_set = chassis_move.chassis_KF.xhat.pData[1];
        y_pos = 0.34f;
        speed_feedback_PID_clear(&L_y_pos_speed_pid);
        speed_feedback_PID_clear(&R_y_pos_speed_pid);
        L_y_pos_speed_pid.kp = 1500.0f;//2600.0f
        L_y_pos_speed_pid.kd = -40.0f;
        L_y_pos_speed_pid.ki = 0.0f;
        R_y_pos_speed_pid.kp = 1500.0f;
        R_y_pos_speed_pid.kd = -40.0f;
        L_y_pos_speed_pid.ki = 0.0f;

        R_y_pos_speed_pid.max_out = 550.0f;//500.0f
        L_y_pos_speed_pid.max_out = 550.0f;

        //theta_pos= -chassis_move.psi;
        L_thetal_pos = 0.0f;
				R_thetal_pos = 0.0f;
			if(chassis_jump_mode->length < 0.3f)
        chassis_jump_mode->lqr_mode = LQR_NORMAL;    //stretch only  control theta
			else
				chassis_jump_mode->lqr_mode = LQR_LIFTOFF;
        x_pos = chassis_move.chassis_KF.xhat.pData[0];

    }
    else if (chassis_jump_mode->jump_mode == JUMP_SHRINK)	//收腿
    {
        y_pos = 0.14f;
        speed_feedback_PID_clear(&L_y_pos_speed_pid);
        speed_feedback_PID_clear(&R_y_pos_speed_pid);
        L_y_pos_speed_pid.kp = 1100.0f;
        L_y_pos_speed_pid.kd = -30.0f;
        L_y_pos_speed_pid.ki = 0.0f;
        R_y_pos_speed_pid.kp = 1100.0f;
        R_y_pos_speed_pid.kd = -30.0f;
        L_y_pos_speed_pid.ki = 0.0f;

        R_y_pos_speed_pid.max_out = 400.0f;
        L_y_pos_speed_pid.max_out = 400.0f;

        L_thetal_pos = 0.0f;
				R_thetal_pos = 0.0f;

        chassis_jump_mode->lqr_mode = LQR_theta_psi ;              //shrink control theta and psi

        x_pos = chassis_move.chassis_KF.xhat.pData[0];
    }
    else if (chassis_jump_mode->jump_mode == JUMP_LANDING)	//落地缓冲
    {
        y_pos = 0.20f;
        L_y_pos_speed_pid.kp = 900.0f;
        L_y_pos_speed_pid.kd = -75.0f;
        L_y_pos_speed_pid.ki = 0.0f;
        R_y_pos_speed_pid.kp = 900.0f;
        R_y_pos_speed_pid.kd = -75.0f;
        R_y_pos_speed_pid.ki = 0.0f;

        R_y_pos_speed_pid.max_out = 250.0f;
        L_y_pos_speed_pid.max_out = 250.0f;

        L_thetal_pos = 0.0f;
				R_thetal_pos = 0.0f;
        chassis_jump_mode->lqr_mode = LQR_theta_psi;     //landing only  control theta

//        x_pos=chassis_move.chassis_KF.xhat.pData[0]+0.15f;
        x_pos = chassis_move.chassis_KF.xhat.pData[0];
    }
		else if(chassis_jump_mode->jump_mode == JUMP_READY_2)
		{
				v_set = -1.6f;
        y_pos = 0.2f;
				x_pos = chassis_move.chassis_KF.xhat.pData[0];
				L_y_pos_speed_pid.kp = Y_POS_PID_KP;
				L_y_pos_speed_pid.kd = -Y_POS_PID_KD;
				L_y_pos_speed_pid.ki = Y_POS_PID_KI;
				R_y_pos_speed_pid.kp = Y_POS_PID_KP;
				R_y_pos_speed_pid.kd = -Y_POS_PID_KD;
				R_y_pos_speed_pid.ki = Y_POS_PID_KI;
				L_y_pos_speed_pid.max_out = Y_POS_PID_MAX_OUT;
				R_y_pos_speed_pid.max_out = Y_POS_PID_MAX_OUT;
				L_thetal_pos = 0.0f;
				R_thetal_pos = 0.0f;
				chassis_jump_mode->lqr_mode = LQR_NORMAL;
		}
		else if (chassis_jump_mode->jump_mode == JUMP_STRETCH_2)	//二次起跳
    {
				v_set = chassis_move.chassis_KF.xhat.pData[1];
        y_pos = 0.37f;
        speed_feedback_PID_clear(&L_y_pos_speed_pid);
        speed_feedback_PID_clear(&R_y_pos_speed_pid);
        L_y_pos_speed_pid.kp = 1800.0f;//2600.0f
        L_y_pos_speed_pid.kd = -70.0f;
        L_y_pos_speed_pid.ki = 0.0f;
        R_y_pos_speed_pid.kp = 1800.0f;
        R_y_pos_speed_pid.kd = -70.0f;
        L_y_pos_speed_pid.ki = 0.0f;

        R_y_pos_speed_pid.max_out = 550.0f;//500.0f
        L_y_pos_speed_pid.max_out = 550.0f;

        //theta_pos= -chassis_move.psi;
        L_thetal_pos = 0.0f;
				R_thetal_pos = 0.0f;
				if(chassis_jump_mode->length < 0.24f)
					chassis_jump_mode->lqr_mode = LQR_NORMAL;    //stretch only  control theta
				else
					chassis_jump_mode->lqr_mode = LQR_LIFTOFF;
        x_pos = chassis_move.chassis_KF.xhat.pData[0];

    }
    else if (chassis_jump_mode->jump_mode == JUMP_SHRINK_2)	//二次收腿
    {
        y_pos = 0.10f;
        speed_feedback_PID_clear(&L_y_pos_speed_pid);
        speed_feedback_PID_clear(&R_y_pos_speed_pid);
        L_y_pos_speed_pid.kp = 1100.0f;
        L_y_pos_speed_pid.kd = -35.0f;
        L_y_pos_speed_pid.ki = 0.0f;
        R_y_pos_speed_pid.kp = 1100.0f;
        R_y_pos_speed_pid.kd = -35.0f;
        L_y_pos_speed_pid.ki = 0.0f;

        R_y_pos_speed_pid.max_out = 400.0f;
        L_y_pos_speed_pid.max_out = 400.0f;

        L_thetal_pos = 0.0f;
				R_thetal_pos = 0.0f;

        chassis_jump_mode->lqr_mode = LQR_theta_psi ;              //shrink control theta and psi

        x_pos = chassis_move.chassis_KF.xhat.pData[0];
    }
    else if (chassis_jump_mode->jump_mode == JUMP_LANDING_2)	//落地缓冲
    {
        y_pos = 0.20f;
        L_y_pos_speed_pid.kp = 700.0f;
        L_y_pos_speed_pid.kd = -65.0f;
        L_y_pos_speed_pid.ki = 0.0f;
        R_y_pos_speed_pid.kp = 700.0f;
        R_y_pos_speed_pid.kd = -65.0f;
        R_y_pos_speed_pid.ki = 0.0f;

        R_y_pos_speed_pid.max_out = 250.0f;
        L_y_pos_speed_pid.max_out = 250.0f;

        L_thetal_pos = 0.0f;
				R_thetal_pos = 0.0f;
        chassis_jump_mode->lqr_mode = LQR_theta_psi;     //landing only  control theta

//              x_pos=chassis_move.chassis_KF.xhat.pData[0]+0.15f;

        x_pos = chassis_move.chassis_KF.xhat.pData[0];

    }
}


void LQRCalc(chassis_move_t *chassis_move_LQR, chassis_ctrl_t *chassis_ctrl_LQR)
{
		fp32 L_joint_x_torque=0,R_joint_x_torque=0;
//		fp32 L_wheel_x_torque = 0,R_wheel_x_torque = 0,L_wheel_yaw_torque = 0,R_wheel_yaw_torque = 0;//轮无关平衡力矩
		L_wheel_psi_torque=0, L_joint_psi_torque=0, R_wheel_psi_torque=0, R_joint_psi_torque=0;
//		fp32 L_joint_yaw_torque = 0,  R_joint_yaw_torque = 0;
		fp32 yaw_speed_limit;
		
		L_wheel_x_torque = 0;
		R_wheel_x_torque = 0;
		L_wheel_yaw_torque = 0;
		R_wheel_yaw_torque = 0;
		
		float angle_err = chassis_move_LQR->yaw - yaw_pos;
		if(angle_err > PI) yaw_pos += 2*PI;
		else if(angle_err < -PI) yaw_pos -= 2*PI;
		if(chassis_ctrl_LQR->chassis_follow_mode != CHASSIS_ROTATING)
		{
			yaw_speed_limit = 6.0f - fabs(chassis_move_LQR->chassis_KF.xhat.pData[1]) * 1.25f;
			abs_limit(&yaw_dot_pos, yaw_speed_limit);
		}
		float yaw_pos_error = chassis_move_LQR->yaw - yaw_pos;
//		if(fabs(chassis_move_LQR->yaw - yaw_pos) < 0.03f)
//			yaw_pos_error = 0.0f;
		float yaw_dot_pos_error = chassis_move_LQR->yaw_dot - yaw_dot_pos;
		float speed_error = chassis_move_LQR->chassis_KF.xhat.pData[1]-v_set;
		if(chassis_ctrl_data.LeapFlag != 0)//飞坡
			abs_limit(&speed_error, 1.0f);
		else
			abs_limit(&speed_error, 1.4f);	//阶跃程度
		if(chassis_ctrl_data.cap_unfreeze == 1)//按下c切换斜坡
			abs_limit(&speed_error, 0.7f);	
		if(cap.capacitance <= 0.20f && cap_flag == 0) //超电容量低自动切换斜坡
		{
			cap_flag = 1;	
		}
		else if(cap_flag == 1 && cap.capacitance > 0.40f)//20~40为缓冲区
			cap_flag = 0;
		if(cap_flag == 1)
			abs_limit(&speed_error, 0.7f);
		
		if(lost_count[CAN_SUPERCAP_CONTROLLER] > 10)
			abs_limit(&speed_error, 0.8f);
		
		abs_limit(&yaw_dot_pos_error, 1.0f);

		
		L_wheel_x_torque = -(K11*(chassis_move_LQR->chassis_KF.xhat.pData[0]-x_pos) + K12*speed_error);
		R_wheel_x_torque = -(K21*(chassis_move_LQR->chassis_KF.xhat.pData[0]-x_pos) + K22*speed_error);

		L_joint_x_torque = (K31*(chassis_move_LQR->chassis_KF.xhat.pData[0]-x_pos) + K32*speed_error);
		R_joint_x_torque = (K41*(chassis_move_LQR->chassis_KF.xhat.pData[0]-x_pos) + K42*speed_error);
	
		L_wheel_yaw_torque = -(K13*yaw_pos_error + K14*yaw_dot_pos_error);                                                                                  
		R_wheel_yaw_torque = -(K23*yaw_pos_error + K24*yaw_dot_pos_error);
	
		L_joint_yaw_torque = (K33*(chassis_move_LQR->yaw - yaw_pos) + K34*yaw_dot_pos_error);
		R_joint_yaw_torque = (K43*(chassis_move_LQR->yaw - yaw_pos) + K44*yaw_dot_pos_error);
			
		L_wheel_psi_torque = -(K15*(chassis_move_LQR->psi-psi_pos) + K16*chassis_move_LQR->psi_dot);
		R_wheel_psi_torque = -(K25*(chassis_move_LQR->psi-psi_pos) + K26*chassis_move_LQR->psi_dot);
		
		L_joint_psi_torque = (K35*(chassis_move_LQR->psi-psi_pos) + K36*chassis_move_LQR->psi_dot);
		R_joint_psi_torque = (K45*(chassis_move_LQR->psi-psi_pos) + K46*chassis_move_LQR->psi_dot);	
			
		L_wheel_thetal_torque = ((K17*(chassis_move_LQR->L_theta-L_thetal_pos) + K18*chassis_move_LQR->L_theta_dot) + (K19*(chassis_move_LQR->R_theta-R_thetal_pos) + K110*chassis_move_LQR->R_theta_dot));
		R_wheel_thetal_torque = ((K27*(chassis_move_LQR->L_theta-L_thetal_pos) + K28*(chassis_move_LQR->L_theta_dot)) + (K29*(chassis_move_LQR->R_theta-R_thetal_pos) + K210*chassis_move_LQR->R_theta_dot));
	
		L_joint_thetal_torque = -((K37*(chassis_move_LQR->L_theta-L_thetal_pos) + K38*chassis_move_LQR->L_theta_dot + K39*(chassis_move_LQR->R_theta-R_thetal_pos) + K310*chassis_move_LQR->R_theta_dot));
		R_joint_thetal_torque = -((K47*(chassis_move_LQR->L_theta-L_thetal_pos) + K48*chassis_move_LQR->L_theta_dot + K49*(chassis_move_LQR->R_theta-R_thetal_pos) + K410*chassis_move_LQR->R_theta_dot));
		
		
		if(chassis_move_LQR->chassis_safe == SAFE_BALANCE)
		{
			abs_limit(&L_joint_x_torque, 0.0f);
			abs_limit(&R_joint_x_torque, 0.0f);
			abs_limit(&L_wheel_yaw_torque, 2.0f);
			abs_limit(&R_wheel_yaw_torque, 2.0f);
			abs_limit(&L_joint_yaw_torque, 1.0f);
			abs_limit(&R_joint_yaw_torque, 1.0f);
			abs_limit(&L_joint_psi_torque, 0.0f);
			abs_limit(&R_joint_psi_torque, 0.0f);
			abs_limit(&L_joint_thetal_torque, 1.0f);
			abs_limit(&R_joint_thetal_torque, 1.0f);
		}
		
		
//		if(chassis_ctrl_LQR->chassis_follow_mode != CHASSIS_ROTATING)
//		{
//			abs_limit(&L_joint_yaw_torque, 2.5f);
//			abs_limit(&R_joint_yaw_torque, 2.5f);
//		}
		
		chassis_move_LQR->Twl =  L_wheel_x_torque + L_wheel_yaw_torque + L_wheel_thetal_torque + L_wheel_psi_torque;
		chassis_move_LQR->Twr =  R_wheel_x_torque + R_wheel_yaw_torque + R_wheel_thetal_torque + R_wheel_psi_torque;
				
    if (chassis_move_LQR->chassis_mode != CHASSIS_JOINT_POWER && chassis_move_LQR->chassis_mode != CHASSIS_SAVE)
    {
        chassis_move_LQR->Tbl = 0;
        chassis_move_LQR->Tbr = 0;
    }
    else
    {
        chassis_move_LQR->Tbl =  L_joint_x_torque + L_joint_psi_torque + L_joint_thetal_torque + L_joint_yaw_torque;
        chassis_move_LQR->Tbr =  R_joint_x_torque + R_joint_psi_torque + R_joint_thetal_torque + R_joint_yaw_torque;
    }
			
		
		ModelPredictCalc(&chassis_move_LQR->chassis_MP);

}

void Chassis_setmode(chassis_ctrl_t * chassis_ctrl_data)
{   
    float angle_err_1 = chassis_ctrl_data->dire_set -(YAW_ECD_ZEROPOINT_FRONT - motor_measure_gimbal[0].ecd) / 182.0416666666667f;
    if (angle_err_1 > 180) angle_err_1 -= 360;
    else if (angle_err_1 < -180) angle_err_1 += 360;

    float angle_err_2 = chassis_ctrl_data->dire_set -(YAW_ECD_ZEROPOINT_FRONT + 32768 - motor_measure_gimbal[0].ecd) / 182.0416666666667f;
    if (angle_err_2 > 180) angle_err_2 -= 360;
    else if (angle_err_2 < -180) angle_err_2 += 360;
		
		if (fabs(angle_err_2) < fabs(angle_err_1))
    {
        angle_err_1 = angle_err_2;
        chassis_ctrl_data->v_set = -chassis_ctrl_data->v_set;
    }
		chassis_ctrl_data->dire_err = angle_err_1;
		
		chassis_ctrl_data->last_chassis_follow_mode = chassis_ctrl_data->chassis_follow_mode;
		if(chassis_ctrl_data->v_set == 0 && chassis_ctrl_data->wz_set == 0)
		{
				chassis_ctrl_data->chassis_follow_mode = CHASSIS_STOP;
		}			
		else if (chassis_ctrl_data->wz_set != 0)    
		{
				chassis_ctrl_data->chassis_follow_mode = CHASSIS_ROTATING;
		}
		else chassis_ctrl_data->chassis_follow_mode = CHASSIS_MOVING;
		
		//小陀螺结束清除位移环
		if(chassis_ctrl_data->last_chassis_follow_mode == CHASSIS_ROTATING && chassis_ctrl_data->chassis_follow_mode != CHASSIS_ROTATING)
		{
			 x_pos = chassis_move.chassis_KF.xhat.pData[0];
		}

}

void Chassis_follow_gimbal(chassis_move_t *chassis_move_follow, chassis_ctrl_t * chassis_ctrl_data)
{
	
		if(fabs(chassis_ctrl_data->vy_set) >= 0.2 && chassis_move_follow->chassis_mode != CHASSIS_ZERO_FORCE)
		{					
				chassis_ctrl_data->chassis_side = 1;						
		}
		else if(chassis_ctrl_data->vx_set != 0)
		{
				chassis_ctrl_data->chassis_side = 0;
		}
		chassis_ctrl_data->chassis_side_last = chassis_ctrl_data->chassis_side;
		if (chassis_ctrl_data->chassis_follow_mode == CHASSIS_STOP)  //
    {
			   if (chassis_ctrl_data->chassis_side == 0)
        {
            float angle_err1 = (YAW_ECD_ZEROPOINT_FRONT - motor_measure_gimbal[0].ecd) / 182.0416666666667f;
            if (angle_err1 > 180)
            {
                angle_err1 -= 360;
            }
            else if (angle_err1 < -180)
            {
                angle_err1 += 360;
            }
            float angle_err2 =(YAW_ECD_ZEROPOINT_FRONT + 32768 - motor_measure_gimbal[0].ecd) / 182.0416666666667f;
            if (angle_err2 > 180)
            {
                angle_err2 -= 360;
            }
            else if (angle_err2 < -180)
            {
                angle_err2 += 360;
            }
            if (fabs(angle_err2) < fabs(angle_err1))
            {
                angle_err1 = angle_err2;
            }
            Speed_Feedback_PID_Calc(&yaw_speed_pid, angle_err1*ANGLE_TO_RAD, 0, chassis_move_follow->yaw_dot);
            yaw_dot_pos = yaw_speed_pid.out;
            if(fabs(yaw_dot_pos)>YAW_DOT_POS_DEADBAND)yaw_pos = chassis_move.yaw;

        }
        else if (chassis_ctrl_data->chassis_side == 1)
        {
            float angle_err1 = (YAW_ECD_ZEROPOINT_LEFT - motor_measure_gimbal[0].ecd) / 182.0416666666667f;
            if (angle_err1 > 180)
            {
                angle_err1 -= 360;
            }
            else if (angle_err1 < -180)
            {
                angle_err1 += 360;
            }
            float angle_err2 = (YAW_ECD_ZEROPOINT_LEFT + 32768 - motor_measure_gimbal[0].ecd) / 182.0416666666667f;

            if (angle_err2 > 180)
            {
                angle_err2 -= 360;
            }
            else if (angle_err2 < -180)
            {
                angle_err2 += 360;
            }
            if (fabs(angle_err2) < fabs(angle_err1))
            {
                angle_err1 = angle_err2;
            }
            Speed_Feedback_PID_Calc(&yaw_speed_pid, angle_err1*ANGLE_TO_RAD, 0, chassis_move_follow->yaw_dot);
            yaw_dot_pos = yaw_speed_pid.out;
            if(fabs(yaw_dot_pos)>YAW_DOT_POS_DEADBAND)yaw_pos = chassis_move.yaw;
        }
    }
    else if (chassis_ctrl_data->chassis_follow_mode == CHASSIS_MOVING)
    {
				Speed_Feedback_PID_Calc(&yaw_speed_pid, chassis_ctrl_data->dire_err*ANGLE_TO_RAD, 0, chassis_move_follow->yaw_dot);
				yaw_dot_pos = -yaw_speed_pid.out;
				if(fabs(yaw_dot_pos)>YAW_DOT_POS_DEADBAND)yaw_pos = chassis_move.yaw;
    }
	    else if (chassis_ctrl_data->chassis_follow_mode == CHASSIS_ROTATING)
    {
				yaw_pos = chassis_move.yaw;
				if(chassis_ctrl_data->v_set != 0)
				{
					rotate_cnt = 0;
					chassis_ctrl_data->wz_set *= 0.85f;
					chassis_ctrl_data->v_set *= 1.2f;
				}
				else if(chassis_ctrl_data->rotate_length_flag == 1)
				{
					rotate_cnt ++;
					if(rotate_cnt > 628)
						rotate_cnt = 0;
				}
				else
				{
					rotate_cnt = 0;
				}
				yaw_dot_pos = chassis_ctrl_data->wz_set;
				fp32 cosf32 = arm_cos_f32((chassis_ctrl_data->dire_err-100) * ANGLE_TO_RAD);
        chassis_ctrl_data->v_set *= cosf32;

    }
}

//MPC预测
void ModelPredictGetState(chassis_move_t* chassis_get_state, model_predict_t* mp_state)
{
	mp_state->StateNow[0] = -chassis_get_state->chassis_KF.xhat.pData[0];
	mp_state->StateNow[1] = -chassis_get_state->chassis_KF.xhat.pData[1];
	mp_state->StateNow[2] = chassis_get_state->yaw;
	mp_state->StateNow[3] = chassis_get_state->yaw_dot;
	mp_state->StateNow[4] = chassis_get_state->psi;
	mp_state->StateNow[5] = chassis_get_state->psi_dot;
	mp_state->StateNow[6] = -chassis_get_state->L_theta;
	mp_state->StateNow[7] = -chassis_get_state->L_theta_dot;
	mp_state->StateNow[8] = -chassis_get_state->R_theta;
	mp_state->StateNow[9] = -chassis_get_state->R_theta_dot;
	
	mp_state->expectNow[0] = -x_pos;
	mp_state->expectNow[1] = -v_set;
	mp_state->expectNow[2] = yaw_pos;
	mp_state->expectNow[3] = yaw_dot_pos+chassis_ctrl_data.wz_set;
	mp_state->expectNow[4] = psi_pos;
	mp_state->expectNow[5] = 0;
	mp_state->expectNow[6] = L_thetal_pos;
	mp_state->expectNow[7] = 0;
	mp_state->expectNow[8] = R_thetal_pos;
	mp_state->expectNow[9] = 0;
}




