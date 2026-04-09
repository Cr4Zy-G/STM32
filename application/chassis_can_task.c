#include "chassis_can_task.h"
#include "cmsis_os.h"
#include "can.h"
#include <string.h>
#include "dm_motor.h"

#define SAFE_Torque	2.0f
#define MAX_SEND_Torque 30.0f

//功率
extern fp32 Ppre,Perr,get_power,Pmax,Ppre0,Ppre1;
extern fp32 ct;
extern fp32 c10, c20;
extern fp32 c11, c21;
extern fp32 I0,I1, w0,w1, T0,T1;
extern fp32 a0,a1, b0,b1, c0,c1, Icmd0,Icmd1;

extern fp32 L_wheel_x_torque, R_wheel_x_torque, L_wheel_yaw_torque, R_wheel_yaw_torque;//轮无关平衡力矩

uint16_t send_cnt = 0;	//can发送延时
uint8_t send_flag = 0;	//发送数据标志，0发轮毂，1发关节12，2发关节34
uint8_t shrink_flag = 0;	//joint_stop模式下先缓冲后收腿切换标志位,0缓冲1收腿

//void chassis_can_task(void const *pvParameters)
//{
//    vTaskDelay(CHASSIS_TASK_INIT_TIME);
//		while(1)
//		{
//			if(send_cnt < 1)
//				send_cnt ++;
//      ChassisMotoSend(&chassis_move);
//      vTaskDelay(1);  //Chassis control frequency is 1kHz
//		}
//}

/**
  * @brief        Joint motor torque value USART sending
* @param[in]         chassis_move_t:"chassis_move".Chassis control struct
  * @retval         void
  */
void ChassisMotoSend(chassis_move_t *chassis_move)
{
//	CAN_cmd_joint(give_ele[0],give_ele[1],give_ele[2],give_ele[3]);
		//电机反馈失能信号时发送使能指令，同时避免系统尝试发送底盘控制信号导致can2丢包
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

void CAN_cmd_joint_1(float send_data1,float send_data2)
{
	MIT_CtrlMotor(&hcan2,0x01,0,0,0,0,send_data1);
	MIT_CtrlMotor(&hcan2,0x02,0,0,0,0,send_data2);
}

void CAN_cmd_joint_2(float send_data3,float send_data4)
{
	MIT_CtrlMotor(&hcan2,0x03,0,0,0,0,send_data3);
	MIT_CtrlMotor(&hcan2,0x04,0,0,0,0,send_data4);
}

//void CAN_cmd_joint_1(float send_data1,float send_data2)
//{
//	MIT_CtrlMotor(&hcan2,0x01,0,0,0,0,float_to_uint(send_data1, MAX_SEND_Torque, MAX_SEND_Torque, 12));
//	MIT_CtrlMotor(&hcan2,0x02,0,0,0,0,float_to_uint(send_data2, MAX_SEND_Torque, MAX_SEND_Torque, 12));
//}

//void CAN_cmd_joint_2(float send_data3,float send_data4)
//{
//	MIT_CtrlMotor(&hcan2,0x03,0,0,0,0,float_to_uint(send_data3, MAX_SEND_Torque, MAX_SEND_Torque, 12));
//	MIT_CtrlMotor(&hcan2,0x04,0,0,0,0,float_to_uint(send_data4, MAX_SEND_Torque, MAX_SEND_Torque, 12));
//}

