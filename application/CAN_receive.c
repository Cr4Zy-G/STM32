#include "CAN_receive.h"
#include "chassis_task.h"
#include "bsp_laser.h"
#include "SelfCheck_Task.h"
#include "can.h"
#include "referee.h"
#include "dm_motor.h"

extern uint8_t dance_flag;
extern uint8_t second_jump;
fp32 wzset = 0.0f;
fp32 gimbal_angle = 0.0f;
fp32 sin_angle = 0.0f;

#define get_motor_measure(ptr, data)                                   	 \
    {                                                                   												\
        (ptr)->last_speed =  (ptr)->speed;          													  			\
        (ptr)->angle = ((data)[0] << 8 | (data)[1]);          												\
        (ptr)->speed = (int16_t)((data)[2] << 8 | (data)[3])* 0.1047f;      		\
        (ptr)->current = (int16_t)((data)[4] << 8 | (data)[5]) ;           \
        (ptr)->idle = (uint32_t)((data)[6] << 8 | (data)[7]);    \
    }

#define get_motor_measure_gimbal(ptr, data)                                    \
    {                                                                   \
        (ptr)->last_ecd = (ptr)->ecd;                                   \
        (ptr)->ecd = (uint16_t)((data)[0] << 8 | (data)[1]);            \
        (ptr)->speed_rpm = (uint16_t)((data)[2] << 8 | (data)[3]);      \
        (ptr)->given_current = (uint16_t)((data)[4] << 8 | (data)[5]);  \
        (ptr)->temperate = (data)[6];                                   \
    }
#define get_lk_measure(ptr, data)                                    \
    {                                                                   \
			  (ptr)->last_ecd = (uint16_t)(ptr)->ecd;                        \
			  (ptr)->temperate = (data)[1];                                   \
        (ptr)->given_current = (int16_t)((data)[3] << 8 | (data)[2]);  \
        (ptr)->speed_rpm = (int16_t)((data)[5] << 8 | (data)[4]);      \
        (ptr)->ecd = (uint16_t)((data)[7] << 8 | (data)[6]);            \
    }	
		
     
motor_measure_gimbal_t motor_measure_gimbal[2];
supercap_recv_t cap;
		
static CAN_TxHeaderTypeDef  motor_tx_message;
static uint8_t              motor_can_send_data[8];

static motor_measure_chassis_t motor_chassis[2];
chassis_ctrl_t chassis_ctrl_data;
nuc_ui_t nuc_ui;
extern uint8_t get_save;
extern uint8_t tan_flag;


float u8Arry2float(uint8_t *data)
{
    float fa = 0;
    uint8_t uc[4];

    uc[3] = data[0];
    uc[2] = data[1];
    uc[1] = data[2];
    uc[0] = data[3];

    memcpy(&fa, uc, 4);
    return fa;
}

void float2u8Arry(uint8_t *u8Arry, float *floatdata)
{
    uint8_t farray[4];
    *(float *)farray = *floatdata;
    u8Arry[3] = farray[0];
    u8Arry[2] = farray[1];
    u8Arry[1] = farray[2];
    u8Arry[0] = farray[3];
}

int16_t u8Arry2int16(uint8_t *data)
{
	int16_t idata = 0;
	uint8_t uc[2];
	
	uc[1] = data[0];
	uc[0] = data[1];
	
	memcpy(&idata, uc, 2);
	return idata;
}

void uint16tou8Array(uint8_t *u8Arry, uint16_t *uint16data)
{
	uint8_t intarray[2];
	*(uint16_t*)intarray = *uint16data;
	
	u8Arry[1] = intarray[0];
	u8Arry[0] = intarray[1];
}

/**
  * @brief          hal CAN fifo call back, receive motor data
  * @param[in]      hcan, the point to CAN handle
  * @retval         none
  */
/**
  * @brief          hal库CAN回调函数,接收电机数据
  * @param[in]      hcan:CAN句柄指针
  * @retval         none
  */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8];

    if(hcan == &hcan1)
    {
        HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data);

        switch (rx_header.StdId)
        {
					case 0x300:
					{
						lost_count[CAN_MCU_UP] = 0;
						
						chassis_ctrl_data.follow_gimbal		=	rx_data[0] & (0x01 << 0) ? 1 : 0;
						chassis_ctrl_data.StandFlag			=	rx_data[0] & (0x01 << 1) ? 1 : 0;
						chassis_ctrl_data.LeapFlag			=	rx_data[0] & (0x01 << 2) ? 1 : 0;
						chassis_ctrl_data.RotateFlag		=	rx_data[0] & (0x01 << 3) ? 1 : 0;
						chassis_ctrl_data.reset_flag		=	rx_data[0] & (0x01 << 4) ? 1 : 0;
						chassis_ctrl_data.tan_flag			=	rx_data[0] & (0x01 << 5) ? 1 :	rx_data[0] & (0x01 << 6) ? 2 : 0;
						chassis_ctrl_data.get_save			=	rx_data[0] & (0x01 << 7) ? 1 : 0;
						chassis_ctrl_data.mode				=	rx_data[1];
						
						chassis_ctrl_data.vx_set = u8Arry2int16(&rx_data[2]) * CHASSIS_VX_RC_SEN;
						chassis_ctrl_data.vy_set = -u8Arry2int16(rx_data + 4) * CHASSIS_VY_RC_SEN;
						//根据功率限制改变小陀螺转速（后续可通过键盘控制吃超电提高转速）
//						if(u8Arry2int16(rx_data + 6) != 0)
//							chassis_ctrl_data.dance_flag = 1;
//						else
							chassis_ctrl_data.dance_flag = 0;
//						gimbal_angle = (float)(motor_measure_gimbal[0].ecd - YAW_ECD_ZEROPOINT_BACK) / 65536.0f * 360.0f + 45.0f;
//						while(gimbal_angle > 90.0f)
//							gimbal_angle -= 180.0f;
//						while(gimbal_angle <= -90.0f)
//							gimbal_angle += 180.0f;
//						if(Robot_Status.chassis_power_limit >= 40.0f && Robot_Status.chassis_power_limit <= 125.0f)
//						{
////							chassis_ctrl_data.wz_set = 	u8Arry2int16(rx_data + 6) * CHASSIS_WZ_RC_SEN * (9.0f + 0.12f * (Robot_Status.chassis_power_limit - 45.0f));// + (chassis_ctrl_data.RotateFlag ? 5.0f : 0.0f);
//							if(u8Arry2int16(rx_data + 6) != 0)
//								chassis_ctrl_data.wz_set = 12.0f - arm_cos_f32(gimbal_angle * ANGLE_TO_RAD) * 5.0f;
//							else
//								chassis_ctrl_data.wz_set = 0.0f;
//							if(chassis_ctrl_data.RotateFlag)
//							{
//								chassis_ctrl_data.wz_set = 12.0f;
//								if(chassis_ctrl_data.rotate_length_flag)
//									chassis_ctrl_data.wz_set = 12.0f - arm_cos_f32(gimbal_angle * ANGLE_TO_RAD) * 5.0f;
//							}
//						}
//						else
//						{
//								chassis_ctrl_data.wz_set = 	u8Arry2int16(rx_data + 6) * CHASSIS_WZ_RC_SEN * 12.0f;// + (chassis_ctrl_data.RotateFlag ? 5.0f : 0.0f);
//							if(chassis_ctrl_data.RotateFlag)
//							{
//								chassis_ctrl_data.wz_set = 12.0f;
//								if(chassis_ctrl_data.rotate_length_flag)
//									chassis_ctrl_data.wz_set = 12.0f - arm_cos_f32(gimbal_angle * ANGLE_TO_RAD) * 5.0f;
//							}
//						}
						//根据超电容量进行限速
		//				if(cap.capacitance < 0.6f && cap.capacitance > 0.25f)
		//				{
		//					//容量为25%时速度期望值为原定40%
		//					chassis_ctrl_data.vx_set *= ((cap.capacitance - 0.25f) / 0.35f * 0.6f + 0.4f);
		//					chassis_ctrl_data.vy_set *= ((cap.capacitance - 0.25f) / 0.35f * 0.6f + 0.4f);
		//					chassis_ctrl_data.wz_set *= ((cap.capacitance - 0.25f) / 0.35f * 0.6f + 0.4f);
		//				}
		//				else 
		//					if(cap.capacitance <= 0.25f)
		//				{
		//					chassis_ctrl_data.vx_set = 0.0f;
		//					chassis_ctrl_data.vy_set = 0.0f;
		//					chassis_ctrl_data.wz_set = 0.0f;
		//				}
		//				if(lost_count[CAN_SUPERCAP_CONTROLLER] > 10)
		//					cap.capacitance = 0.5f;
						break;
            }
			case 0x301:
			{
				lost_count[CAN_MCU_UP] = 0;

				memcpy((uint8_t*)&chassis_ctrl_data.length,			rx_data		,		sizeof(uint8_t));
				memcpy((uint8_t*)&chassis_ctrl_data.jump_mode,	rx_data + 1,	sizeof(uint8_t));
				memcpy((uint8_t*)&nuc_ui.ui_start,							rx_data + 2,	sizeof(uint8_t));
				memcpy((uint8_t*)&nuc_ui.CHASSIS_V_KEY_SEN,			rx_data + 3,	sizeof(float));
				if(chassis_ctrl_data.jump_mode == 3)
				{
					chassis_ctrl_data.jump_mode = 1;
					second_jump = 1;
				}
				else
					second_jump = 0;			
				
				chassis_ctrl_data.lqr_switch			=	rx_data[7] & (0x01 << 0) ? 1 : 0;
				chassis_ctrl_data.cap_unfreeze		=	rx_data[7] & (0x01 << 1) ? 1 : 0;
				
				break;
			}
			case 0x302:
				lost_count[CAN_MCU_UP] = 0;
				
				memcpy((uint8_t*)&nuc_ui.gimbal_6020_INS_angle,						rx_data + 0,	sizeof(float));
				memcpy((uint8_t*)&nuc_ui.auto_aim,												rx_data + 4,	sizeof(uint8_t));
				memcpy((uint8_t*)&nuc_ui.autoaim_mode,										rx_data + 5,	sizeof(uint8_t));
				memcpy((uint8_t*)&chassis_ctrl_data.rotate_length_flag,		rx_data + 6,	sizeof(uint8_t));
				break;

			case 0x141:
			{
				lost_count[CAN_MG5010_GIMBAL_YAW] = 0;
				if(rx_data[1] != 0x00)
				get_lk_measure(&motor_measure_gimbal[0], rx_data);
				break;
			}
			case 0x130:
			{
				lost_count[CAN_SUPERCAP_CONTROLLER] = 0;
				cap.capacitance = (float)((uint16_t)rx_data[1] << 8 | rx_data[0]) / 32768.0f;
				cap.outputpower = (float)((uint16_t)rx_data[3] << 8 | rx_data[2]) / 100.0f;
				nuc_ui.supcap_capacitance = cap.capacitance;
				break;
			}
			case 0x140:
			{
				lost_count[CAN_SUPERCAP_CONTROLLER] = 0;
				cap.power_limit		=	(rx_data[0] | rx_data[1] << 8)/100.0f;
				cap.chassis_power	= 	(rx_data[2] | rx_data[3] << 8)/100.0f;
				cap.buffer_energy	=	(rx_data[4] | rx_data[5] << 8)/100.0f;
				break;
			}
						
            default:
            {
                break;
            }
        }
    }

    if(hcan == &hcan2)
    {
        HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data);

        switch (rx_header.StdId)
        {
            case CAN_8009P_M1_ID:
            case CAN_8009P_M2_ID:
						case CAN_8009P_M3_ID:
						case CAN_8009P_M4_ID:
            {
                static uint8_t i = 0;
                //get motor id
                i = rx_header.StdId - CAN_8009P_M1_ID;
                switch(i)
								{
									case 0:{DM_ExtractData(&chassis_move.Left_leg.motor_rx[1],rx_data);lost_count[CAN_DM8009P_CHASSIS_JOINT_1] = 0;break;}
									case 1:{DM_ExtractData(&chassis_move.Left_leg.motor_rx[0],rx_data);lost_count[CAN_DM8009P_CHASSIS_JOINT_2] = 0;break;}
									case 2:{DM_ExtractData(&chassis_move.Right_leg.motor_rx[1],rx_data);lost_count[CAN_DM8009P_CHASSIS_JOINT_3] = 0;break;}
									case 3:{DM_ExtractData(&chassis_move.Right_leg.motor_rx[0],rx_data);lost_count[CAN_DM8009P_CHASSIS_JOINT_4] = 0;break;}
								}
                break;
            }
						case CAN_3508_M1_ID:
						case CAN_3508_M2_ID:
						{
							static uint8_t j = 0;
							j = rx_header.StdId - CAN_3508_M1_ID;
							switch(j)
							{
								case 0:{lost_count[CAN_M3508_CHASSIS_WHEEL_1] = 0;break;}
								case 1:{lost_count[CAN_M3508_CHASSIS_WHEEL_2] = 0;break;}
							}
							get_motor_measure(&motor_chassis[j], rx_data);
							break;
						}


            default:
            {
                break;
            }
        }
    }
}


void CAN_cmd_chassis(int16_t motor1, int16_t motor2)
{
		if(motor1 > 16383) motor1 = 16383;
		else if(motor1 < -16384) motor1 = -16384;
		if(motor2 > 16383) motor2 = 16383;
		else if(motor2 < -16384) motor2 = -16384;
	
	uint32_t send_mail_box;
	motor_tx_message.StdId = 0x200;
	motor_tx_message.IDE = CAN_ID_STD;
	motor_tx_message.RTR = CAN_RTR_DATA;
	motor_tx_message.DLC = 0x08;
	motor_can_send_data[0] = motor1 >> 8;
	motor_can_send_data[1] = motor1;
	motor_can_send_data[2] = motor2 >> 8;
	motor_can_send_data[3] = motor2;
	motor_can_send_data[4] = 0;
	motor_can_send_data[5] = 0;
	motor_can_send_data[6] = 0;
	motor_can_send_data[7] = 0;
	
  HAL_CAN_AddTxMessage(&hcan2, &motor_tx_message, motor_can_send_data, &send_mail_box);
}

//广播模式
//void CAN_cmd_joint(int16_t send_data1,int16_t send_data2,int16_t send_data3,int16_t send_data4)
//{
//		if(send_data1 > MAX_SEND_CURRENT)  send_data1 = MAX_SEND_CURRENT;
//    if(send_data1 < -MAX_SEND_CURRENT) send_data1 = -MAX_SEND_CURRENT;
//		if(send_data2 > MAX_SEND_CURRENT)  send_data1 = MAX_SEND_CURRENT;
//    if(send_data2 < -MAX_SEND_CURRENT) send_data1 = -MAX_SEND_CURRENT;
//		if(send_data3 > MAX_SEND_CURRENT)  send_data1 = MAX_SEND_CURRENT;
//    if(send_data3 < -MAX_SEND_CURRENT) send_data1 = -MAX_SEND_CURRENT;
//		if(send_data4 > MAX_SEND_CURRENT)  send_data1 = MAX_SEND_CURRENT;
//    if(send_data4 < -MAX_SEND_CURRENT) send_data1 = -MAX_SEND_CURRENT;
//		
//		uint32_t send_mail_box;
//		motor_tx_message.DLC = 0x08;
//		motor_tx_message.IDE = CAN_ID_STD;
//		motor_tx_message.RTR = CAN_RTR_DATA;
//		motor_tx_message.StdId = 0x3FE;	//0x3FE对应id：1-4；0x4FE对应id：5-8
//		motor_tx_message.ExtId = 0x00;
//	
//		motor_can_send_data[0] = send_data1;
//		motor_can_send_data[1] = send_data1>>8;
//		motor_can_send_data[2] = send_data2;
//		motor_can_send_data[3] = send_data2>>8;
//		motor_can_send_data[4] = send_data3;
//		motor_can_send_data[5] = send_data3>>8;
//		motor_can_send_data[6] = send_data4;
//		motor_can_send_data[7] = send_data4>>8;
//	
//		HAL_CAN_AddTxMessage(&hcan2, &motor_tx_message, motor_can_send_data, &send_mail_box);
//}

//单电机
void CAN_cmd_joint(int16_t send_data1,int16_t send_data2,int16_t send_data3,int16_t send_data4)
{
	MIT_CtrlMotor(&hcan2,0x01,0,0,0,0,send_data1);
	MIT_CtrlMotor(&hcan2,0x02,0,0,0,0,send_data2);
	vTaskDelay(1);     
	MIT_CtrlMotor(&hcan2,0x03,0,0,0,0,send_data3);
	MIT_CtrlMotor(&hcan2,0x04,0,0,0,0,send_data4);
	vTaskDelay(1);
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

const motor_measure_chassis_t *get_chassis_motor_measure_point(uint8_t i)
{
    return &motor_chassis[(i & 0x01)];
}

void LK_ExtractData(joint_motor_recv* motor_r, uint8_t rx_data[8])
{
		
	motor_r->temperature = rx_data[1];
	motor_r->power = (rx_data[3] << 8) + rx_data[2];
	motor_r->speed = (rx_data[5] << 8) + rx_data[4];
	motor_r->encoder = ((rx_data[7] << 8) + rx_data[6]);
	motor_r->Pos = motor_r->encoder / 65535.0f * 360.0f * ANGLE_TO_RAD;
	float Pos_error=motor_r->Pos - motor_r->last_Pos;
	if(Pos_error > PI) motor_r->Pos -= 2*PI;
	else if(Pos_error < -PI) motor_r->Pos += 2*PI;
	motor_r->W = motor_r->speed / 6.0f * ANGLE_TO_RAD;
	motor_r->T = motor_r->power * 1.15625f / 62.5f;
	motor_r->last_Pos = motor_r->Pos;
}


