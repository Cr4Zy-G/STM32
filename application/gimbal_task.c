#include "main.h"
#include "gimbal_task.h"
#include "chassis_task.h"
#include "INS_task.h"
#include "Referee.h"
#include "can.h"
#include "SelfCheck_Task.h"

CAN_TxHeaderTypeDef  gimbal_tx_message;
chassis_tx_data_t 	chassis_tx_data;
uint8_t gimbal_can_send_data[8];
uint8_t enemy_i;
uint8_t attacked_cnt = 0;			//被击计时
uint16_t last_HP;
uint8_t abc = 0;
extern uint8_t stop_flag;
void gimbal_task(void const* argument)
{
	uint8_t i;
	while(1)
	{
		for(i = 0; i < 7; i++ )
		{
			GimCanTran(0x400 + i);
			vTaskDelay(1);
		}
		CapacitanceCanTransmit();
		vTaskDelay(1);
	}
	
}

void GimCanTran(uint16_t can_id)
{
	uint32_t send_mail_box;
	GimCanUpdate(can_id);
	gimbal_tx_message.StdId = can_id;
	gimbal_tx_message.IDE = CAN_ID_STD;
	gimbal_tx_message.RTR = CAN_RTR_DATA;
	gimbal_tx_message.DLC = 0x08;
	HAL_CAN_AddTxMessage(&hcan1, &gimbal_tx_message, gimbal_can_send_data, &send_mail_box);

}
	
void GimCanUpdate(uint16_t can_id)
{
	chassis_tx_data.chassis_accel = get_accel_data_point();
	chassis_tx_data.chassis_gyro = get_gyro_data_point();
	switch(can_id)
	{
		case 0x400:
			if(Robot_Status.current_HP + 2 < last_HP && Hurt_Data.HP_deduction_reason == 0)			//生命值损失大于2且为弹丸伤害时触发
			{
				attacked_cnt = 140;
			}
			else
			{
				if(attacked_cnt > 0)
					attacked_cnt--;
			}
		

			chassis_tx_data.stage_remain_time = Game_Status.stage_remain_time;
			chassis_tx_data.if_attacked = ((attacked_cnt > 0) << 7) | Hurt_Data.armor_id;
			chassis_tx_data.shooter_barrel_heat_limit = Robot_Status.shooter_barrel_heat_limit;
			chassis_tx_data.shooter_barrel_cooling_value = Robot_Status.shooter_barrel_cooling_value;
			memcpy(gimbal_can_send_data + 0,	(uint8_t*)&chassis_tx_data.if_attacked,										sizeof(uint8_t));
			memcpy(gimbal_can_send_data + 1,	(uint8_t*)&chassis_tx_data.stage_remain_time,							sizeof(uint16_t));
			memcpy(gimbal_can_send_data + 3,	(uint8_t*)&chassis_tx_data.shooter_barrel_heat_limit,			sizeof(uint16_t));
			memcpy(gimbal_can_send_data + 5,	(uint8_t*)&chassis_tx_data.shooter_barrel_cooling_value,	sizeof(uint16_t));
			
			last_HP = Robot_Status.current_HP;
			break;
		case 0x401:
			memcpy(gimbal_can_send_data + 0,	(uint8_t*)&chassis_tx_data.chassis_accel[0],			sizeof(float));
			memcpy(gimbal_can_send_data + 4,	(uint8_t*)&chassis_tx_data.chassis_accel[1],			sizeof(float));
			break;
		case 0x402:
			memcpy(gimbal_can_send_data + 0,	(uint8_t*)&chassis_tx_data.chassis_accel[2],			sizeof(float));
			memcpy(gimbal_can_send_data + 4,	(uint8_t*)&chassis_tx_data.chassis_gyro[0],				sizeof(float));
			break;
		case 0x403:
			memcpy(gimbal_can_send_data + 0,	(uint8_t*)&chassis_tx_data.chassis_gyro[1],				sizeof(float));
			memcpy(gimbal_can_send_data + 4,	(uint8_t*)&chassis_tx_data.chassis_gyro[2],				sizeof(float));
			break;
		case 0x404:
			chassis_tx_data.self_x = Robot_Pos.x;
			chassis_tx_data.self_y = Robot_Pos.y;
			memcpy(gimbal_can_send_data + 0,	(uint8_t*)&chassis_tx_data.self_x,								sizeof(float));
			memcpy(gimbal_can_send_data + 4,	(uint8_t*)&chassis_tx_data.self_y,								sizeof(float));
			break;
		case 0x405:
			chassis_tx_data.self_angle = Robot_Pos.angle;
			memcpy(gimbal_can_send_data + 0,	(uint8_t*)&chassis_tx_data.self_angle,						sizeof(float));
		
			if(stop_flag == 1)
				abc = 1;
			gimbal_can_send_data[4] = stop_flag;
			gimbal_can_send_data[5] = Game_Status.game_progress;
			break;
		case 0x406:
			if(Robot_Status.robot_id < 100)//红方
			{
				chassis_tx_data.enemy_state[0].id = Robot_ID_Blue_Hero;
				chassis_tx_data.enemy_state[0].hp = Game_Robot_HP.blue_1_robot_HP;		
				chassis_tx_data.enemy_state[0].position_x = Map_Robot_Data.hero_position_x;
				chassis_tx_data.enemy_state[0].position_y = Map_Robot_Data.hero_position_y;
				chassis_tx_data.enemy_state[1].id = Robot_ID_Blue_Engineer;
				chassis_tx_data.enemy_state[1].hp = Game_Robot_HP.blue_2_robot_HP;	
				chassis_tx_data.enemy_state[1].position_x = Map_Robot_Data.engineer_position_x;
				chassis_tx_data.enemy_state[1].position_y = Map_Robot_Data.engineer_position_y;
				chassis_tx_data.enemy_state[2].id = Robot_ID_Blue_Infantry3;
				chassis_tx_data.enemy_state[2].hp = Game_Robot_HP.blue_3_robot_HP;	
				chassis_tx_data.enemy_state[2].position_x = Map_Robot_Data.infantry_3_position_x;
				chassis_tx_data.enemy_state[2].position_y = Map_Robot_Data.infantry_3_position_y;
				chassis_tx_data.enemy_state[3].id = Robot_ID_Blue_Infantry4;
				chassis_tx_data.enemy_state[3].hp = Game_Robot_HP.blue_4_robot_HP;	
				chassis_tx_data.enemy_state[3].position_x = Map_Robot_Data.infantry_4_position_x;
				chassis_tx_data.enemy_state[3].position_y = Map_Robot_Data.infantry_4_position_y;
				chassis_tx_data.enemy_state[4].id = Robot_ID_Blue_Sentry;
				chassis_tx_data.enemy_state[4].hp = Game_Robot_HP.blue_7_robot_HP;
				chassis_tx_data.enemy_state[4].position_x = Map_Robot_Data.sentry_position_x;
				chassis_tx_data.enemy_state[4].position_y = Map_Robot_Data.sentry_position_y;
			}
			else//蓝方
			{
				chassis_tx_data.enemy_state[0].id = Robot_ID_Red_Hero;
				chassis_tx_data.enemy_state[0].hp = Game_Robot_HP.red_1_robot_HP;		
				chassis_tx_data.enemy_state[0].position_x = Map_Robot_Data.hero_position_x;
				chassis_tx_data.enemy_state[0].position_y = Map_Robot_Data.hero_position_y;
				chassis_tx_data.enemy_state[1].id = Robot_ID_Red_Engineer;
				chassis_tx_data.enemy_state[1].hp = Game_Robot_HP.red_2_robot_HP;	
				chassis_tx_data.enemy_state[1].position_x = Map_Robot_Data.engineer_position_x;
				chassis_tx_data.enemy_state[1].position_y = Map_Robot_Data.engineer_position_y;
				chassis_tx_data.enemy_state[2].id = Robot_ID_Red_Infantry3;
				chassis_tx_data.enemy_state[2].hp = Game_Robot_HP.red_3_robot_HP;	
				chassis_tx_data.enemy_state[2].position_x = Map_Robot_Data.infantry_3_position_x;
				chassis_tx_data.enemy_state[2].position_y = Map_Robot_Data.infantry_3_position_y;
				chassis_tx_data.enemy_state[3].id = Robot_ID_Red_Infantry4;
				chassis_tx_data.enemy_state[3].hp = Game_Robot_HP.red_4_robot_HP;	
				chassis_tx_data.enemy_state[3].position_x = Map_Robot_Data.infantry_4_position_x;
				chassis_tx_data.enemy_state[3].position_y = Map_Robot_Data.infantry_4_position_y;
				chassis_tx_data.enemy_state[4].id = Robot_ID_Red_Sentry;
				chassis_tx_data.enemy_state[4].hp = Game_Robot_HP.red_7_robot_HP;
				chassis_tx_data.enemy_state[4].position_x = Map_Robot_Data.sentry_position_x;
				chassis_tx_data.enemy_state[4].position_y = Map_Robot_Data.sentry_position_y;
			}
			chassis_tx_data.robot_id = Robot_Status.robot_id;
			memcpy(gimbal_can_send_data,			(uint8_t*)&chassis_tx_data.enemy_state[enemy_i].id,					sizeof(uint8_t));
			memcpy(gimbal_can_send_data + 1,	(uint8_t*)&chassis_tx_data.enemy_state[enemy_i].hp,					sizeof(uint16_t));
			memcpy(gimbal_can_send_data + 3,	(uint8_t*)&chassis_tx_data.enemy_state[enemy_i].position_x,	sizeof(uint16_t));
			memcpy(gimbal_can_send_data + 5,	(uint8_t*)&chassis_tx_data.enemy_state[enemy_i].position_y,	sizeof(uint16_t));
			memcpy(gimbal_can_send_data + 7,	(uint8_t*)&chassis_tx_data.robot_id,												sizeof(uint8_t));
			enemy_i++;if(enemy_i > 4) enemy_i = 0;
			break;
		default:
			break;
	}	
}


void CapacitanceCanTransmit(void)
{
	CAN_TxHeaderTypeDef Capacitance_TxdHeader;
	uint8_t Capacitance_Given[8];
	uint32_t send_mail_box;
	uint16_t power_send =  Robot_Status.chassis_power_limit - 7;
	
	Capacitance_TxdHeader.StdId = 0x140;
	Capacitance_TxdHeader.IDE = CAN_ID_STD;
	Capacitance_TxdHeader.RTR = CAN_RTR_DATA;
	Capacitance_TxdHeader.DLC = 0x08;
	Capacitance_Given[0] = (power_send * 100) >> 0;
	Capacitance_Given[1] = (power_send * 100) >> 8;
	//Capacitance_Given[2] = (int16_t)(cap.outputpower * 100) >> 0;
	//Capacitance_Given[3] = (int16_t)(cap.outputpower * 100) >> 8;
	Capacitance_Given[4] = Power_Heat_Data.buffer_energy * 100 >> 0;
	Capacitance_Given[5] = Power_Heat_Data.buffer_energy * 100 >> 8;
	HAL_CAN_AddTxMessage(&hcan1, &Capacitance_TxdHeader, Capacitance_Given, &send_mail_box);
}
