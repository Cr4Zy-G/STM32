#include "referee_usart_task.h"
#include "usart.h"
#include "crcs.h"
#include "fifo.h"
#include "protocol.h"
#include "referee.h"
#include "Chassis_Task.h"
#include "CAN_receive.h"
#include "arm_math.h"
#include "remote_control.h"
#include "ui.h"
#include "stdlib.h"
#include "CAN_receive.h"

uint8_t init;
uint32_t cap_angle;
float cap_target_angle;

extern chassis_move_t chassis_move;

uint8_t hero_reflag, hero_cnt;
uint8_t infantry_reflag, infantry_cnt;

enemy_hp_t enemy_hp;
enemy_hp_t enemy_hp_last;
void UI_task(void const* argument)
{
	while(1)
	{
		//nuc_ui.ui_start_flag = 1;
		if(nuc_ui.ui_start == 0)
			init = 0;
		if(nuc_ui.ui_start == 1 && init == 0)//nuc_ui.ui_start_flag == 1 && init == 0)//nuc_ui.ui_start_flag == 1 && init == 0
		{
			ui_self_id = Robot_Status.robot_id;
			vTaskDelay(100);
			
			_ui_init_g_CAP_0();
			vTaskDelay(100);
			_ui_init_g_SightBead_0();
			vTaskDelay(100);
			_ui_init_g_SightBead_1();
			vTaskDelay(100);
			_ui_init_g_Path_Line_0();
			vTaskDelay(100);
			_ui_init_g_PitchAngle_0();
			vTaskDelay(100);
			_ui_init_g_Bullet_0();
			vTaskDelay(100);
			_ui_init_g_update_0();
			vTaskDelay(100);
//			_ui_init_g_resurrection_0();
//			vTaskDelay(100);
//			_ui_init_g_resurrection_1();
//			vTaskDelay(100);
			
			init = 1;
		}
		else if(init == 1)
		{

			cap_target_angle = 125.0f - cap.capacitance * 70.0f;
			// --- 新增：缓动追逐 ---
			cap_angle += (cap_target_angle - cap_angle) * 0.5f;
			_ui_update_g_update_0(cap_angle, motor_measure_gimbal[0].ecd, nuc_ui.gimbal_6020_INS_angle, Projectile_Allowance.projectile_allowance_17mm, nuc_ui.CHASSIS_V_KEY_SEN, nuc_ui.autoaim_mode, nuc_ui.auto_aim, chassis_move.chassis_KF.xhat.pData[1]);
			
			vTaskDelay(50);
			
			if(nuc_ui.ui_start == 2)
			{
				
				init = 0;
			}
			
//			if(hero_reflag == 1) 
//			{
//				if(hero_cnt == 0)
//				{
//					_ui_init_g_resurrection_0();vTaskDelay(100);	
//				}
//				hero_cnt++;
//				if(hero_cnt > 50)
//				{
//					hero_cnt = 0;hero_reflag = 0;_ui_init_g_resurrection_0();vTaskDelay(100);	
//				}
//			}
//			
//			if(infantry_reflag == 1) 
//			{
//				if(infantry_cnt == 0)
//				{
//					_ui_init_g_resurrection_1();vTaskDelay(100);	
//				}
//				infantry_cnt++;
//				if(infantry_cnt > 50)
//				{
//					infantry_cnt = 0;infantry_reflag = 0;_ui_remove_g_resurrection_1();vTaskDelay(100);
//				}
//			}
			
			
		}
		if(enemy_hp_last.enemy_1_robot_hp == 0 && enemy_hp.enemy_1_robot_hp > 99)
		{
				hero_reflag = 1;
		}
		else hero_reflag = 0;
		if(enemy_hp_last.enemy_3_robot_hp == 0 && enemy_hp.enemy_3_robot_hp > 99 || enemy_hp_last.enemy_4_robot_hp == 0 && enemy_hp.enemy_4_robot_hp > 99)
		{
				infantry_reflag = 1;
		}
		enemy_hp_last = enemy_hp;
		
		if(Robot_Status.robot_id > 100)//蓝方
		{
			enemy_hp.enemy_1_robot_hp = Game_Robot_HP.red_1_robot_HP;
			enemy_hp.enemy_3_robot_hp = Game_Robot_HP.red_3_robot_HP;
			enemy_hp.enemy_4_robot_hp = Game_Robot_HP.red_4_robot_HP;
		}
		else
		{
			enemy_hp.enemy_1_robot_hp = Game_Robot_HP.blue_1_robot_HP;
			enemy_hp.enemy_3_robot_hp = Game_Robot_HP.blue_3_robot_HP;
			enemy_hp.enemy_4_robot_hp = Game_Robot_HP.blue_4_robot_HP;
		}

		
	}
}
