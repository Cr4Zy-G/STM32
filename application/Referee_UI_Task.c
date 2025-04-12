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
//Robot_ID_Blue_Infantry4
uint8_t ROBOT_ID_MYSELF = Robot_ID_Blue_Infantry4;


/* Private variables ---------------------------------------------------------*/
uint8_t Autoaim_Mode_last;
uint8_t Aimstatus_last;
uint8_t fricstate_last_ui;
uint8_t chassis_mode_last;
uint8_t chassis_follow_gimbal_changing_last;
uint8_t ui_refresh_flag = 0;
uint8_t leg_flag_last = 0;
uint8_t fric_state = 0;


//extern fp32 supcap_outputpower, supcap_capacitance;

extern uint8_t dial_mode;//mode:0 continue,1 single;
extern ext_game_robot_HP_t Game_Robot_HP;
//extern fp32 CHASSIS_V_KEY_SEN;
//extern chassis_receive_t chassis_receive;

//为适配底盘数据新添加变量
//extern motor_measure_gimbal_t motor_measure_gimbal[2];		//0为yaw轴电机数据
//extern supercap_recv_t cap;																//超电数据
//extern chassis_move_t chassis_move;												//底盘控制数据结构体
extern uint8_t  gimbal_can_send_data[16];									//原代码中底盘向云台发送数据，对应云台代码中的chassis_receive结构体
//extern chassis_ctrl_t chassis_ctrl_data;									//源代码中云台向底盘发送的数据
extern nuc_ui_t nuc_ui;

uint8_t bothurt_cnt = 0;
uint8_t rc_ctrl_last_ui = 0;
uint8_t length_ui = 0;
float capjindutiao = 0;
int32_t pitchangle = 0;
int32_t hurtangle = 2077;
fp32 CHASSIS_V_KEY_SEN_last;
fp32 CHASSIS_V_KEY_SEN = 1.0f;
uint8_t fric_state_ui = 0;
uint32_t ketaijie = 0;
uint8_t aim_distance_last = 0;
uint8_t aim_id_last = 0;
uint8_t chassis_safe_last = 0;

uint8_t init = 1;

void UI_task(void const* argument)
{
	while(1)
	{//
		if(nuc_ui.ui_start_flag)
		{
			nuc_ui.ui_start_flag = 0;
			vTaskDelay(100);
			init = 0;
			ui_self_id = Robot_Status.robot_id;
			_ui_init_default_aimmode_0();
			vTaskDelay(100);
			_ui_init_default_aimmode_1();
			vTaskDelay(100);
			_ui_init_default_aimmode_4();
			vTaskDelay(100);
			_ui_init_default_botstatus_0();
			vTaskDelay(100);
			_ui_init_default_botstatus_1();
			vTaskDelay(100);
			_ui_init_default_botstatus_2();
			vTaskDelay(100);
			_ui_init_default_botstatus_3();
			vTaskDelay(100);
			_ui_init_default_botstatus_4();
			vTaskDelay(100);
			_ui_init_default_botstatus_5();
			vTaskDelay(100);
			_ui_init_default_capstatus_0();
			vTaskDelay(100);
			_ui_init_default_capstatus_1();
			vTaskDelay(100);
			_ui_init_default_gamestatus_0();
			vTaskDelay(100);
			_ui_init_default_gamestatus_1();
			vTaskDelay(100);
			_ui_init_default_gamestatus_2();
			vTaskDelay(100);
			_ui_init_default_gamestatus_3();
			vTaskDelay(100);
			_ui_init_default_gamestatus_4();
			vTaskDelay(100);
			_ui_init_default_shootstatus_0();
			vTaskDelay(100);
			_ui_init_default_shootstatus_1();
			vTaskDelay(100);
			_ui_init_default_shootstatus_2();
			vTaskDelay(100);
			_ui_init_default_AIM_SHOW_0();
			vTaskDelay(100);
			_ui_init_default_aimmode_2();
			vTaskDelay(100);
		}
		else
		{
//			if(abs(m3508_measure[0].speed_rpm) > 1000 && abs(m3508_measure[1].speed_rpm) > 1000)
//			{
//				fric_state_ui = 1;
//			}
//			else fric_state_ui = 0;
			fric_state = fric_state_ui = nuc_ui.fric_state_ui;

			if(((Aimstatus_last != nuc_ui.success && (abs(rc_ctrl.rc.ch[4]) >100 || rc_ctrl.mouse.press_r)) || fricstate_last_ui != fric_state_ui) || ui_refresh_flag == 0)
			{
				_ui_update_default_shootstatus_2(nuc_ui.success, fric_state);
				vTaskDelay(100);
			}
			if((Autoaim_Mode_last != nuc_ui.Autoaim_Config) || ui_refresh_flag == 1)
			{
				_ui_update_default_aimmode_4(nuc_ui.Autoaim_Config);
				vTaskDelay(100);
			}
			if(aim_distance_last !=  nuc_ui.distance || aim_id_last != nuc_ui.target_number || ui_refresh_flag == 2)
			{
				_ui_update_default_AIM_SHOW_0(nuc_ui.target_number,nuc_ui.distance);
				vTaskDelay(100);
			}
			if(chassis_mode_last != chassis_ctrl_data.mode || ui_refresh_flag == 3)
			{
				_ui_update_default_botstatus_5(chassis_ctrl_data.mode);
				vTaskDelay(100);
			}
			if(chassis_follow_gimbal_changing_last != chassis_ctrl_data.follow_gimbal || ui_refresh_flag == 4)
			{
				_ui_update_default_gamestatus_3(chassis_ctrl_data.follow_gimbal);
				vTaskDelay(100);
			}
			if(gimbal_can_send_data[5] != chassis_safe_last || leg_flag_last != gimbal_can_send_data[6] || ui_refresh_flag == 5)
			{
				if(gimbal_can_send_data[5] == 1) _ui_update_default_aimmode_2(1);
				else if(gimbal_can_send_data[6] == 1) _ui_update_default_aimmode_2(2);
				else _ui_update_default_aimmode_2(0);
				vTaskDelay(100);
			}
			if(Hurt_Data.HP_deduction_reason == 0x00 && Hurt_Data.armor_id == 0x00 && bothurt_cnt < 10)
			{
				hurtangle = (int)((float)(motor_measure_gimbal[0].ecd - YAW_ECD_ZEROPOINT_FRONT)/65536.0f * 360);	//改为底盘获取的yaw电机数据和编码器零点
				bothurt_cnt ++;
			}
			else if(Hurt_Data.HP_deduction_reason == 0x00 && Hurt_Data.armor_id == 0x01 && bothurt_cnt < 10)
			{
				hurtangle = (int)((float)(motor_measure_gimbal[0].ecd - YAW_ECD_ZEROPOINT_FRONT -32768)/65536.0f * 360);  //改为底盘获取的yaw电机数据和编码器零点
				bothurt_cnt ++;
			}
			else 
			{
				bothurt_cnt = 0;
				Hurt_Data.HP_deduction_reason = 0x01;
				hurtangle = 2077;
			}
			//上下板
			if((rc_ctrl.key.v & KEY_PRESSED_OFFSET_F) && (rc_ctrl.key.v & KEY_PRESSED_OFFSET_CTRL) && ketaijie ==0)
			{
				ketaijie = 1;
				_ui_init_default_ketaijie_0();
				vTaskDelay(100);
			}
			else if(ketaijie > 0 && ketaijie < 50)
			{
				ketaijie++;
			}
			else if(ketaijie > 49)
			{
				ketaijie = 0;
				_ui_remove_default_ketaijie_0();
				vTaskDelay(100);
			}
			_ui_update_default_gamestatus_4(hurtangle,nuc_ui.supcap_capacitance,motor_measure_gimbal[0].ecd * 1000,nuc_ui.CHASSIS_V_KEY_SEN,chassis_move.xb_dot);//supcap_capacitance
			Autoaim_Mode_last = nuc_ui.Autoaim_Config;
			Aimstatus_last = nuc_ui.success;
			fricstate_last_ui = fric_state_ui;
			chassis_mode_last = chassis_ctrl_data.mode;
			chassis_follow_gimbal_changing_last = chassis_ctrl_data.follow_gimbal;
			aim_distance_last = nuc_ui.distance;
			aim_id_last = nuc_ui.target_number;
			chassis_safe_last = gimbal_can_send_data[5];
			ui_refresh_flag++;
			if(ui_refresh_flag>5) ui_refresh_flag = 0;
			leg_flag_last = gimbal_can_send_data[6];
		}
		//+1+1
		rc_ctrl_last_ui = rc_ctrl.rc.s[1];
		vTaskDelay(100);
	}
}
