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
float i8;
float normalized;
void UI_task(void const* argument)
{
	while(1)
	{
		//nuc_ui.ui_start_flag = 1;
		if(nuc_ui.ui_start_flag == 0)
			init = 0;
		if(nuc_ui.ui_start_flag == 1 && init == 0)//nuc_ui.ui_start_flag == 1 && init == 0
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
			init = 1;
		}
		else if(init == 1)
		{
			//自
				
			
			
			
			//cap_angle = 55 + (1 - cap.capacitance/ 1.02f) * 70.0f;
			normalized = cap.capacitance;
			if (normalized > 1.0f) normalized = 1.0f;
			if (normalized < 0.0f) normalized = 0.0f;
			float cap_target_angle = 125.0f - normalized * 70.0f;
			// --- 新增：缓动追逐 ---
			float smoothing = 0.5f;  // 调这个值，0.1f比较柔和
			cap_angle += (cap_target_angle - cap_angle) * smoothing;
			i8 = normalized;
			_ui_update_g_update_0(cap_target_angle, motor_measure_gimbal[0].ecd, nuc_ui.gimbal_6020_INS_angle, Projectile_Allowance.projectile_allowance_17mm, nuc_ui.CHASSIS_V_KEY_SEN, nuc_ui.Autoaim_Config);
			
			vTaskDelay(100);
		}
		
	}
}
