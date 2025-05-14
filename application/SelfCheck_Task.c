#include "SelfCheck_Task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "bsp_buzzer.h"
#include "bsp_adc.h"
#include "chassis_task.h"

//device_state_flag为16位整型，其中的各个二进制位均表示对应外设的状态，1表示通信正常，0表示通信异常
uint16_t device_state_flag = 0x0000;
//lost_timeout的各个字节为对应外设通信断联计数值，达到DEVICE_TIMEOUT_LIMIT时便认为其出现异常
uint8_t lost_count[16] = {DEVICE_TIMEOUT_LIMIT};

//电池电压
fp32 voltage = 0.0f;
//蜂鸣器计数器
uint16_t warning_cnt = 0;

void SelfCheck_Task(void const* argument)
{
		vTaskDelay(100);
		
		while(1)
		{
				High_Temperture_Warning();
//				Low_Voltage_Warning();
				Device_State_Update();
				LED_State_Update();
				vTaskDelay(99);					//考虑到其它代码消耗的时钟周期
		}
}

/**
  * @brief				读取外设状态（函数版本）
	* @param[in]		id:外设编号
	* @retval				device_state:外设状态，1表示通信正常，0表示通信异常
  */
device_state Device_State_Read(device_id id)
{
		return ((device_state_flag & (1 << (id))) ? DEVICE_NORMAL : DEVICE_DISORDER);
}

/**
  * @brief				外设状态更新
	* @param				none
  * @retval				none
  */
void Device_State_Update(void)
{
		static uint8_t i;
	
		for(i = 0; i < 16; i++)
		{
				if(lost_count[i] < DEVICE_TIMEOUT_LIMIT)
				{
						device_state_flag |= (1 << i);
						lost_count[i]++;
				}
				else
						device_state_flag &= ~(1 << i);
		}
}

/**
  * @brief				低电压报警
	* @param				none
  * @retval				none
  */
void Low_Voltage_Warning(void)
{
	voltage = get_battery_voltage();
	if(voltage < 21.0f)
	{
		warning_cnt++;
		if(warning_cnt > 5)
		{
			SetBuzzerFrequence(1046);
			if(warning_cnt > 10)
				warning_cnt = 0;
		}
		else
			buzzer_off();
	}
	else
	{
		buzzer_off();
		warning_cnt = 0;
	}
}

/**
  * @brief			  关节电机过热预警
	* @param				none
  * @retval				none
  */
void High_Temperture_Warning(void)
{
	if(chassis_move.Left_leg.motor_rx[0].temperature > 80.0f || chassis_move.Left_leg.motor_rx[1].temperature > 80.0f || chassis_move.Right_leg.motor_rx[0].temperature > 80.0f || chassis_move.Right_leg.motor_rx[1].temperature > 80.0f)
	{
		warning_cnt++;
		if(warning_cnt > 5)
		{
			SetBuzzerFrequence(1046);
			if(warning_cnt > 10)
				warning_cnt = 0;
		}
		else
			buzzer_off();
	}
	else
	{
		buzzer_off();
		warning_cnt = 0;
	}
}

/**
  * @brief				三色LED状态更新
	* @param				none
  * @retval				none
  */
void LED_State_Update(void)
{
		static uint8_t time = 0;
		uint8_t red_state = 0, green_state = 0, blue_state = 0;		//0：熄灭，1~4：闪烁:1~4次，5：常亮

		//红灯状态设置
		if(__DEVICE_STATE_READ(CAN_MCU_UP) == DEVICE_DISORDER)
			red_state = 5;
		else if(__DEVICE_STATE_READ(UART_REFEREE) == DEVICE_DISORDER)
			red_state = 4;
		else if(__DEVICE_STATE_READ(CAN_SUPERCAP_CONTROLLER) == DEVICE_DISORDER)
			red_state = 3;
		else
			red_state = 0;
		
		//绿灯状态设置
		if(__DEVICE_STATE_READ(CAN_MG5010_GIMBAL_YAW) == DEVICE_DISORDER)
			green_state = 0;
		else if(__DEVICE_STATE_READ(CAN_M3508_CHASSIS_WHEEL_1) == DEVICE_DISORDER || __DEVICE_STATE_READ(CAN_M3508_CHASSIS_WHEEL_2) == DEVICE_DISORDER)
			green_state = 4;
		else if(__DEVICE_STATE_READ(CAN_DM8009P_CHASSIS_JOINT_1) == DEVICE_DISORDER || __DEVICE_STATE_READ(CAN_DM8009P_CHASSIS_JOINT_2) == DEVICE_DISORDER)
			green_state = 3;
		else if(__DEVICE_STATE_READ(CAN_DM8009P_CHASSIS_JOINT_3) == DEVICE_DISORDER || __DEVICE_STATE_READ(CAN_DM8009P_CHASSIS_JOINT_4) == DEVICE_DISORDER)
			green_state = 2;
		else
			green_state = 5;
		
		//蓝灯状态设置
		if(__DEVICE_STATE_READ(UART_LASER) == DEVICE_DISORDER)
			blue_state = 0;
		else
			blue_state = 5;
	
		//LED状态更新
		switch(time)
		{
				case 0:
				case 2:
				case 4:
				case 6:
						__LED_R_SET(red_state > time/2);
						__LED_G_SET(green_state > time/2);
						__LED_B_SET(blue_state > time/2);
				break;
				
				case 1:
				case 3:
				case 5:
				case 7:
				case 8:
				case 9:
						__LED_R_SET(red_state == 5);
						__LED_G_SET(green_state == 5);
						__LED_B_SET(blue_state == 5);
				break;
				
				default:
				break;
		}
	
		if(++time > 9)
				time = 0;
}
