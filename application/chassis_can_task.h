#ifndef CHASSIS_CAN_TASK_H
#define CHASSIS_CAN_TASK_H

#include "struct_typedef.h"
#include "CAN_receive.h"
#include "chassis_task.h"
#include "main.h"

void chassis_can_task(void const *pvParameters);
void ChassisMotoSend(chassis_move_t *chassis_move);
void CAN_cmd_joint_1(int16_t send_data1,int16_t send_data2);
void CAN_cmd_joint_2(int16_t send_data3,int16_t send_data4);
//void CAN_cmd_joint_1(float send_data1,float send_data2);
//void CAN_cmd_joint_2(float send_data3,float send_data4);
	

#endif
