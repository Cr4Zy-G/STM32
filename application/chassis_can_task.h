#ifndef CHASSIS_CAN_TASK_H
#define CHASSIS_CAN_TASK_H

#include "struct_typedef.h"
#include "CAN_receive.h"
#include "chassis_task.h"
#include "main.h"

void chassis_can_task(void const *pvParameters);
void ChassisMotoSend(chassis_move_t *chassis_move);

#endif
