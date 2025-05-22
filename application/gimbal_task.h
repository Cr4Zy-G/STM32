#ifndef GIMBAL_TASK
#define	GIMBAL_TASK

#include "main.h"

#define SHOOT_HEAT_REMAIN_VALUE  40

void GimCanUpdate(uint16_t can_id);
void GimCanTran(uint16_t can_id);
void CapacitanceCanTransmit(void);

#endif