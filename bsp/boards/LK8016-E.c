#include "main.h"
#include "LK8016-E.h"
#include "CAN_receive.h"
#include "chassis_task.h"
#include "bsp_laser.h"

//0x9A 读取电机状态1和错误标志命令
//0x9B 清除电机错误标志命令
//0x9C 读取电机状态2命令
//0x80 电机关闭命令
//0x88 电机开启命令
//0x81 电机停止命令


