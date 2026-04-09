#ifndef __LK_H__
#define __LK_H__
#include "main.h"

#define TORQUE_MODE 0x280//力矩控制
#define SPEED_MODE 0x281//速度控制
#define POSITION_MODE 0x282//位置控制
#define HYBRID_MODE 0x288//混合控制

#define orign_ID 0x140


typedef struct
{
    // 待发送的各项数据
    unsigned short id;              //电机ID，0xBB代表全部电机
    unsigned short mode;            
    
    float T;                        //期望关节的输出力矩（电机本身的力矩）（Nm）
    float W;                        //期望关节速度（电机本身的速度）(rad/s)
    float Pos;                      //期望关节位置（rad）
    float K_P;                      //关节刚度系数
    float K_W;                      //关节速度系数
} MOTOR_send_LK;


#endif