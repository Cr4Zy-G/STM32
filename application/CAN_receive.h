#ifndef CAN_RECEIVE_H
#define CAN_RECEIVE_H
#include "main.h"
#include "bsp_laser.h"

#define CAN_6020_M1_ID 0x208
//#define CAN_8009P_M1_ID 0x301
//#define CAN_8009P_M2_ID 0x302
//#define CAN_8009P_M3_ID 0x303
//#define CAN_8009P_M4_ID 0x304
#define CAN_8009P_M1_ID 0x01
#define CAN_8009P_M2_ID 0x02
#define CAN_8009P_M3_ID 0x03
#define CAN_8009P_M4_ID 0x04
#define CAN_3508_M1_ID 0x201
#define CAN_3508_M2_ID 0x202

//遥控器前进摇杆（max 660）转化成1 0.001516f
#define CHASSIS_VX_RC_SEN 0.001516f
//遥控器左右摇杆（max 660）转化成1
#define CHASSIS_VY_RC_SEN 0.001516f
//遥控器拨轮（max 660）转化成车体小陀螺速度（rad/s）的比例
#define CHASSIS_WZ_RC_SEN 0.001f

//定义 角度(度)转换到 弧度的比例
#ifndef ANGLE_TO_RAD
#define ANGLE_TO_RAD 0.01745329251994329576923690768489f
#endif

//定义 弧度 转换到 角度的比例
#ifndef RAD_TO_ANGLE
#define RAD_TO_ANGLE 57.295779513082320876798154814105f
#endif

//定义圆周率
#ifndef PI
  #define PI 3.14159265358979f
#endif

//最大发送电流（2/3）
#define MAX_SEND_CURRENT	9122


typedef struct
{
	int16_t angle;
	int16_t speed;
	int16_t current;
	int32_t idle;
	int32_t last_speed;
} motor_measure_chassis_t;

typedef enum
{
	CHASSIS_STOP,				  //底盘静止 双零点
	CHASSIS_TURNING,			//底盘准备移动 底盘正在转向
	CHASSIS_MOVING,				//底盘直线移动中
	CHASSIS_ROTATING,			//小陀螺
	CHASSIS_FREE,				  //底盘消极跟头
} chassis_follow_mode_e;

typedef struct
{
	uint16_t ecd;
	int16_t speed_rpm;
	int16_t given_current;
	int8_t temperate;
	uint16_t last_ecd;
} motor_measure_gimbal_t;
typedef struct
{
	float vx_set;
	float vy_set;
	float wz_set;
	float v_set;
	float dire_set,dire_err;
	float yaw_pos_err;
	uint8_t mode;							    //底盘运行模式
	uint8_t gimpower_output_state;//等级
	uint8_t reset_flag;						//底盘软复位标志位
	uint8_t LeapFlag;					  	//飞坡标志位
	uint8_t length;							  //腿长
	uint8_t StandFlag;						//一键起立
	uint8_t CapLowFlag;						//电容低标志（不准）	
	uint8_t RotateFlag;						//小陀螺标志
	uint8_t HpFlag;							  //0无血1有血
	uint8_t chassis_side;					//底盘方向
	uint8_t chassis_side_last;					
	uint8_t follow_gimbal;				//跟头标志位，0不跟 1跟
	uint8_t jump_mode;						//跳跃标志位，0无 1准备 2跳跃 （3二级跳）
	uint8_t get_save;						  //从云台获取自救标志位，1为启动
	uint8_t tan_flag;						  //探头标志位,1左 2右
	uint8_t dance_flag;						//娱乐跳舞标志位
	uint8_t lqr_switch;						//切换lqr参数标志位，便于上坡
	uint8_t cap_unfreeze;
	chassis_follow_mode_e chassis_follow_mode;
	chassis_follow_mode_e last_chassis_follow_mode;
	uint8_t rotate_length_flag;		//南工小鹰版小陀螺
} chassis_ctrl_t;

typedef struct
{
	uint16_t power_limit;					//最大功率
	float chassis_power;					//当前功率
	uint16_t buffer_energy;				//缓冲能量
	fp32 outputpower;						  //输出功率
	fp32 capacitance;					  	//电容容量
}supercap_recv_t;

typedef struct
{
	float distance;
	float gimbal_6020_INS_angle;
	float supcap_capacitance;
	float	CHASSIS_V_KEY_SEN;
	
	uint8_t Autoaim_Config;
	uint8_t success;
	uint8_t target_number;
	uint8_t fric_state_ui;
	
	uint8_t ui_start;
	uint8_t ui_start_flag;
	uint8_t auto_aim;
	uint8_t autoaim_mode;
}nuc_ui_t;

typedef struct
{
	uint8_t err;//故障类型：0失能，1使能，8超压，9欠压，A过电流，BMOS过温，C电机线圈过温，D通信丢失，E过载
	int8_t temperature;//温度    1℃/lsb
	int8_t tem_mos;//mos温度
	int8_t tem_rotor;//线圈温度
	float power;//功率
	float speed;//速度   dps/lsb
	float encoder;//编码器值
	float Pos;//关节电机角度
	float T;//关节电机反馈力矩
	float W;//关节电机转动角速度
	float last_Pos;
}joint_motor_recv;

void CAN_cmd_chassis(int16_t motor1, int16_t motor2);
void CAN_cmd_Clear(int8_t id);
void LK_ExtractData(joint_motor_recv* motor_r, uint8_t rx_data[8]);
void CAN_cmd_joint(int16_t send_data1,int16_t send_data2,int16_t send_data3,int16_t send_data4);
//void CAN_cmd_joint_1(int16_t send_data1,int16_t send_data2);
//void CAN_cmd_joint_2(int16_t send_data3,int16_t send_data4);

//extern part
extern const motor_measure_chassis_t *get_chassis_motor_measure_point(uint8_t i);
float u8Arry2float(uint8_t *data);
void float2u8Arry(uint8_t *u8Arry, float *floatdata);
extern void uint16tou8Array(uint8_t *u8Arry, uint16_t *uint16data);
extern motor_measure_gimbal_t motor_measure_gimbal[2];
extern chassis_ctrl_t chassis_ctrl_data;
extern supercap_recv_t cap;
extern nuc_ui_t nuc_ui;
#endif

