/**
  ****************************(C) COPYRIGHT 2019 DJI****************************
  * @file       chassis.c/h
  * @brief      chassis control task,
  *             底盘控制任务
  * @note
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Dec-26-2018     RM              1. 完成
  *  V1.1.0     Nov-11-2019     RM              1. add chassis power control
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2019 DJI****************************
  */
#ifndef CHASSIS_TASK_H
#define CHASSIS_TASK_H

#include "struct_typedef.h"
#include "CAN_receive.h"
#include "pid.h"
#include "remote_control.h"
#include "Fivelink.h"
#include "kalman_filter.h"
#include "user_lib.h"
#include "main.h"
#include "bsp_laser.h"
#include "bsp_buzzer.h"
#include "model_predict.h"

#define CHASSIS_TASK_INIT_TIME 357
//#define Diameter  0.073435f             
//轮子半径60mm
#define Diameter  0.06f
//the channel num of controlling vertial speed
//前后的遥控器通道号码
#define CHASSIS_X_CHANNEL 1
//the channel num of controlling horizontal speed
//左右的遥控器通道号码
#define CHASSIS_Y_CHANNEL 0
//the channel of choosing chassis mode,
//选择底盘状态 开关通道号
#define CHASSIS_MODE_CHANNEL 0
//the channel of choosing jump mode,
//选择跳跃状态 开关通道号
#define JUMP_MODE_CHANNEL 1
//rocker value deadline
//摇杆死区
#define CHASSIS_RC_DEADLINE 10
//减速比
#define REDUCTION 13.72f


//底盘任务控制间隔  3ms
#define CHASSIS_CONTROL_TIME_MS 3
//轮毂电机转矩常数
#define Torque_Constant 0.214339f
//关节电机转矩系数
#define JOINT_Torque_K  -(16384.0f / 41.04477612f * 1.261575f)
//                最大发送电流 / 最大控制电流 * 扭矩系数
//电流值与CAN数值映射
#define Current_TO_CAN 0.00805664f
//电机反馈码盘值范围
#define HALF_ECD_RANGE  131072
#define ECD_RANGE       262143
//电机编码器变化成旋转角度的比例
#define MOTOR_ECD_TO_ANGLE     0.000023968449810713144214345118585812f
//五连杆大腿和小腿腿长
#define L1 0.14f
#define L2 0.28f
//车体质量
#define  Chassis_Mass 	14.180f
//驱动轮距离
#define Wheel_Distance 	0.435f
//重力补偿
#define Gravity_offset	110.0f
//驱动轮质量
#define Wheel_Mass	0.215f
//收腿力矩
#define SAFE_Torque	2.0f
//最大发送力矩
#define MAX_SEND_Torque 30.0f

//chassi forward, back, left, right key
//底盘前后左右控制按键
#define CHASSIS_FRONT_KEY KEY_PRESSED_OFFSET_W
#define CHASSIS_BACK_KEY KEY_PRESSED_OFFSET_S
#define CHASSIS_LEFT_KEY KEY_PRESSED_OFFSET_A
#define CHASSIS_RIGHT_KEY KEY_PRESSED_OFFSET_D

//#define Y_POS_PID_KP 450.0f
//#define Y_POS_PID_KI 2.5f
//#define Y_POS_PID_KD 80.0f
//#define Y_POS_PID_MAX_OUT 100.0f
//#define Y_POS_PID_MAX_IOUT 10.0f

#define Y_POS_PID_KP 500.0f
#define Y_POS_PID_KI 2.5f
#define Y_POS_PID_KD 140.0f
#define Y_POS_PID_MAX_OUT 80.0f
#define Y_POS_PID_MAX_IOUT 10.0f


#define YAW_SPEED_PID_KP 10.0f//2
#define YAW_SPEED_PID_KI 0.0f
#define YAW_SPEED_PID_KD 0.0f
#define YAW_SPEED_PID_MAX_OUT 15.0f
#define YAW_SPEED_PID_MAX_IOUT 1.0f

#define ROLL_PID_KP 800.0f
#define ROLL_PID_KI 0.0f
#define ROLL_PID_KD 50.0f
#define ROLL_PID_MAX_OUT 90.0f
#define ROLL_PID_MAX_IOUT 5.0f

#define CREEP_PID_KP 4.0f
#define CREEP_PID_KI 0.0f
#define CREEP_PID_KD 5.0f
#define CREEP_PID_MAX_OUT 40.0f
#define CREEP_PID_MAX_IOUT 2.0f

#define CREEP_YAW_PID_KP -20.0f
#define CREEP_YAW_PID_KI -0.02f
#define CREEP_YAW_PID_KD 3.5f
#define CREEP_YAW_PID_MAX_OUT 2.0f
#define CREEP_YAW_PID_MAX_IOUT 0.3f

#define PREDICT_PID_KP 0.0f
#define PREDICT_PID_KI 0.0f
#define PREDICT_PID_KD 0.0f
#define PREDICT_PID_MAX_OUT 10.0f
#define PREDICT_PID_MAX_IOUT 2.0f

//最大速度
#define NORMAL_MAX_CHASSIS_SPEED_X 2.5f
//yaw最大速度
#define NORMAL_MAX_CHASSIS_SPEED_Y 2.0f
//ΔV  m/s2
#define CHASSIS_ACCEL_X_NUM 3.6f
//探头腿长补偿
#define TAN_OFFSET 0.14f
//轮毂电机起转电流
#define Start_Current 100.0f
//yaw轴死区
#define YAW_DOT_POS_DEADBAND 0.20f

#define YAW_ECD_ZEROPOINT_FRONT (17317 + 32768)
#define YAW_ECD_ZEROPOINT_LEFT  (17317 + 16384)
#define YAW_ECD_ZEROPOINT_BACK  (17317)
#define YAW_ECD_ZEROPOINT_RIGHT (17317 - 16384)

#define t  0.001f
#define t2 0.000001f
#define t3 0.000000001f
#define t4 0.000000000001f
#define t5 0.000000000000001f

typedef struct
{
    const motor_measure_chassis_t *chassis_motor_measure;
    fp32 speed;
} chassis_motor_t;


typedef enum
{
    CHASSIS_ZERO_FORCE,   //全车电机无力
    CHASSIS_WHEEL_POWER,  //仅轮毂电机有力矩输出
    CHASSIS_JOINT_POWER,  //关节电机有力矩输出
    CHASSIS_JOINT_STOP,   //关节电机停止模式，阻尼输出
    CHASSIS_SAFE,					//检测到倒地，进入安全模式
		CHASSIS_REINIT,       //复活后重新初始化关节电机
		CHASSIS_SAVE,					//翻倒自救
} chassis_mode_e;

typedef enum
{
    JUMP_STOP = 0,  //正常阻抗，无腿部动作
    JUMP_READY,			//正常阻抗，收腿
    JUMP_LANDING,		//落地阻抗，阻抗增加以缓冲
    JUMP_STRETCH,   //跳跃阻抗，快速伸腿
    JUMP_SHRINK,		//收腿阻抗，空中收腿以提升跳跃高度
		JUMP_CONSTANT,	//跳跃准备，设定前进速度
		JUMP_READY_2,		//第二次准备
		JUMP_STRETCH_2,	//第二次伸腿
		JUMP_SHRINK_2,	//第二次收腿
		JUMP_LANDING_2,	//第二次着陆
} jump_mode_e;

typedef enum
{
	SAFE_NULL,					//无保护状态
	SAFE_SLIPPING,			//
	SAFE_BALANCE,				//保护过渡态，对部分力矩限幅
	SAFE_ZERO_FORCE,		//无力保护态，底盘无力
	SAFE_WAIT,					//暂缓保护态，无力0.5s后恢复有力状态
}safe_mode_e;



typedef enum
{
    LQR_NORMAL = 0,
    LQR_LEFT_LIFTOFF, 
		LQR_RIGHT_LIFTOFF,
    LQR_LIFTOFF,
		LQR_theta_psi,
		LQR_theta,
} lqr_mode_e;

typedef struct
{
    const RC_ctrl_t *chassis_RC;               		//底盘使用的遥控器指针, the point to remote control
    const fp32 *chassis_INS_angle;            		//the point to the euler angle of gyro sensor.获取陀螺仪解算出的欧拉角指针
    const fp32 *chassis_INS_gyro;									//the point to gyro of gyro sensor.获取陀螺仪的角速度
    const fp32 *chassis_quat;											//the point to quat of gyro sensor.获取底盘四元数
    const fp32 *chassis_accel;										//陀螺仪加速度

    fp32 L_theta, R_theta, L_theta_dot, R_theta_dot;    //摆杆与竖直方向夹角
    fp32 psi, psi_dot;																	//机体与水平夹角
    fp32 x_dot;																					//车轮位移
    fp32 xb_dot;																				//车体位移
    fp32 yaw, yaw_dot;																	//车体偏航角
    fp32 Twl,Twr, Tbl, Tbr;													//左、右轮，左、右机体力矩
    fp32 LFx, RFx, LFy, RFy;												//左右腿的x、y虚拟力
    fp32 L_supporting_force, R_supporting_force;		//左、右腿支持力
    fp32 MotionAccel_b[3]; 													// 机体系加速度
    fp32 MotionAccel_n[3]; 													// 惯性系加速度
    fp32 roll, roll_dot;	 													// 车体横滚角
    fp32 R_length_offset , L_length_offset; 				//roll腿长补偿
    fp32 ground_angle;															//
    fp32 length;																		//腿长
    fp32 R_theta_ddot, L_theta_ddot;								//左右腿摆角
		fp32 cen_accel;																	//c板向心加速度
		fp32 cen_length_offset;													//离心腿长补偿
		fp32 slipping_calc;															//

    chassis_mode_e chassis_mode;              //state machine. 底盘控制状态机
    chassis_mode_e last_chassis_mode;         //last state machine.底盘上次控制状态机
    jump_mode_e jump_mode;                    //state machine. 跳跃控制状态机
    jump_mode_e last_jump_mode;							  //last state machine.跳跃上次控制状态机
		safe_mode_e chassis_safe;									//保护状态机
    chassis_motor_t motor_chassis[2];					//轮毂电机反馈数据
    ramp_function_source_t chassis_cmd_slow_set_v;  //use first order filter to slow set-point.使用一阶低通滤波减缓设定值

    fivelink_t Left_leg;
    fivelink_t Right_leg;
    kalman_filter_t chassis_KF;
		model_predict_t chassis_MP;

    lqr_mode_e lqr_mode;
		lqr_mode_e lqr_mode_last;

    fp32 MaxSpeed, MaxDv, Maxw;
} chassis_move_t;
typedef struct
{
	uint8_t id;
	uint8_t hp;
	uint16_t position_x;
	uint16_t position_y;
	
} enemy_state_t;
typedef struct
{
	uint8_t robot_id;
	uint8_t heat_flag;				//bit1:是否存在冷却增益，bit0:是否接近超热量
	uint8_t robot_level;
	
	uint8_t burst_fire;
	uint8_t if_attacked;			//bit7:过去1s内是否被弹丸攻击，bit1~0:被击装甲id
	uint16_t stage_remain_time;
	const float *chassis_accel;
	const float *chassis_gyro;
	float self_x;
	float self_y;
	float self_angle;
	enemy_state_t enemy_state[5];
	uint16_t shooter_barrel_heat_limit;
	uint16_t shooter_barrel_cooling_value;
	uint16_t shooter_17mm_1_barrel_heat;
} chassis_tx_data_t;
	
void ChassisCtrlSet(chassis_move_t *chassis_move_ctrl, chassis_ctrl_t* chassis_ctrl_data);
void chassis_task(void const *pvParameters);
void VMCDataCalc(chassis_move_t *chassis_move_data, fp32 L_PID_Fy, fp32 R_PID_Fy);
static void ChassisInit(chassis_move_t *chassis_move_init);
static void FivelinkInit(chassis_move_t *chassis_move_init, fp32 l1, fp32 l2);
static void ChassisFeedbackUpdate(chassis_move_t *chassis_move_update);
void BodyFrameToEarthFrame(const float *vecBF, float *vecEF, const float *q);
void EarthFrameToBodyFrame(const float *vecEF, float *vecBF, const float *q);
void ChassisSupportiveCal(chassis_move_t *chassis_move_data);
void GroundAngleCal(chassis_move_t* chassis_move_data);
void ChassisMotoSend(chassis_move_t* chassis_move);
void ChassisSafeDetect(chassis_move_t *chassis_move_check);
static void JumpSetMode(chassis_move_t *chassis_jump_mode);
void JumpModeCtrl(chassis_move_t *chassis_jump_mode);
void TouchDown(chassis_move_t *chassis_move_land);
void LQRParaSet(chassis_move_t *chassis_move_LQR);
void LQRCalc(chassis_move_t *chassis_move_LQR,chassis_ctrl_t *chassis_ctrl_LQR);
static void ChassisModeSet(chassis_move_t* chassis_move_mode);
static void FivelinkReInit(chassis_move_t* chassis_move_init);
void Chassis_setmode(chassis_ctrl_t * chassis_ctrl_data);
void Chassis_follow_gimbal(chassis_move_t *chassis_move_follow, chassis_ctrl_t * chassis_ctrl_data);
void ModelPredictGetState(chassis_move_t* chassis_get_state, model_predict_t* mp_state);
void CAN_cmd_joint_1(float send_data1,float send_data2);
void CAN_cmd_joint_2(float send_data3,float send_data4);

//extern part
extern chassis_move_t chassis_move;

#endif

