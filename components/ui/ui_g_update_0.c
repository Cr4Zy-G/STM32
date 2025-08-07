//
// Created by RM UI Designer
//

#include "ui_g_update_0.h"
#include "chassis_task.h"

#define FRAME_ID 0
#define GROUP_ID 1
#define START_ID 0
#define OBJ_NUM 7
#define FRAME_OBJ_NUM 7

CAT(ui_, CAT(FRAME_OBJ_NUM, _frame_t)) ui_g_update_0;
ui_interface_arc_t *ui_g_update_capacitance = (ui_interface_arc_t *)&(ui_g_update_0.data[0]);
ui_interface_arc_t *ui_g_update_chassis = (ui_interface_arc_t *)&(ui_g_update_0.data[1]);
ui_interface_number_t *ui_g_update_pitch_angle = (ui_interface_number_t *)&(ui_g_update_0.data[2]);
ui_interface_number_t *ui_g_update_speed = (ui_interface_number_t *)&(ui_g_update_0.data[3]);
//ui_interface_line_t *ui_g_update_pitch_angle_zero = (ui_interface_line_t *)&(ui_g_update_0.data[3]);
ui_interface_line_t *ui_g_update_bullet = (ui_interface_line_t *)&(ui_g_update_0.data[4]);
ui_interface_rect_t *ui_g_update_autoaim = (ui_interface_rect_t *)&(ui_g_update_0.data[5]);
ui_interface_round_t *ui_g_update_buff = (ui_interface_round_t *)&(ui_g_update_0.data[6]);


void _ui_init_g_update_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_update_0.data[i].figure_name[0] = FRAME_ID;
        ui_g_update_0.data[i].figure_name[1] = GROUP_ID;
        ui_g_update_0.data[i].figure_name[2] = i + START_ID;
        ui_g_update_0.data[i].operate_tpyel = 1;
    }
    for (int i = OBJ_NUM; i < FRAME_OBJ_NUM; i++) {
        ui_g_update_0.data[i].operate_tpyel = 0;
    }

    ui_g_update_capacitance->figure_tpye = 4;
    ui_g_update_capacitance->layer = 0;
    ui_g_update_capacitance->rx = 380;
    ui_g_update_capacitance->ry = 380;
    ui_g_update_capacitance->start_x = 960;
    ui_g_update_capacitance->start_y = 540;
    ui_g_update_capacitance->color = 6;
    ui_g_update_capacitance->width = 17;
    ui_g_update_capacitance->start_angle = 55;
    ui_g_update_capacitance->end_angle = 125;

    ui_g_update_chassis->figure_tpye = 4;
    ui_g_update_chassis->layer = 1;
    ui_g_update_chassis->rx = 85;
    ui_g_update_chassis->ry = 85;
    ui_g_update_chassis->start_x = 960;
    ui_g_update_chassis->start_y = 540;
    ui_g_update_chassis->color = 2;
    ui_g_update_chassis->width = 8;
    ui_g_update_chassis->start_angle = 335;
    ui_g_update_chassis->end_angle = 25;

    ui_g_update_pitch_angle->figure_tpye = 5;
    ui_g_update_pitch_angle->layer = 1;
    ui_g_update_pitch_angle->font_size = 15;
    ui_g_update_pitch_angle->start_x = 756;
    ui_g_update_pitch_angle->start_y = 565;
    ui_g_update_pitch_angle->color = 8;
    ui_g_update_pitch_angle->number = 0;
    ui_g_update_pitch_angle->width = 2;
	//
//    ui_g_update_pitch_angle_zero->figure_tpye = 0;
//    ui_g_update_pitch_angle_zero->layer = 0;
//    ui_g_update_pitch_angle_zero->start_x = 567;
//    ui_g_update_pitch_angle_zero->start_y = 540;
//    ui_g_update_pitch_angle_zero->end_x = 610;
//    ui_g_update_pitch_angle_zero->end_y = 540;
//    ui_g_update_pitch_angle_zero->color = 6;
//    ui_g_update_pitch_angle_zero->width = 2;

    ui_g_update_speed->figure_tpye = 5;
    ui_g_update_speed->layer = 1;
    ui_g_update_speed->font_size = 20;
    ui_g_update_speed->start_x = 129;
    ui_g_update_speed->start_y = 781;
    ui_g_update_speed->color = 8;
    ui_g_update_speed->number = 0;
    ui_g_update_speed->width = 2;
		
    ui_g_update_bullet->figure_tpye = 0;
    ui_g_update_bullet->layer = 0;
    ui_g_update_bullet->start_x = 620;
    ui_g_update_bullet->start_y = 390;
    ui_g_update_bullet->end_x = 620;
    ui_g_update_bullet->end_y = 700;
    ui_g_update_bullet->color = 2;
    ui_g_update_bullet->width = 20;

	  ui_g_update_autoaim->figure_tpye = 1;
    ui_g_update_autoaim->layer = 0;
    ui_g_update_autoaim->start_x = 1070;
    ui_g_update_autoaim->start_y = 537;
    ui_g_update_autoaim->color = 2;
    ui_g_update_autoaim->width = 20;
    ui_g_update_autoaim->end_x = 1076;
    ui_g_update_autoaim->end_y = 543;
		
		ui_g_update_buff->figure_tpye = 2;
    ui_g_update_buff->layer = 0;
    ui_g_update_buff->r = 10;
    ui_g_update_buff->start_x = 1070;
    ui_g_update_buff->start_y = 540;
    ui_g_update_buff->color = 2;
    ui_g_update_buff->width = 0;//10
    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_update_0);
    SEND_MESSAGE((uint8_t *) &ui_g_update_0, sizeof(ui_g_update_0));
}
float jjj;
void _ui_update_g_update_0(uint32_t cap_angle, uint32_t motor_ecd, float pitch_angle, uint16_t bullet, float speed_mode, uint8_t autoaim_mode, uint8_t auto_aim, float speed) {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_update_0.data[i].operate_tpyel = 2;
    }
	
	//超电
	if(cap_angle > 125) cap_angle = 125;
	if(cap_angle < 55) cap_angle = 55;
	ui_g_update_capacitance->start_angle = cap_angle;
	ui_g_update_capacitance->end_angle = 125;
	if(chassis_ctrl_data.lqr_switch == 1) ui_g_update_capacitance->color = 0;
	else ui_g_update_capacitance->color = 6;
	//底盘位置
	float dif = (((float)motor_ecd - 32768.0f - YAW_ECD_ZEROPOINT_FRONT) / 65535.0f) * 360.0f ;//460
		jjj = dif;
	if(dif > 360) dif -= 360;
	if(dif < 0) dif += 360;
		
		jjj = dif;
		
		ui_g_update_chassis->start_angle = dif - 25;
		ui_g_update_chassis->end_angle = dif + 25;
		if(dif < 25) 
		{
			ui_g_update_chassis->start_angle = 360 + dif - 25;
		}
		else if(dif > 335)
		{
			ui_g_update_chassis->end_angle = dif + 25 - 360;
		}
		
//		ui_g_update_chassis->start_angle = dif;//dif;
//			ui_g_update_chassis->end_angle = 50 + dif;
			
			
//	float dif = (motor_ecd - YAW_ECD_ZEROPOINT_BACK) / 65535.0f * 360.0f;
//	if(dif < 0) dif += 360.0f;
//	if(dif < 0) dif = 0;
//	if(dif > 360.0f) dif = 360.0f;
		
//	ui_g_update_chassis->start_angle = dif;
//	ui_g_update_chassis->end_angle = 50 + dif;
	//速度档位
	if(speed_mode == 0.8f) 		ui_g_update_chassis->color = 1;//黄色
	else if(speed_mode == 0.5f) ui_g_update_chassis->color = 8;//白色
	else 						ui_g_update_chassis->color = 2;//绿色
	//pitch角度值
	ui_g_update_pitch_angle->number = pitch_angle * 1000;//(int)(pitch_angle * 1000)
	//子弹
	if(bullet > 200) bullet = 0;
	ui_g_update_bullet->end_y = 390 + 300 * bullet / 200.0f;
	//自瞄模式
	if(autoaim_mode == 0) 
	{
		ui_g_update_autoaim->width = 20;
		ui_g_update_buff->width = 0;
	}
	else if(autoaim_mode == 1)
	{
		ui_g_update_autoaim->width = 0;
		ui_g_update_buff->width = 10;
		ui_g_update_buff->color = 2;
	}
	else if(autoaim_mode == 2)
	{
		ui_g_update_autoaim->width = 0;
		ui_g_update_buff->width = 10;
		ui_g_update_buff->color = 6;
	}
	//自瞄状态
	if(auto_aim)
	{
		ui_g_update_autoaim->color = 5;
		ui_g_update_buff->color = 5;
	}
	else
	{
		ui_g_update_autoaim->color = 2;
		ui_g_update_buff->color = 6;
	}
	//地平线
//	float horizon = 540 - 16.5f * pitch_angle;
//	if(horizon > 700) horizon = 700;
//	if(horizon < 380) horizon = 380;
//	ui_g_update_pitch_angle_zero->start_y = horizon;
//	ui_g_update_pitch_angle_zero->end_y = horizon;
	
	//速度
	ui_g_update_speed->number = speed * 1000;
	//(int)?
	
    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_update_0);
    SEND_MESSAGE((uint8_t *) &ui_g_update_0, sizeof(ui_g_update_0));
}

void _ui_remove_g_update_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_update_0.data[i].operate_tpyel = 3;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_update_0);
    SEND_MESSAGE((uint8_t *) &ui_g_update_0, sizeof(ui_g_update_0));
}
