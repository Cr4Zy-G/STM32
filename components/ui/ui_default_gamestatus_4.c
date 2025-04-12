//
// Created by RM UI Designer
//

#include "ui_default_gamestatus_4.h"

#define FRAME_ID 0
#define GROUP_ID 0
#define START_ID 4
#define OBJ_NUM 7
#define FRAME_OBJ_NUM 7

CAT(ui_, CAT(FRAME_OBJ_NUM, _frame_t)) ui_default_gamestatus_4;
ui_interface_arc_t *ui_default_gamestatus_hurtshow = (ui_interface_arc_t *)&(ui_default_gamestatus_4.data[0]);
ui_interface_number_t *ui_default_gamestatus_pitchangle = (ui_interface_number_t *)&(ui_default_gamestatus_4.data[1]);
ui_interface_line_t *ui_default_gamestatus_speedline1 = (ui_interface_line_t *)&(ui_default_gamestatus_4.data[2]);
ui_interface_line_t *ui_default_gamestatus_speedline2 = (ui_interface_line_t *)&(ui_default_gamestatus_4.data[3]);
ui_interface_line_t *ui_default_gamestatus_capjindutiao = (ui_interface_line_t *)&(ui_default_gamestatus_4.data[4]);
ui_interface_number_t *ui_default_gamestatus_speed = (ui_interface_number_t *)&(ui_default_gamestatus_4.data[5]);
ui_interface_number_t *ui_default_gamestatus_speed_set = (ui_interface_number_t *)&(ui_default_gamestatus_4.data[6]);

void _ui_init_default_gamestatus_4() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_default_gamestatus_4.data[i].figure_name[0] = FRAME_ID;
        ui_default_gamestatus_4.data[i].figure_name[1] = GROUP_ID;
        ui_default_gamestatus_4.data[i].figure_name[2] = i + START_ID;
        ui_default_gamestatus_4.data[i].operate_tpyel = 1;
    }
    for (int i = OBJ_NUM; i < FRAME_OBJ_NUM; i++) {
        ui_default_gamestatus_4.data[i].operate_tpyel = 0;
    }

    ui_default_gamestatus_hurtshow->figure_tpye = 4;
    ui_default_gamestatus_hurtshow->layer = 0;
    ui_default_gamestatus_hurtshow->rx = 209;
    ui_default_gamestatus_hurtshow->ry = 209;
    ui_default_gamestatus_hurtshow->start_x = 960;
    ui_default_gamestatus_hurtshow->start_y = 540;
    ui_default_gamestatus_hurtshow->color = 3;
    ui_default_gamestatus_hurtshow->width = 0;
    ui_default_gamestatus_hurtshow->start_angle = 0;
    ui_default_gamestatus_hurtshow->end_angle = 1;

    ui_default_gamestatus_pitchangle->figure_tpye = 5;
    ui_default_gamestatus_pitchangle->layer = 0;
    ui_default_gamestatus_pitchangle->font_size = 19;
    ui_default_gamestatus_pitchangle->start_x = 200;
    ui_default_gamestatus_pitchangle->start_y = 831;
    ui_default_gamestatus_pitchangle->color = 3;
    ui_default_gamestatus_pitchangle->number = 12345;
    ui_default_gamestatus_pitchangle->width = 3;

    ui_default_gamestatus_speedline1->figure_tpye = 0;
    ui_default_gamestatus_speedline1->layer = 0;
    ui_default_gamestatus_speedline1->start_x = 624;
    ui_default_gamestatus_speedline1->start_y = 0;
    ui_default_gamestatus_speedline1->end_x = 940;
    ui_default_gamestatus_speedline1->end_y = 500;
    ui_default_gamestatus_speedline1->color = 5;
    ui_default_gamestatus_speedline1->width = 3;

    ui_default_gamestatus_speedline2->figure_tpye = 0;
    ui_default_gamestatus_speedline2->layer = 0;
    ui_default_gamestatus_speedline2->start_x = 1920 - 624;
    ui_default_gamestatus_speedline2->start_y = 0;
    ui_default_gamestatus_speedline2->end_x = 1920 - 940;
    ui_default_gamestatus_speedline2->end_y = 500;
    ui_default_gamestatus_speedline2->color = 5;
    ui_default_gamestatus_speedline2->width = 3;

    ui_default_gamestatus_capjindutiao->figure_tpye = 0;
    ui_default_gamestatus_capjindutiao->layer = 0;
    ui_default_gamestatus_capjindutiao->start_x = 791;
    ui_default_gamestatus_capjindutiao->start_y = 205;
    ui_default_gamestatus_capjindutiao->color = 6;
    ui_default_gamestatus_capjindutiao->width = 30;
    ui_default_gamestatus_capjindutiao->end_x = 1149;
    ui_default_gamestatus_capjindutiao->end_y = 205;
		
    ui_default_gamestatus_speed->figure_tpye = 5;
    ui_default_gamestatus_speed->layer = 0;
    ui_default_gamestatus_speed->font_size = 19;
    ui_default_gamestatus_speed->start_x = 200;
    ui_default_gamestatus_speed->start_y = 730;
    ui_default_gamestatus_speed->color = 3;
    ui_default_gamestatus_speed->number = 12345;
    ui_default_gamestatus_speed->width = 3;

    ui_default_gamestatus_speed_set->figure_tpye = 5;
    ui_default_gamestatus_speed_set->layer = 0;
    ui_default_gamestatus_speed_set->font_size = 19;
    ui_default_gamestatus_speed_set->start_x = 200;
    ui_default_gamestatus_speed_set->start_y = 782;
    ui_default_gamestatus_speed_set->color = 3;
    ui_default_gamestatus_speed_set->number = 3000;
    ui_default_gamestatus_speed_set->width = 3;


    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_default_gamestatus_4);
    SEND_MESSAGE((uint8_t *) &ui_default_gamestatus_4, sizeof(ui_default_gamestatus_4));
}

void _ui_update_default_gamestatus_4(int32_t angle,float capjindutiao,uint16_t pitchangle,float speedset,float speed) {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_default_gamestatus_4.data[i].operate_tpyel = 2;
    }
		if(angle == 2077)
		{
			ui_default_gamestatus_hurtshow->width = 0;
		  ui_default_gamestatus_hurtshow->start_angle = 0;
      ui_default_gamestatus_hurtshow->end_angle = 1;
		}
		else
		{
			while((angle - 15) > 15) angle -=360;
		  while((angle - 15) < 0) angle +=360;
		  ui_default_gamestatus_hurtshow->start_angle = angle - 20;
      ui_default_gamestatus_hurtshow->end_angle = angle + 20;
			ui_default_gamestatus_hurtshow->width = 5;
		}
		if(capjindutiao > 0.3)
		{
			ui_default_gamestatus_capjindutiao->color = 6;
		}
		else
		{
			ui_default_gamestatus_capjindutiao->color = 5;
		}
		ui_default_gamestatus_capjindutiao->start_x = 791;
		ui_default_gamestatus_capjindutiao->end_x = 791 + 358 * capjindutiao;

		ui_default_gamestatus_pitchangle->number = (int)(nuc_ui.gimbal_6020_INS_angle * 1000);
		ui_default_gamestatus_speedline1->start_x = (int)(9.9831f * nuc_ui.gimbal_6020_INS_angle + 623.85f);
		ui_default_gamestatus_speedline1->end_x = (int)(9.9064f *  nuc_ui.gimbal_6020_INS_angle + 934.62f);
		ui_default_gamestatus_speedline2->start_x = 1920 - ui_default_gamestatus_speedline1->start_x;
		ui_default_gamestatus_speedline2->end_x = 1920 - ui_default_gamestatus_speedline1->end_x;
		
		ui_default_gamestatus_speed->number = (int)(speed * 1000);
		
		ui_default_gamestatus_speed_set->number = (int)(speedset * 1000);
		
    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_default_gamestatus_4);
    SEND_MESSAGE((uint8_t *) &ui_default_gamestatus_4, sizeof(ui_default_gamestatus_4));
}

void _ui_remove_default_gamestatus_4() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_default_gamestatus_4.data[i].operate_tpyel = 3;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_default_gamestatus_4);
    SEND_MESSAGE((uint8_t *) &ui_default_gamestatus_4, sizeof(ui_default_gamestatus_4));
}
