//
// Created by RM UI Designer
//

#include "ui_default_botstatus_5.h"

#define FRAME_ID 0
#define GROUP_ID 4
#define START_ID 5
#define OBJ_NUM 2
#define FRAME_OBJ_NUM 2

CAT(ui_, CAT(FRAME_OBJ_NUM, _frame_t)) ui_default_botstatus_5;
ui_interface_arc_t *ui_default_botstatus_botstatusArc = (ui_interface_arc_t *)&(ui_default_botstatus_5.data[0]);
ui_interface_line_t *ui_default_botstatus_NewLine1 = (ui_interface_line_t *)&(ui_default_botstatus_5.data[1]);

void _ui_init_default_botstatus_5() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_default_botstatus_5.data[i].figure_name[0] = FRAME_ID;
        ui_default_botstatus_5.data[i].figure_name[1] = GROUP_ID;
        ui_default_botstatus_5.data[i].figure_name[2] = i + START_ID;
        ui_default_botstatus_5.data[i].operate_tpyel = 1;
    }
    for (int i = OBJ_NUM; i < FRAME_OBJ_NUM; i++) {
        ui_default_botstatus_5.data[i].operate_tpyel = 0;
    }

    ui_default_botstatus_botstatusArc->figure_tpye = 4;
    ui_default_botstatus_botstatusArc->layer = 0;
    ui_default_botstatus_botstatusArc->rx = 210;
    ui_default_botstatus_botstatusArc->ry = 210;
    ui_default_botstatus_botstatusArc->start_x = 1920;
    ui_default_botstatus_botstatusArc->start_y = 585;
    ui_default_botstatus_botstatusArc->color = 1;
    ui_default_botstatus_botstatusArc->width = 5;
    ui_default_botstatus_botstatusArc->start_angle = 180;
    ui_default_botstatus_botstatusArc->end_angle = 0;

    ui_default_botstatus_NewLine1->figure_tpye = 0;
    ui_default_botstatus_NewLine1->layer = 0;
    ui_default_botstatus_NewLine1->start_x = 1869;
    ui_default_botstatus_NewLine1->start_y = 453;
    ui_default_botstatus_NewLine1->end_x = 1920;
    ui_default_botstatus_NewLine1->end_y = 600;
    ui_default_botstatus_NewLine1->color = 3;
    ui_default_botstatus_NewLine1->width = 5;


    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_default_botstatus_5);
    SEND_MESSAGE((uint8_t *) &ui_default_botstatus_5, sizeof(ui_default_botstatus_5));
}

void _ui_update_default_botstatus_5(uint8_t botstatus) {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_default_botstatus_5.data[i].operate_tpyel = 2;
    }
		switch(botstatus)
		{
			case 0x00://全车电机无力
			{
				ui_default_botstatus_NewLine1->start_x = 1869;
        ui_default_botstatus_NewLine1->start_y = 453;
				break;
			}
			case 0x03://关节电机停止模式，阻尼输出
			case 0x01://仅轮毂电机有力矩输出
			{
				ui_default_botstatus_NewLine1->start_x = 1802;
        ui_default_botstatus_NewLine1->start_y = 509;
				break;
			}
			case 0x02://关节电机有力矩输出
			{
				ui_default_botstatus_NewLine1->start_x = 1787;
        ui_default_botstatus_NewLine1->start_y = 606;
				break;
			}
			case 0x04://jump
			{
				ui_default_botstatus_NewLine1->start_x = 1790;
        ui_default_botstatus_NewLine1->start_y = 675;
				break;
			}
		}

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_default_botstatus_5);
    SEND_MESSAGE((uint8_t *) &ui_default_botstatus_5, sizeof(ui_default_botstatus_5));
}

void _ui_remove_default_botstatus_5() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_default_botstatus_5.data[i].operate_tpyel = 3;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_default_botstatus_5);
    SEND_MESSAGE((uint8_t *) &ui_default_botstatus_5, sizeof(ui_default_botstatus_5));
}
