//
// Created by RM UI Designer
//

#include "ui_default_aimmode_4.h"

#define FRAME_ID 0
#define GROUP_ID 1
#define START_ID 4
#define OBJ_NUM 1
#define FRAME_OBJ_NUM 1

CAT(ui_, CAT(FRAME_OBJ_NUM, _frame_t)) ui_default_aimmode_4;
ui_interface_rect_t *ui_default_aimmode_aimmode_rect = (ui_interface_rect_t *)&(ui_default_aimmode_4.data[0]);

void _ui_init_default_aimmode_4() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_default_aimmode_4.data[i].figure_name[0] = FRAME_ID;
        ui_default_aimmode_4.data[i].figure_name[1] = GROUP_ID;
        ui_default_aimmode_4.data[i].figure_name[2] = i + START_ID;
        ui_default_aimmode_4.data[i].operate_tpyel = 1;
    }
    for (int i = OBJ_NUM; i < FRAME_OBJ_NUM; i++) {
        ui_default_aimmode_4.data[i].operate_tpyel = 0;
    }

    ui_default_aimmode_aimmode_rect->figure_tpye = 1;
    ui_default_aimmode_aimmode_rect->layer = 0;
    ui_default_aimmode_aimmode_rect->start_x = 815;
    ui_default_aimmode_aimmode_rect->start_y = 860;
    ui_default_aimmode_aimmode_rect->color = 3;
    ui_default_aimmode_aimmode_rect->width = 3;
    ui_default_aimmode_aimmode_rect->end_x = 935;
    ui_default_aimmode_aimmode_rect->end_y = 810;


    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_default_aimmode_4);
    SEND_MESSAGE((uint8_t *) &ui_default_aimmode_4, sizeof(ui_default_aimmode_4));
}

void _ui_update_default_aimmode_4(uint8_t aimmode) {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_default_aimmode_4.data[i].operate_tpyel = 2;
    }
		switch(aimmode)
		{
			case 0x00:
			{
				ui_default_aimmode_aimmode_rect->start_x = 815;
        ui_default_aimmode_aimmode_rect->start_y = 860;
        ui_default_aimmode_aimmode_rect->end_x = 935;
        ui_default_aimmode_aimmode_rect->end_y = 810;
				break;
			}
			case 0x01:
			{
				ui_default_aimmode_aimmode_rect->start_x = 1010;
        ui_default_aimmode_aimmode_rect->start_y = 860;
        ui_default_aimmode_aimmode_rect->end_x = 1095;
        ui_default_aimmode_aimmode_rect->end_y = 810;
				break;
			}
			default: break;
		}
    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_default_aimmode_4);
    SEND_MESSAGE((uint8_t *) &ui_default_aimmode_4, sizeof(ui_default_aimmode_4));
}

void _ui_remove_default_aimmode_4() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_default_aimmode_4.data[i].operate_tpyel = 3;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_default_aimmode_4);
    SEND_MESSAGE((uint8_t *) &ui_default_aimmode_4, sizeof(ui_default_aimmode_4));
}
