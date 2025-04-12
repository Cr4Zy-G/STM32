//
// Created by RM UI Designer
//

#include "ui_default_shootstatus_2.h"

#define FRAME_ID 0
#define GROUP_ID 2
#define START_ID 2
#define OBJ_NUM 2
#define FRAME_OBJ_NUM 2

CAT(ui_, CAT(FRAME_OBJ_NUM, _frame_t)) ui_default_shootstatus_2;
ui_interface_line_t *ui_default_shootstatus_lockstatus = (ui_interface_line_t *)&(ui_default_shootstatus_2.data[0]);
ui_interface_line_t *ui_default_shootstatus_fricstatus = (ui_interface_line_t *)&(ui_default_shootstatus_2.data[1]);

void _ui_init_default_shootstatus_2() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_default_shootstatus_2.data[i].figure_name[0] = FRAME_ID;
        ui_default_shootstatus_2.data[i].figure_name[1] = GROUP_ID;
        ui_default_shootstatus_2.data[i].figure_name[2] = i + START_ID;
        ui_default_shootstatus_2.data[i].operate_tpyel = 1;
    }
    for (int i = OBJ_NUM; i < FRAME_OBJ_NUM; i++) {
        ui_default_shootstatus_2.data[i].operate_tpyel = 0;
    }

    ui_default_shootstatus_lockstatus->figure_tpye = 0;
    ui_default_shootstatus_lockstatus->layer = 0;
    ui_default_shootstatus_lockstatus->start_x = 670;
    ui_default_shootstatus_lockstatus->start_y = 590;
    ui_default_shootstatus_lockstatus->color = 3;
    ui_default_shootstatus_lockstatus->width = 30;
    ui_default_shootstatus_lockstatus->end_x = 700;
    ui_default_shootstatus_lockstatus->end_y = 590;

    ui_default_shootstatus_fricstatus->figure_tpye = 0;
    ui_default_shootstatus_fricstatus->layer = 0;
    ui_default_shootstatus_fricstatus->start_x = 670;
    ui_default_shootstatus_fricstatus->start_y = 468;
    ui_default_shootstatus_fricstatus->color = 3;
    ui_default_shootstatus_fricstatus->width = 30;
    ui_default_shootstatus_fricstatus->end_x = 700;
    ui_default_shootstatus_fricstatus->end_y = 468;


    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_default_shootstatus_2);
    SEND_MESSAGE((uint8_t *) &ui_default_shootstatus_2, sizeof(ui_default_shootstatus_2));
}

void _ui_update_default_shootstatus_2(uint8_t lockstatrus,uint8_t fricstatus) {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_default_shootstatus_2.data[i].operate_tpyel = 2;
    }
		if(fricstatus == 1)
		{
			ui_default_shootstatus_fricstatus->color = 2;
		}
		else
		{
			ui_default_shootstatus_fricstatus->color = 3;
		}
		if(lockstatrus == 0)
		{
			ui_default_shootstatus_lockstatus->color = 3;
		}
		else
		{
			ui_default_shootstatus_lockstatus->color = 2;
		}
		

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_default_shootstatus_2);
    SEND_MESSAGE((uint8_t *) &ui_default_shootstatus_2, sizeof(ui_default_shootstatus_2));
}

void _ui_remove_default_shootstatus_2() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_default_shootstatus_2.data[i].operate_tpyel = 3;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_default_shootstatus_2);
    SEND_MESSAGE((uint8_t *) &ui_default_shootstatus_2, sizeof(ui_default_shootstatus_2));
}
