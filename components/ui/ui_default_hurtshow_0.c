//
// Created by RM UI Designer
//

#include "ui_default_hurtshow_0.h"

#define FRAME_ID 0
#define GROUP_ID 5
#define START_ID 0
#define OBJ_NUM 1
#define FRAME_OBJ_NUM 1

CAT(ui_, CAT(FRAME_OBJ_NUM, _frame_t)) ui_default_hurtshow_0;
ui_interface_arc_t *ui_default_hurtshow_hurtshow = (ui_interface_arc_t *)&(ui_default_hurtshow_0.data[0]);

void _ui_init_default_hurtshow_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_default_hurtshow_0.data[i].figure_name[0] = FRAME_ID;
        ui_default_hurtshow_0.data[i].figure_name[1] = GROUP_ID;
        ui_default_hurtshow_0.data[i].figure_name[2] = i + START_ID;
        ui_default_hurtshow_0.data[i].operate_tpyel = 1;
    }
    for (int i = OBJ_NUM; i < FRAME_OBJ_NUM; i++) {
        ui_default_hurtshow_0.data[i].operate_tpyel = 0;
    }

    ui_default_hurtshow_hurtshow->figure_tpye = 4;
    ui_default_hurtshow_hurtshow->layer = 0;
    ui_default_hurtshow_hurtshow->rx = 209;
    ui_default_hurtshow_hurtshow->ry = 209;
    ui_default_hurtshow_hurtshow->start_x = 960;
    ui_default_hurtshow_hurtshow->start_y = 540;
    ui_default_hurtshow_hurtshow->color = 0;
    ui_default_hurtshow_hurtshow->width = 4;
    ui_default_hurtshow_hurtshow->start_angle = 0;
    ui_default_hurtshow_hurtshow->end_angle = 90;


    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_default_hurtshow_0);
    SEND_MESSAGE((uint8_t *) &ui_default_hurtshow_0, sizeof(ui_default_hurtshow_0));
}

void _ui_update_default_hurtshow_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_default_hurtshow_0.data[i].operate_tpyel = 2;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_default_hurtshow_0);
    SEND_MESSAGE((uint8_t *) &ui_default_hurtshow_0, sizeof(ui_default_hurtshow_0));
}

void _ui_remove_default_hurtshow_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_default_hurtshow_0.data[i].operate_tpyel = 3;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_default_hurtshow_0);
    SEND_MESSAGE((uint8_t *) &ui_default_hurtshow_0, sizeof(ui_default_hurtshow_0));
}
