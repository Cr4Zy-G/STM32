//
// Created by RM UI Designer
//

#include "ui_g_CAP_0.h"

#define FRAME_ID 0
#define GROUP_ID 2
#define START_ID 0
#define OBJ_NUM 6
#define FRAME_OBJ_NUM 7

CAT(ui_, CAT(FRAME_OBJ_NUM, _frame_t)) ui_g_CAP_0;
ui_interface_arc_t *ui_g_CAP_cap_l = (ui_interface_arc_t *)&(ui_g_CAP_0.data[0]);
ui_interface_line_t *ui_g_CAP_cap_down = (ui_interface_line_t *)&(ui_g_CAP_0.data[1]);
ui_interface_line_t *ui_g_CAP_cap_up = (ui_interface_line_t *)&(ui_g_CAP_0.data[2]);
ui_interface_arc_t *ui_g_CAP_cap_r = (ui_interface_arc_t *)&(ui_g_CAP_0.data[3]);
ui_interface_arc_t *ui_g_CAP_cap_warning_1 = (ui_interface_arc_t *)&(ui_g_CAP_0.data[4]);
ui_interface_line_t *ui_g_CAP_cap_warning_2 = (ui_interface_line_t *)&(ui_g_CAP_0.data[5]);

void _ui_init_g_CAP_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_CAP_0.data[i].figure_name[0] = FRAME_ID;
        ui_g_CAP_0.data[i].figure_name[1] = GROUP_ID;
        ui_g_CAP_0.data[i].figure_name[2] = i + START_ID;
        ui_g_CAP_0.data[i].operate_tpyel = 1;
    }
    for (int i = OBJ_NUM; i < FRAME_OBJ_NUM; i++) {
        ui_g_CAP_0.data[i].operate_tpyel = 0;
    }

    ui_g_CAP_cap_l->figure_tpye = 4;
    ui_g_CAP_cap_l->layer = 0;
    ui_g_CAP_cap_l->rx = 370;
    ui_g_CAP_cap_l->ry = 370;
    ui_g_CAP_cap_l->start_x = 960;
    ui_g_CAP_cap_l->start_y = 540;
    ui_g_CAP_cap_l->color = 8;
    ui_g_CAP_cap_l->width = 2;
    ui_g_CAP_cap_l->start_angle = 55;
    ui_g_CAP_cap_l->end_angle = 125;

    ui_g_CAP_cap_down->figure_tpye = 0;
    ui_g_CAP_cap_down->layer = 0;
    ui_g_CAP_cap_down->start_x = 1262;
    ui_g_CAP_cap_down->start_y = 328;
    ui_g_CAP_cap_down->end_x = 1279;
    ui_g_CAP_cap_down->end_y = 318;
    ui_g_CAP_cap_down->color = 8;
    ui_g_CAP_cap_down->width = 2;

    ui_g_CAP_cap_up->figure_tpye = 0;
    ui_g_CAP_cap_up->layer = 0;
    ui_g_CAP_cap_up->start_x = 1264;
    ui_g_CAP_cap_up->start_y = 752;
    ui_g_CAP_cap_up->end_x = 1279;
    ui_g_CAP_cap_up->end_y = 763;
    ui_g_CAP_cap_up->color = 8;
    ui_g_CAP_cap_up->width = 2;

    ui_g_CAP_cap_r->figure_tpye = 4;
    ui_g_CAP_cap_r->layer = 0;
    ui_g_CAP_cap_r->rx = 390;
    ui_g_CAP_cap_r->ry = 390;
    ui_g_CAP_cap_r->start_x = 960;
    ui_g_CAP_cap_r->start_y = 540;
    ui_g_CAP_cap_r->color = 8;
    ui_g_CAP_cap_r->width = 2;
    ui_g_CAP_cap_r->start_angle = 55;
    ui_g_CAP_cap_r->end_angle = 125;

    ui_g_CAP_cap_warning_1->figure_tpye = 4;
    ui_g_CAP_cap_warning_1->layer = 0;
    ui_g_CAP_cap_warning_1->rx = 365;
    ui_g_CAP_cap_warning_1->ry = 365;
    ui_g_CAP_cap_warning_1->start_x = 960;
    ui_g_CAP_cap_warning_1->start_y = 540;
    ui_g_CAP_cap_warning_1->color = 5;
    ui_g_CAP_cap_warning_1->width = 5;
    ui_g_CAP_cap_warning_1->start_angle = 106;
    ui_g_CAP_cap_warning_1->end_angle = 126;

    ui_g_CAP_cap_warning_2->figure_tpye = 0;
    ui_g_CAP_cap_warning_2->layer = 0;
    ui_g_CAP_cap_warning_2->start_x = 1258;
    ui_g_CAP_cap_warning_2->start_y = 327;
    ui_g_CAP_cap_warning_2->end_x = 1277;
    ui_g_CAP_cap_warning_2->end_y = 315;
    ui_g_CAP_cap_warning_2->color = 5;
    ui_g_CAP_cap_warning_2->width = 3;

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_CAP_0);
    SEND_MESSAGE((uint8_t *) &ui_g_CAP_0, sizeof(ui_g_CAP_0));
}

void _ui_update_g_CAP_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_CAP_0.data[i].operate_tpyel = 2;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_CAP_0);
    SEND_MESSAGE((uint8_t *) &ui_g_CAP_0, sizeof(ui_g_CAP_0));
}

void _ui_remove_g_CAP_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_CAP_0.data[i].operate_tpyel = 3;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_CAP_0);
    SEND_MESSAGE((uint8_t *) &ui_g_CAP_0, sizeof(ui_g_CAP_0));
}
