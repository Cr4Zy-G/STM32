//
// Created by RM UI Designer
//

#include "ui_g_Path_Line_0.h"

#define FRAME_ID 0
#define GROUP_ID 3
#define START_ID 0
#define OBJ_NUM 2
#define FRAME_OBJ_NUM 2

CAT(ui_, CAT(FRAME_OBJ_NUM, _frame_t)) ui_g_Path_Line_0;
ui_interface_line_t *ui_g_Path_Line_path_line_1 = (ui_interface_line_t *)&(ui_g_Path_Line_0.data[0]);
ui_interface_line_t *ui_g_Path_Line_path_line_2 = (ui_interface_line_t *)&(ui_g_Path_Line_0.data[1]);

void _ui_init_g_Path_Line_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_Path_Line_0.data[i].figure_name[0] = FRAME_ID;
        ui_g_Path_Line_0.data[i].figure_name[1] = GROUP_ID;
        ui_g_Path_Line_0.data[i].figure_name[2] = i + START_ID;
        ui_g_Path_Line_0.data[i].operate_tpyel = 1;
    }
    for (int i = OBJ_NUM; i < FRAME_OBJ_NUM; i++) {
        ui_g_Path_Line_0.data[i].operate_tpyel = 0;
    }

    ui_g_Path_Line_path_line_1->figure_tpye = 0;
    ui_g_Path_Line_path_line_1->layer = 0;
    ui_g_Path_Line_path_line_1->start_x = 1920-1340;
    ui_g_Path_Line_path_line_1->start_y = 0;
    ui_g_Path_Line_path_line_1->end_x = 1920-1030;
    ui_g_Path_Line_path_line_1->end_y = 470;
    ui_g_Path_Line_path_line_1->color = 5;
    ui_g_Path_Line_path_line_1->width = 3;

    ui_g_Path_Line_path_line_2->figure_tpye = 0;
    ui_g_Path_Line_path_line_2->layer = 0;
    ui_g_Path_Line_path_line_2->start_x = 1340;
    ui_g_Path_Line_path_line_2->start_y = 0;
    ui_g_Path_Line_path_line_2->end_x = 1030;
    ui_g_Path_Line_path_line_2->end_y = 470;
    ui_g_Path_Line_path_line_2->color = 5;
    ui_g_Path_Line_path_line_2->width = 3;



    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_Path_Line_0);
    SEND_MESSAGE((uint8_t *) &ui_g_Path_Line_0, sizeof(ui_g_Path_Line_0));
}

void _ui_update_g_Path_Line_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_Path_Line_0.data[i].operate_tpyel = 2;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_Path_Line_0);
    SEND_MESSAGE((uint8_t *) &ui_g_Path_Line_0, sizeof(ui_g_Path_Line_0));
}

void _ui_remove_g_Path_Line_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_Path_Line_0.data[i].operate_tpyel = 3;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_Path_Line_0);
    SEND_MESSAGE((uint8_t *) &ui_g_Path_Line_0, sizeof(ui_g_Path_Line_0));
}
