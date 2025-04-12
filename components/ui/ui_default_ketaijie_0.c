//
// Created by RM UI Designer
//

#include "ui_default_ketaijie_0.h"

#define FRAME_ID 0
#define GROUP_ID 6
#define START_ID 0
#define OBJ_NUM 2
#define FRAME_OBJ_NUM 2

CAT(ui_, CAT(FRAME_OBJ_NUM, _frame_t)) ui_default_ketaijie_0;
ui_interface_line_t *ui_default_ketaijie_ketaijie1 = (ui_interface_line_t *)&(ui_default_ketaijie_0.data[0]);
ui_interface_line_t *ui_default_ketaijie_ketaijie2 = (ui_interface_line_t *)&(ui_default_ketaijie_0.data[1]);

void _ui_init_default_ketaijie_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_default_ketaijie_0.data[i].figure_name[0] = FRAME_ID;
        ui_default_ketaijie_0.data[i].figure_name[1] = GROUP_ID;
        ui_default_ketaijie_0.data[i].figure_name[2] = i + START_ID;
        ui_default_ketaijie_0.data[i].operate_tpyel = 1;
    }
    for (int i = OBJ_NUM; i < FRAME_OBJ_NUM; i++) {
        ui_default_ketaijie_0.data[i].operate_tpyel = 0;
    }

    ui_default_ketaijie_ketaijie1->figure_tpye = 0;
    ui_default_ketaijie_ketaijie1->layer = 0;
    ui_default_ketaijie_ketaijie1->start_x = 643;
    ui_default_ketaijie_ketaijie1->start_y = 206;
    ui_default_ketaijie_ketaijie1->end_x = 1281;
    ui_default_ketaijie_ketaijie1->end_y = 209;
    ui_default_ketaijie_ketaijie1->color = 0;
    ui_default_ketaijie_ketaijie1->width = 5;

    ui_default_ketaijie_ketaijie2->figure_tpye = 0;
    ui_default_ketaijie_ketaijie2->layer = 0;
    ui_default_ketaijie_ketaijie2->start_x = 590;
    ui_default_ketaijie_ketaijie2->start_y = 412;
    ui_default_ketaijie_ketaijie2->end_x = 1330;
    ui_default_ketaijie_ketaijie2->end_y = 412;
    ui_default_ketaijie_ketaijie2->color = 0;
    ui_default_ketaijie_ketaijie2->width = 5;


    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_default_ketaijie_0);
    SEND_MESSAGE((uint8_t *) &ui_default_ketaijie_0, sizeof(ui_default_ketaijie_0));
}

void _ui_update_default_ketaijie_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_default_ketaijie_0.data[i].operate_tpyel = 2;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_default_ketaijie_0);
    SEND_MESSAGE((uint8_t *) &ui_default_ketaijie_0, sizeof(ui_default_ketaijie_0));
}

void _ui_remove_default_ketaijie_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_default_ketaijie_0.data[i].operate_tpyel = 3;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_default_ketaijie_0);
    SEND_MESSAGE((uint8_t *) &ui_default_ketaijie_0, sizeof(ui_default_ketaijie_0));
}
