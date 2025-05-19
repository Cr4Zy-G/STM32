//
// Created by RM UI Designer
//

#include "ui_g_SightBead_1.h"

#define FRAME_ID 0
#define GROUP_ID 0
#define START_ID 7
#define OBJ_NUM 3
#define FRAME_OBJ_NUM 5

CAT(ui_, CAT(FRAME_OBJ_NUM, _frame_t)) ui_g_SightBead_1;
ui_interface_line_t *ui_g_SightBead_sight_2 = (ui_interface_line_t *)&(ui_g_SightBead_1.data[0]);
ui_interface_line_t *ui_g_SightBead_sight_3 = (ui_interface_line_t *)&(ui_g_SightBead_1.data[1]);
ui_interface_line_t *ui_g_SightBead_sight_4 = (ui_interface_line_t *)&(ui_g_SightBead_1.data[2]);

uint16_t sightbead_offset_1 = 0;//Éä»÷×¼ÐÇÆ«²î

void _ui_init_g_SightBead_1() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_SightBead_1.data[i].figure_name[0] = FRAME_ID;
        ui_g_SightBead_1.data[i].figure_name[1] = GROUP_ID;
        ui_g_SightBead_1.data[i].figure_name[2] = i + START_ID;
        ui_g_SightBead_1.data[i].operate_tpyel = 1;
    }
    for (int i = OBJ_NUM; i < FRAME_OBJ_NUM; i++) {
        ui_g_SightBead_1.data[i].operate_tpyel = 0;
    }

    ui_g_SightBead_sight_2->figure_tpye = 0;
    ui_g_SightBead_sight_2->layer = 0;
    ui_g_SightBead_sight_2->start_x = 940 + sightbead_offset_1;
    ui_g_SightBead_sight_2->start_y = 440;
    ui_g_SightBead_sight_2->end_x = 980;
    ui_g_SightBead_sight_2->end_y = 440;
    ui_g_SightBead_sight_2->color = 6;
    ui_g_SightBead_sight_2->width = 2;

    ui_g_SightBead_sight_3->figure_tpye = 0;
    ui_g_SightBead_sight_3->layer = 0;
    ui_g_SightBead_sight_3->start_x = 945 + sightbead_offset_1;
    ui_g_SightBead_sight_3->start_y = 390;
    ui_g_SightBead_sight_3->end_x = 975;
    ui_g_SightBead_sight_3->end_y = 390;
    ui_g_SightBead_sight_3->color = 6;
    ui_g_SightBead_sight_3->width = 2;

    ui_g_SightBead_sight_4->figure_tpye = 0;
    ui_g_SightBead_sight_4->layer = 0;
    ui_g_SightBead_sight_4->start_x = 950 + sightbead_offset_1;
    ui_g_SightBead_sight_4->start_y = 340;
    ui_g_SightBead_sight_4->end_x = 970;
    ui_g_SightBead_sight_4->end_y = 340;
    ui_g_SightBead_sight_4->color = 6;
    ui_g_SightBead_sight_4->width = 2;


    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_SightBead_1);
    SEND_MESSAGE((uint8_t *) &ui_g_SightBead_1, sizeof(ui_g_SightBead_1));
}

void _ui_update_g_SightBead_1() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_SightBead_1.data[i].operate_tpyel = 2;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_SightBead_1);
    SEND_MESSAGE((uint8_t *) &ui_g_SightBead_1, sizeof(ui_g_SightBead_1));
}

void _ui_remove_g_SightBead_1() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_SightBead_1.data[i].operate_tpyel = 3;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_SightBead_1);
    SEND_MESSAGE((uint8_t *) &ui_g_SightBead_1, sizeof(ui_g_SightBead_1));
}
