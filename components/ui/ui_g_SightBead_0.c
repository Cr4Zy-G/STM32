//
// Created by RM UI Designer
//

#include "ui_g_SightBead_0.h"

#define FRAME_ID 0
#define GROUP_ID 0
#define START_ID 0
#define OBJ_NUM 7
#define FRAME_OBJ_NUM 7

CAT(ui_, CAT(FRAME_OBJ_NUM, _frame_t)) ui_g_SightBead_0;
ui_interface_round_t *ui_g_SightBead_sightbead = (ui_interface_round_t *)&(ui_g_SightBead_0.data[0]);
ui_interface_line_t *ui_g_SightBead_right = (ui_interface_line_t *)&(ui_g_SightBead_0.data[1]);
ui_interface_line_t *ui_g_SightBead_left = (ui_interface_line_t *)&(ui_g_SightBead_0.data[2]);
ui_interface_line_t *ui_g_SightBead_up = (ui_interface_line_t *)&(ui_g_SightBead_0.data[3]);
ui_interface_round_t *ui_g_SightBead_point = (ui_interface_round_t *)&(ui_g_SightBead_0.data[4]);
ui_interface_line_t *ui_g_SightBead_down = (ui_interface_line_t *)&(ui_g_SightBead_0.data[5]);
ui_interface_line_t *ui_g_SightBead_sight_1 = (ui_interface_line_t *)&(ui_g_SightBead_0.data[6]);

uint16_t sightbead_offset_0 = 0;//Éä»÷×¼ÐÇÆ«²î

void _ui_init_g_SightBead_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_SightBead_0.data[i].figure_name[0] = FRAME_ID;
        ui_g_SightBead_0.data[i].figure_name[1] = GROUP_ID;
        ui_g_SightBead_0.data[i].figure_name[2] = i + START_ID;
        ui_g_SightBead_0.data[i].operate_tpyel = 1;
    }
    for (int i = OBJ_NUM; i < FRAME_OBJ_NUM; i++) {
        ui_g_SightBead_0.data[i].operate_tpyel = 0;
    }

    ui_g_SightBead_sightbead->figure_tpye = 2;
    ui_g_SightBead_sightbead->layer = 0;
    ui_g_SightBead_sightbead->r = 20;
    ui_g_SightBead_sightbead->start_x = 960 + sightbead_offset_0;
    ui_g_SightBead_sightbead->start_y = 540;
    ui_g_SightBead_sightbead->color = 6;
    ui_g_SightBead_sightbead->width = 3;

    ui_g_SightBead_right->figure_tpye = 0;
    ui_g_SightBead_right->layer = 0;
    ui_g_SightBead_right->start_x = 970 + sightbead_offset_0;
    ui_g_SightBead_right->start_y = 540;
    ui_g_SightBead_right->end_x = 990;
    ui_g_SightBead_right->end_y = 540;
    ui_g_SightBead_right->color = 6;
    ui_g_SightBead_right->width = 2;

    ui_g_SightBead_left->figure_tpye = 0;
    ui_g_SightBead_left->layer = 0;
    ui_g_SightBead_left->start_x = 930 + sightbead_offset_0;
    ui_g_SightBead_left->start_y = 540;
    ui_g_SightBead_left->end_x = 950;
    ui_g_SightBead_left->end_y = 540;
    ui_g_SightBead_left->color = 6;
    ui_g_SightBead_left->width = 2;

    ui_g_SightBead_up->figure_tpye = 0;
    ui_g_SightBead_up->layer = 0;
    ui_g_SightBead_up->start_x = 960 + sightbead_offset_0;
    ui_g_SightBead_up->start_y = 550;
    ui_g_SightBead_up->end_x = 960;
    ui_g_SightBead_up->end_y = 570;
    ui_g_SightBead_up->color = 6;
    ui_g_SightBead_up->width = 2;

    ui_g_SightBead_point->figure_tpye = 2;
    ui_g_SightBead_point->layer = 0;
    ui_g_SightBead_point->r = 1;
    ui_g_SightBead_point->start_x = 960 + sightbead_offset_0;
    ui_g_SightBead_point->start_y = 540;
    ui_g_SightBead_point->color = 6;
    ui_g_SightBead_point->width = 2;

    ui_g_SightBead_down->figure_tpye = 0;
    ui_g_SightBead_down->layer = 0;
    ui_g_SightBead_down->start_x = 960 + sightbead_offset_0;
    ui_g_SightBead_down->start_y = 340;
    ui_g_SightBead_down->end_x = 960;
    ui_g_SightBead_down->end_y = 530;
    ui_g_SightBead_down->color = 6;
    ui_g_SightBead_down->width = 2;

    ui_g_SightBead_sight_1->figure_tpye = 0;
    ui_g_SightBead_sight_1->layer = 0;
    ui_g_SightBead_sight_1->start_x = 935 + sightbead_offset_0;
    ui_g_SightBead_sight_1->start_y = 490;
    ui_g_SightBead_sight_1->end_x = 986;
    ui_g_SightBead_sight_1->end_y = 490;
    ui_g_SightBead_sight_1->color = 6;
    ui_g_SightBead_sight_1->width = 2;


    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_SightBead_0);
    SEND_MESSAGE((uint8_t *) &ui_g_SightBead_0, sizeof(ui_g_SightBead_0));
}

void _ui_update_g_SightBead_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_SightBead_0.data[i].operate_tpyel = 2;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_SightBead_0);
    SEND_MESSAGE((uint8_t *) &ui_g_SightBead_0, sizeof(ui_g_SightBead_0));
}

void _ui_remove_g_SightBead_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_SightBead_0.data[i].operate_tpyel = 3;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_SightBead_0);
    SEND_MESSAGE((uint8_t *) &ui_g_SightBead_0, sizeof(ui_g_SightBead_0));
}
