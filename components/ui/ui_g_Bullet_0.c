//
// Created by RM UI Designer
//

#include "ui_g_Bullet_0.h"

#define FRAME_ID 0
#define GROUP_ID 5
#define START_ID 0
#define OBJ_NUM 1
#define FRAME_OBJ_NUM 1

CAT(ui_, CAT(FRAME_OBJ_NUM, _frame_t)) ui_g_Bullet_0;
ui_interface_rect_t *ui_g_Bullet_max = (ui_interface_rect_t *)&(ui_g_Bullet_0.data[0]);
ui_interface_number_t *ui_g_Bullet_bullet = (ui_interface_number_t *)&(ui_g_Bullet_0.data[1]);

void _ui_init_g_Bullet_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_Bullet_0.data[i].figure_name[0] = FRAME_ID;
        ui_g_Bullet_0.data[i].figure_name[1] = GROUP_ID;
        ui_g_Bullet_0.data[i].figure_name[2] = i + START_ID;
        ui_g_Bullet_0.data[i].operate_tpyel = 1;
    }
    for (int i = OBJ_NUM; i < FRAME_OBJ_NUM; i++) {
        ui_g_Bullet_0.data[i].operate_tpyel = 0;
    }

    ui_g_Bullet_max->figure_tpye = 1;
    ui_g_Bullet_max->layer = 0;
    ui_g_Bullet_max->start_x = 610;//485;
    ui_g_Bullet_max->start_y = 390;
    ui_g_Bullet_max->color = 6;
    ui_g_Bullet_max->width = 1;
    ui_g_Bullet_max->end_x = 630;//500;
    ui_g_Bullet_max->end_y = 690;

//    ui_g_Bullet_bullet->figure_tpye = 6;
//    ui_g_Bullet_bullet->layer = 0;
//    ui_g_Bullet_bullet->font_size = 15;
//    ui_g_Bullet_bullet->start_x = 485;
//    ui_g_Bullet_bullet->start_y = 730;
//    ui_g_Bullet_bullet->color = 8;
//    ui_g_Bullet_bullet->number = 0;
//    ui_g_Bullet_bullet->width = 2;


    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_Bullet_0);
    SEND_MESSAGE((uint8_t *) &ui_g_Bullet_0, sizeof(ui_g_Bullet_0));
}

void _ui_update_g_Bullet_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_Bullet_0.data[i].operate_tpyel = 2;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_Bullet_0);
    SEND_MESSAGE((uint8_t *) &ui_g_Bullet_0, sizeof(ui_g_Bullet_0));
}

void _ui_remove_g_Bullet_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_g_Bullet_0.data[i].operate_tpyel = 3;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_g_Bullet_0);
    SEND_MESSAGE((uint8_t *) &ui_g_Bullet_0, sizeof(ui_g_Bullet_0));
}
