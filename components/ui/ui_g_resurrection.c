//
// Created by RM UI Designer
// Static Edition
//

#include <string.h>
#include "ui_g_resurrection.h"

#define FRAME_ID 0
#define GROUP_ID 6
#define START_ID 0
#define OBJ_NUM 6
#define FRAME_OBJ_NUM 7

ui_string_frame_t ui_g_resurrection_0;
ui_interface_string_t* ui_g_Ungroup_hero = &(ui_g_resurrection_0.option);

void _ui_init_g_resurrection_0() {
    ui_g_resurrection_0.option.figure_name[0] = FRAME_ID;
    ui_g_resurrection_0.option.figure_name[1] = GROUP_ID;
    ui_g_resurrection_0.option.figure_name[2] = 0;
    ui_g_resurrection_0.option.operate_tpyel = 1;

    ui_g_Ungroup_hero->figure_tpye = 7;
    ui_g_Ungroup_hero->operate_tpyel = 1;
    ui_g_Ungroup_hero->layer = 0;
    ui_g_Ungroup_hero->color = 5;
    ui_g_Ungroup_hero->start_x = 650;
    ui_g_Ungroup_hero->start_y = 761;
    ui_g_Ungroup_hero->width = 4;
    ui_g_Ungroup_hero->font_size = 35;
    ui_g_Ungroup_hero->str_length = 24;
    strcpy(ui_g_Ungroup_hero->string, "HERO_RESURRECTION");


    ui_proc_string_frame(&ui_g_resurrection_0);
    SEND_MESSAGE((uint8_t *) &ui_g_resurrection_0, sizeof(ui_g_resurrection_0));
}

void _ui_update_g_resurrection_0() {
    ui_g_resurrection_0.option.operate_tpyel = 2;

    ui_proc_string_frame(&ui_g_resurrection_0);
    SEND_MESSAGE((uint8_t *) &ui_g_resurrection_0, sizeof(ui_g_resurrection_0));
}

void _ui_remove_g_resurrection_0() {
    ui_g_resurrection_0.option.operate_tpyel = 3;

    ui_proc_string_frame(&ui_g_resurrection_0);
    SEND_MESSAGE((uint8_t *) &ui_g_resurrection_0, sizeof(ui_g_resurrection_0));
}
ui_string_frame_t ui_g_resurrection_1;
ui_interface_string_t* ui_g_Ungroup_infantry = &(ui_g_resurrection_1.option);

void _ui_init_g_resurrection_1() {
    ui_g_resurrection_1.option.figure_name[0] = 0;
    ui_g_resurrection_1.option.figure_name[1] = GROUP_ID;
    ui_g_resurrection_1.option.figure_name[2] = 1;
    ui_g_resurrection_1.option.operate_tpyel = 1;

    ui_g_Ungroup_infantry->figure_tpye = 7;
    ui_g_Ungroup_infantry->operate_tpyel = 1;
    ui_g_Ungroup_infantry->layer = 0;
    ui_g_Ungroup_infantry->color = 6;
    ui_g_Ungroup_infantry->start_x = 750;
    ui_g_Ungroup_infantry->start_y = 704;
    ui_g_Ungroup_infantry->width = 3;
    ui_g_Ungroup_infantry->font_size = 20;
    ui_g_Ungroup_infantry->str_length = 24;
    strcpy(ui_g_Ungroup_infantry->string, "INFANTRY_RESURRECTION");


    ui_proc_string_frame(&ui_g_resurrection_1);
    SEND_MESSAGE((uint8_t *) &ui_g_resurrection_1, sizeof(ui_g_resurrection_1));
}

void _ui_update_g_resurrection_1() {
    ui_g_resurrection_1.option.operate_tpyel = 2;

    ui_proc_string_frame(&ui_g_resurrection_1);
    SEND_MESSAGE((uint8_t *) &ui_g_resurrection_1, sizeof(ui_g_resurrection_1));
}

void _ui_remove_g_resurrection_1() {
    ui_g_resurrection_1.option.operate_tpyel = 3;

    ui_proc_string_frame(&ui_g_resurrection_1);
    SEND_MESSAGE((uint8_t *) &ui_g_resurrection_1, sizeof(ui_g_resurrection_1));
}

void ui_init_g_Ungroup() {
    _ui_init_g_resurrection_0();
    _ui_init_g_resurrection_1();
}

void ui_update_g_Ungroup() {
    _ui_update_g_resurrection_0();
    _ui_update_g_resurrection_1();
}

void ui_remove_g_Ungroup() {
    _ui_remove_g_resurrection_0();
    _ui_remove_g_resurrection_1();
}

