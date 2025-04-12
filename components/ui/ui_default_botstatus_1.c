//
// Created by RM UI Designer
//

#include "ui_default_botstatus_1.h"
#include "string.h"

#define FRAME_ID 0
#define GROUP_ID 4
#define START_ID 1

ui_string_frame_t ui_default_botstatus_1;

ui_interface_string_t* ui_default_botstatus_JUP = &ui_default_botstatus_1.option;

void _ui_init_default_botstatus_1() {
    ui_default_botstatus_1.option.figure_name[0] = FRAME_ID;
    ui_default_botstatus_1.option.figure_name[1] = GROUP_ID;
    ui_default_botstatus_1.option.figure_name[2] = START_ID;
    ui_default_botstatus_1.option.operate_tpyel = 1;
    ui_default_botstatus_1.option.figure_tpye = 7;
    ui_default_botstatus_1.option.layer = 0;
    ui_default_botstatus_1.option.font_size = 19;
    ui_default_botstatus_1.option.start_x = 1760;
    ui_default_botstatus_1.option.start_y = 705;
    ui_default_botstatus_1.option.color = 2;
    ui_default_botstatus_1.option.str_length = 3;
    ui_default_botstatus_1.option.width = 3;
    strcpy(ui_default_botstatus_JUP->string, "JUP");

    ui_proc_string_frame(&ui_default_botstatus_1);
    SEND_MESSAGE((uint8_t *) &ui_default_botstatus_1, sizeof(ui_default_botstatus_1));
}

void _ui_update_default_botstatus_1() {
    ui_default_botstatus_1.option.operate_tpyel = 2;

    ui_proc_string_frame(&ui_default_botstatus_1);
    SEND_MESSAGE((uint8_t *) &ui_default_botstatus_1, sizeof(ui_default_botstatus_1));
}

void _ui_remove_default_botstatus_1() {
    ui_default_botstatus_1.option.operate_tpyel = 3;

    ui_proc_string_frame(&ui_default_botstatus_1);
    SEND_MESSAGE((uint8_t *) &ui_default_botstatus_1, sizeof(ui_default_botstatus_1));
}