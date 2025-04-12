//
// Created by RM UI Designer
//

#include "ui_default_aimmode_2.h"
#include "string.h"

#define FRAME_ID 0
#define GROUP_ID 1
#define START_ID 2

ui_string_frame_t ui_default_aimmode_2;

ui_interface_string_t* ui_default_aimmode_LARBUFF = &ui_default_aimmode_2.option;

void _ui_init_default_aimmode_2() {
    ui_default_aimmode_2.option.figure_name[0] = FRAME_ID;
    ui_default_aimmode_2.option.figure_name[1] = GROUP_ID;
    ui_default_aimmode_2.option.figure_name[2] = START_ID;
    ui_default_aimmode_2.option.operate_tpyel = 1;
    ui_default_aimmode_2.option.figure_tpye = 7;
    ui_default_aimmode_2.option.layer = 0;
    ui_default_aimmode_2.option.font_size = 0;
    ui_default_aimmode_2.option.start_x = 0;
    ui_default_aimmode_2.option.start_y = 0;
    ui_default_aimmode_2.option.color = 2;
    ui_default_aimmode_2.option.str_length = 1;
    ui_default_aimmode_2.option.width = 0;
    strcpy(ui_default_aimmode_LARBUFF->string, "!");

    ui_proc_string_frame(&ui_default_aimmode_2);
    SEND_MESSAGE((uint8_t *) &ui_default_aimmode_2, sizeof(ui_default_aimmode_2));
}

void _ui_update_default_aimmode_2(uint8_t flag) {
    ui_default_aimmode_2.option.operate_tpyel = 2;
	
		switch(flag) 
		{
			case 0:
				ui_default_aimmode_2.option.font_size = 0;
				ui_default_aimmode_2.option.start_x = 0;
				ui_default_aimmode_2.option.start_y = 0;
				ui_default_aimmode_2.option.width = 0;
				break;
			case 1:
				ui_default_aimmode_2.option.font_size = 35;
				ui_default_aimmode_2.option.start_x = 1920/2-30;
				ui_default_aimmode_2.option.start_y = 1080/2+30;
				ui_default_aimmode_2.option.width = 7;
				ui_default_aimmode_2.option.color = 4;
				break;
			case 2:
				ui_default_aimmode_2.option.font_size = 35;
				ui_default_aimmode_2.option.start_x = 1920/2-30;
				ui_default_aimmode_2.option.start_y = 1080/2+30;
				ui_default_aimmode_2.option.width = 7;
				ui_default_aimmode_2.option.color = 3;
				break;
			default:break;
		}

    ui_proc_string_frame(&ui_default_aimmode_2);
    SEND_MESSAGE((uint8_t *) &ui_default_aimmode_2, sizeof(ui_default_aimmode_2));
}

void _ui_remove_default_aimmode_2() {
    ui_default_aimmode_2.option.operate_tpyel = 3;

    ui_proc_string_frame(&ui_default_aimmode_2);
    SEND_MESSAGE((uint8_t *) &ui_default_aimmode_2, sizeof(ui_default_aimmode_2));
}