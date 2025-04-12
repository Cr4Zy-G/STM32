//
// Created by RM UI Designer
//

#include "ui_default_AIM_SHOW_0.h"

#define FRAME_ID 0
#define GROUP_ID 5
#define START_ID 0
#define OBJ_NUM  7
#define FRAME_OBJ_NUM 7

CAT(ui_, CAT(FRAME_OBJ_NUM, _frame_t)) ui_default_AIM_SHOW_0;
ui_interface_number_t *ui_default_AIM_SHOW_aim_ID = (ui_interface_number_t *)&(ui_default_AIM_SHOW_0.data[0]);
ui_interface_number_t *ui_default_AIM_SHOW_robo_HP = (ui_interface_number_t *)&(ui_default_AIM_SHOW_0.data[1]);
ui_interface_line_t *ui_default_aim_line1 = (ui_interface_line_t *)&(ui_default_AIM_SHOW_0.data[2]);
ui_interface_line_t *ui_default_aim_line2 = (ui_interface_line_t *)&(ui_default_AIM_SHOW_0.data[3]);
ui_interface_line_t *ui_default_aim_line3 = (ui_interface_line_t *)&(ui_default_AIM_SHOW_0.data[4]);
ui_interface_line_t *ui_default_aim_line4 = (ui_interface_line_t *)&(ui_default_AIM_SHOW_0.data[5]);
ui_interface_line_t *ui_default_aim_line5 = (ui_interface_line_t *)&(ui_default_AIM_SHOW_0.data[6]);

void _ui_init_default_AIM_SHOW_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_default_AIM_SHOW_0.data[i].figure_name[0] = FRAME_ID;
        ui_default_AIM_SHOW_0.data[i].figure_name[1] = GROUP_ID;
        ui_default_AIM_SHOW_0.data[i].figure_name[2] = i + START_ID;
        ui_default_AIM_SHOW_0.data[i].operate_tpyel = 1;
    }
    for (int i = OBJ_NUM; i < FRAME_OBJ_NUM; i++) {
        ui_default_AIM_SHOW_0.data[i].operate_tpyel = 0;
    }

    ui_default_AIM_SHOW_aim_ID->figure_tpye = 6;
    ui_default_AIM_SHOW_aim_ID->layer = 1;
    ui_default_AIM_SHOW_aim_ID->font_size = 17;
    ui_default_AIM_SHOW_aim_ID->start_x = 675;
    ui_default_AIM_SHOW_aim_ID->start_y = 600;
    ui_default_AIM_SHOW_aim_ID->color = 4;
    ui_default_AIM_SHOW_aim_ID->number = 0;
    ui_default_AIM_SHOW_aim_ID->width = 3;

    ui_default_AIM_SHOW_robo_HP->figure_tpye = 5;
    ui_default_AIM_SHOW_robo_HP->layer = 1;
    ui_default_AIM_SHOW_robo_HP->font_size = 17;
    ui_default_AIM_SHOW_robo_HP->start_x = 955;
    ui_default_AIM_SHOW_robo_HP->start_y = 720;
    ui_default_AIM_SHOW_robo_HP->color = 4;
    ui_default_AIM_SHOW_robo_HP->number = -1000;
    ui_default_AIM_SHOW_robo_HP->width = 3;
		
    ui_default_aim_line1->figure_tpye = 0;
    ui_default_aim_line1->layer = 1;
    ui_default_aim_line1->start_x = 944;
    ui_default_aim_line1->start_y = 133;
    ui_default_aim_line1->end_x = 944;
    ui_default_aim_line1->end_y = 660;
    ui_default_aim_line1->color = 4;
    ui_default_aim_line1->width = 2;
		
    ui_default_aim_line2->figure_tpye = 0;
    ui_default_aim_line2->layer = 1;
    ui_default_aim_line2->start_x = 930;
    ui_default_aim_line2->start_y = 270;
    ui_default_aim_line2->end_x = 980;
    ui_default_aim_line2->end_y = 270;
    ui_default_aim_line2->color = 4;
    ui_default_aim_line2->width = 2;
		
    ui_default_aim_line3->figure_tpye = 0;
    ui_default_aim_line3->layer = 1;
    ui_default_aim_line3->start_x = 920;
    ui_default_aim_line3->start_y = 360;
    ui_default_aim_line3->end_x = 1000;
    ui_default_aim_line3->end_y = 360;
    ui_default_aim_line3->color = 4;
    ui_default_aim_line3->width = 2;
		
    ui_default_aim_line4->figure_tpye = 0;
    ui_default_aim_line4->layer = 1;
    ui_default_aim_line4->start_x = 900;
    ui_default_aim_line4->start_y = 431;
    ui_default_aim_line4->end_x = 1020;
    ui_default_aim_line4->end_y = 431;
    ui_default_aim_line4->color = 4;
    ui_default_aim_line4->width = 2;
		
    ui_default_aim_line5->figure_tpye = 0;
    ui_default_aim_line5->layer = 1;
    ui_default_aim_line5->start_x = 890;
    ui_default_aim_line5->start_y = 500;
    ui_default_aim_line5->end_x = 1030;
    ui_default_aim_line5->end_y = 500;
    ui_default_aim_line5->color = 4;
    ui_default_aim_line5->width = 2;


    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_default_AIM_SHOW_0);
    SEND_MESSAGE((uint8_t *) &ui_default_AIM_SHOW_0, sizeof(ui_default_AIM_SHOW_0));
}

void _ui_update_default_AIM_SHOW_0(int32_t aim_ID,float robo_distance) {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_default_AIM_SHOW_0.data[i].operate_tpyel = 2;
    }

		ui_default_AIM_SHOW_aim_ID->number = aim_ID;
		
		ui_default_AIM_SHOW_robo_HP->number = (int)(robo_distance*1000);
	
    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_default_AIM_SHOW_0);
    SEND_MESSAGE((uint8_t *) &ui_default_AIM_SHOW_0, sizeof(ui_default_AIM_SHOW_0));
}

void _ui_remove_default_AIM_SHOW_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_default_AIM_SHOW_0.data[i].operate_tpyel = 3;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_default_AIM_SHOW_0);
    SEND_MESSAGE((uint8_t *) &ui_default_AIM_SHOW_0, sizeof(ui_default_AIM_SHOW_0));
}
