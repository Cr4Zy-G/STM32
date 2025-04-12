//
// Created by RM UI Designer
//

#ifndef UI_default_gamestatus_4_H
#define UI_default_gamestatus_4_H

#include "ui_interface.h"
#include "chassis_Task.h"

extern ui_interface_arc_t *ui_default_gamestatus_hurtshow;
extern ui_interface_number_t *ui_default_gamestatus_pitchangle;
extern ui_interface_line_t *ui_default_gamestatus_speedline1;
extern ui_interface_line_t *ui_default_gamestatus_speedline2;
extern ui_interface_line_t *ui_default_gamestatus_capjindutiao;
extern ui_interface_number_t *ui_default_gamestatus_speed;
extern ui_interface_number_t *ui_default_gamestatus_speed_set;


extern nuc_ui_t nuc_ui;

void _ui_init_default_gamestatus_4();
void _ui_update_default_gamestatus_4(int32_t angle,float capjindutiao,uint16_t pitchangle,float speedset,float speed);
void _ui_remove_default_gamestatus_4();

#endif //UI_default_gamestatus_4_H
