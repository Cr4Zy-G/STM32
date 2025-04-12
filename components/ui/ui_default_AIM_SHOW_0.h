//
// Created by RM UI Designer
//

#ifndef UI_default_AIM_SHOW_0_H
#define UI_default_AIM_SHOW_0_H

#include "ui_interface.h"

extern ui_interface_number_t *ui_default_AIM_SHOW_aim_ID;
extern ui_interface_number_t *ui_default_AIM_SHOW_robo_HP;
extern ui_interface_line_t *ui_default_aim_line1;
extern ui_interface_line_t *ui_default_aim_line2;
extern ui_interface_line_t *ui_default_aim_line3;
extern ui_interface_line_t *ui_default_aim_line4;
extern ui_interface_line_t *ui_default_aim_line5;


void _ui_init_default_AIM_SHOW_0();
void _ui_update_default_AIM_SHOW_0(int32_t aim_ID,float robo_distance);
void _ui_remove_default_AIM_SHOW_0();

#endif //UI_default_AIM_SHOW_0_H
