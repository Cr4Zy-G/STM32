//
// Created by RM UI Designer
//

#ifndef UI_g_update_0_H
#define UI_g_update_0_H

#include "ui_interface.h"

extern ui_interface_arc_t *ui_g_update_capacitance;
extern ui_interface_arc_t *ui_g_update_chassis;
extern ui_interface_number_t *ui_g_update_pitch_angle;
extern ui_interface_line_t *ui_g_update_pitch_angle_zero;
extern ui_interface_line_t *ui_g_update_bullet;

void _ui_init_g_update_0();
void _ui_update_g_update_0(uint32_t cap_angle, uint32_t motor_ecd, float pitch_angle, uint16_t bullet, float speed_mode, uint8_t autoaim_mode, uint8_t auto_aim, float speed);
void _ui_remove_g_update_0();

#endif //UI_g_update_0_H
