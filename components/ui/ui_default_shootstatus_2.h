//
// Created by RM UI Designer
//

#ifndef UI_default_shootstatus_2_H
#define UI_default_shootstatus_2_H

#include "ui_interface.h"

extern ui_interface_line_t *ui_default_shootstatus_lockstatus;
extern ui_interface_line_t *ui_default_shootstatus_fricstatus;

void _ui_init_default_shootstatus_2();
void _ui_update_default_shootstatus_2(uint8_t lockstatrus,uint8_t fricstatus);
void _ui_remove_default_shootstatus_2();

#endif //UI_default_shootstatus_2_H
