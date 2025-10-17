//
// Created by RM UI Designer
// Dynamic Edition
//

#ifndef UI_g_H
#define UI_g_H

#include "ui_interface.h"        

extern ui_interface_figure_t ui_g_now_figures[5];
extern uint8_t ui_g_dirty_figure[5];
extern ui_interface_string_t ui_g_now_strings[1];
extern uint8_t ui_g_dirty_string[1];

#define ui_g_Ungroup_Shootline1 ((ui_interface_line_t*)&(ui_g_now_figures[0]))
#define ui_g_Ungroup_Shootline2 ((ui_interface_line_t*)&(ui_g_now_figures[1]))
#define ui_g_Ungroup_Shootline3 ((ui_interface_line_t*)&(ui_g_now_figures[2]))
#define ui_g_Ungroup_Shootline4 ((ui_interface_line_t*)&(ui_g_now_figures[3]))
#define ui_g_Ungroup_SuperPower_flag ((ui_interface_round_t*)&(ui_g_now_figures[4]))

#define ui_g_Ungroup_Chassis_State (&(ui_g_now_strings[0]))

#ifdef MANUAL_DIRTY
#define ui_g_Ungroup_Shootline1_dirty (ui_g_dirty_figure[0])
#define ui_g_Ungroup_Shootline2_dirty (ui_g_dirty_figure[1])
#define ui_g_Ungroup_Shootline3_dirty (ui_g_dirty_figure[2])
#define ui_g_Ungroup_Shootline4_dirty (ui_g_dirty_figure[3])
#define ui_g_Ungroup_SuperPower_flag_dirty (ui_g_dirty_figure[4])

#define ui_g_Ungroup_Chassis_State_dirty (ui_g_dirty_string[0])
#endif

void ui_init_g(void);
void ui_update_g(void);

#endif // UI_g_H
