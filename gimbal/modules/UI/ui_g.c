//
// Created by RM UI Designer
// Dynamic Edition
//

#include "string.h"
#include "ui_interface.h"
#include "ui_g.h"

#define TOTAL_FIGURE 5
#define TOTAL_STRING 1

ui_interface_figure_t ui_g_now_figures[TOTAL_FIGURE];
uint8_t ui_g_dirty_figure[TOTAL_FIGURE];
ui_interface_string_t ui_g_now_strings[TOTAL_STRING];
uint8_t ui_g_dirty_string[TOTAL_STRING];

#ifndef MANUAL_DIRTY
ui_interface_figure_t ui_g_last_figures[TOTAL_FIGURE];
ui_interface_string_t ui_g_last_strings[TOTAL_STRING];
#endif

#define SCAN_AND_SEND() ui_scan_and_send(ui_g_now_figures, ui_g_dirty_figure, ui_g_now_strings, ui_g_dirty_string, TOTAL_FIGURE, TOTAL_STRING)

void ui_init_g() {
    ui_g_Ungroup_Shootline1->figure_type = 0;
    ui_g_Ungroup_Shootline1->operate_type = 1;
    ui_g_Ungroup_Shootline1->layer = 0;
    ui_g_Ungroup_Shootline1->color = 0;
    ui_g_Ungroup_Shootline1->start_x = 959;
    ui_g_Ungroup_Shootline1->start_y = 200;
    ui_g_Ungroup_Shootline1->width = 2;
    ui_g_Ungroup_Shootline1->end_x = 959;
    ui_g_Ungroup_Shootline1->end_y = 650;

    ui_g_Ungroup_Shootline2->figure_type = 0;
    ui_g_Ungroup_Shootline2->operate_type = 1;
    ui_g_Ungroup_Shootline2->layer = 0;
    ui_g_Ungroup_Shootline2->color = 0;
    ui_g_Ungroup_Shootline2->start_x = 857;
    ui_g_Ungroup_Shootline2->start_y = 460;
    ui_g_Ungroup_Shootline2->width = 2;
    ui_g_Ungroup_Shootline2->end_x = 1058;
    ui_g_Ungroup_Shootline2->end_y = 460;

    ui_g_Ungroup_Shootline3->figure_type = 0;
    ui_g_Ungroup_Shootline3->operate_type = 1;
    ui_g_Ungroup_Shootline3->layer = 0;
    ui_g_Ungroup_Shootline3->color = 0;
    ui_g_Ungroup_Shootline3->start_x = 780;
    ui_g_Ungroup_Shootline3->start_y = 540;
    ui_g_Ungroup_Shootline3->width = 2;
    ui_g_Ungroup_Shootline3->end_x = 1150;
    ui_g_Ungroup_Shootline3->end_y = 540;

    ui_g_Ungroup_Shootline4->figure_type = 0;
    ui_g_Ungroup_Shootline4->operate_type = 1;
    ui_g_Ungroup_Shootline4->layer = 0;
    ui_g_Ungroup_Shootline4->color = 0;
    ui_g_Ungroup_Shootline4->start_x = 911;
    ui_g_Ungroup_Shootline4->start_y = 400;
    ui_g_Ungroup_Shootline4->width = 2;
    ui_g_Ungroup_Shootline4->end_x = 1011;
    ui_g_Ungroup_Shootline4->end_y = 400;

    ui_g_Ungroup_SuperPower_flag->figure_type = 2;
    ui_g_Ungroup_SuperPower_flag->operate_type = 1;
    ui_g_Ungroup_SuperPower_flag->layer = 0;
    ui_g_Ungroup_SuperPower_flag->color = 2;
    ui_g_Ungroup_SuperPower_flag->start_x = 967;
    ui_g_Ungroup_SuperPower_flag->start_y = 11;
    ui_g_Ungroup_SuperPower_flag->width = 15;
    ui_g_Ungroup_SuperPower_flag->r = 150;

    ui_g_Ungroup_Chassis_State->figure_type = 7;
    ui_g_Ungroup_Chassis_State->operate_type = 1;
    ui_g_Ungroup_Chassis_State->layer = 0;
    ui_g_Ungroup_Chassis_State->color = 1;
    ui_g_Ungroup_Chassis_State->start_x = 144;
    ui_g_Ungroup_Chassis_State->start_y = 881;
    ui_g_Ungroup_Chassis_State->width = 4;
    ui_g_Ungroup_Chassis_State->font_size = 40;
    ui_g_Ungroup_Chassis_State->str_length = 5;
    strcpy(ui_g_Ungroup_Chassis_State->string, "STATE");

    uint32_t idx = 0;
    for (int i = 0; i < TOTAL_FIGURE; i++) {
        ui_g_now_figures[i].figure_name[2] = idx & 0xFF;
        ui_g_now_figures[i].figure_name[1] = (idx >> 8) & 0xFF;
        ui_g_now_figures[i].figure_name[0] = (idx >> 16) & 0xFF;
        ui_g_now_figures[i].operate_type = 1;
#ifndef MANUAL_DIRTY
        ui_g_last_figures[i] = ui_g_now_figures[i];
#endif
        ui_g_dirty_figure[i] = 1;
        idx++;
    }
    for (int i = 0; i < TOTAL_STRING; i++) {
        ui_g_now_strings[i].figure_name[2] = idx & 0xFF;
        ui_g_now_strings[i].figure_name[1] = (idx >> 8) & 0xFF;
        ui_g_now_strings[i].figure_name[0] = (idx >> 16) & 0xFF;
        ui_g_now_strings[i].operate_type = 1;
#ifndef MANUAL_DIRTY
        ui_g_last_strings[i] = ui_g_now_strings[i];
#endif
        ui_g_dirty_string[i] = 1;
        idx++;
    }

    SCAN_AND_SEND();

    for (int i = 0; i < TOTAL_FIGURE; i++) {
        ui_g_now_figures[i].operate_type = 2;
    }
    for (int i = 0; i < TOTAL_STRING; i++) {
        ui_g_now_strings[i].operate_type = 2;
    }
}

void ui_update_g() {
#ifndef MANUAL_DIRTY
    for (int i = 0; i < TOTAL_FIGURE; i++) {
        if (memcmp(&ui_g_now_figures[i], &ui_g_last_figures[i], sizeof(ui_g_now_figures[i])) != 0) {
            ui_g_dirty_figure[i] = 1;
            ui_g_last_figures[i] = ui_g_now_figures[i];
        }
    }
    for (int i = 0; i < TOTAL_STRING; i++) {
        if (memcmp(&ui_g_now_strings[i], &ui_g_last_strings[i], sizeof(ui_g_now_strings[i])) != 0) {
            ui_g_dirty_string[i] = 1;
            ui_g_last_strings[i] = ui_g_now_strings[i];
        }
    }
#endif
    SCAN_AND_SEND();
}
