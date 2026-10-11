//
// Created by RM UI Designer
// Dynamic Edition
//

#include "string.h"
#include "ui_interface.h"
#include "ui_g.h"

#define TOTAL_FIGURE 6
#define TOTAL_STRING 5

ui_interface_figure_t ui_g_now_figures[TOTAL_FIGURE];
uint8_t ui_g_dirty_figure[TOTAL_FIGURE];
ui_interface_string_t ui_g_now_strings[TOTAL_STRING];
uint8_t ui_g_dirty_string[TOTAL_STRING];

uint8_t ui_g_max_send_count[TOTAL_FIGURE + TOTAL_STRING] = {
    1,
    1,
    1,
    1,
    1,
    1,
    1,
    1,
    1,
    1,
    1,
};

#ifndef MANUAL_DIRTY
ui_interface_figure_t ui_g_last_figures[TOTAL_FIGURE];
ui_interface_string_t ui_g_last_strings[TOTAL_STRING];
#endif

#define SCAN_AND_SEND() ui_scan_and_send(ui_g_now_figures, ui_g_dirty_figure, ui_g_now_strings, ui_g_dirty_string, TOTAL_FIGURE, TOTAL_STRING)

void ui_prepare_g(void) {
    ui_g_Ungroup_aim->figure_type = 0;
    ui_g_Ungroup_aim->operate_type = 1;
    ui_g_Ungroup_aim->layer = 0;
    ui_g_Ungroup_aim->color = 1;
    ui_g_Ungroup_aim->start_x = 956;
    ui_g_Ungroup_aim->start_y = 472;
    ui_g_Ungroup_aim->width = 10;
    ui_g_Ungroup_aim->end_x = 956;
    ui_g_Ungroup_aim->end_y = 539;

    ui_g_Ungroup_Rect_shoot1->figure_type = 1;
    ui_g_Ungroup_Rect_shoot1->operate_type = 1;
    ui_g_Ungroup_Rect_shoot1->layer = 0;
    ui_g_Ungroup_Rect_shoot1->color = 3;
    ui_g_Ungroup_Rect_shoot1->start_x = 100;
    ui_g_Ungroup_Rect_shoot1->start_y = 826;
    ui_g_Ungroup_Rect_shoot1->width = 5;
    ui_g_Ungroup_Rect_shoot1->end_x = 220;
    ui_g_Ungroup_Rect_shoot1->end_y = 847;

    ui_g_Ungroup_Rect_power->figure_type = 1;
    ui_g_Ungroup_Rect_power->operate_type = 1;
    ui_g_Ungroup_Rect_power->layer = 0;
    ui_g_Ungroup_Rect_power->color = 3;
    ui_g_Ungroup_Rect_power->start_x = 100;
    ui_g_Ungroup_Rect_power->start_y = 785;
    ui_g_Ungroup_Rect_power->width = 5;
    ui_g_Ungroup_Rect_power->end_x = 220;
    ui_g_Ungroup_Rect_power->end_y = 809;

    ui_g_Ungroup_shoot_hot->figure_type = 0;
    ui_g_Ungroup_shoot_hot->operate_type = 1;
    ui_g_Ungroup_shoot_hot->layer = 0;
    ui_g_Ungroup_shoot_hot->color = 8;
    ui_g_Ungroup_shoot_hot->start_x = 100;
    ui_g_Ungroup_shoot_hot->start_y = 829;
    ui_g_Ungroup_shoot_hot->width = 20;
    ui_g_Ungroup_shoot_hot->end_x = 100;
    ui_g_Ungroup_shoot_hot->end_y = 829;

    ui_g_Ungroup_power->figure_type = 0;
    ui_g_Ungroup_power->operate_type = 1;
    ui_g_Ungroup_power->layer = 0;
    ui_g_Ungroup_power->color = 8;
    ui_g_Ungroup_power->start_x = 100;
    ui_g_Ungroup_power->start_y = 790;
    ui_g_Ungroup_power->width = 20;
    ui_g_Ungroup_power->end_x = 100;
    ui_g_Ungroup_power->end_y = 790;

    ui_g_Ungroup_auto_shoot->figure_type = 6;
    ui_g_Ungroup_auto_shoot->operate_type = 1;
    ui_g_Ungroup_auto_shoot->layer = 0;
    ui_g_Ungroup_auto_shoot->color = 3;
    ui_g_Ungroup_auto_shoot->start_x = 102;
    ui_g_Ungroup_auto_shoot->start_y = 766;
    ui_g_Ungroup_auto_shoot->width = 2;
    ui_g_Ungroup_auto_shoot->font_size = 20;
    ui_g_Ungroup_auto_shoot->number = 0;

    ui_g_Ungroup_text_shoot1->figure_type = 7;
    ui_g_Ungroup_text_shoot1->operate_type = 1;
    ui_g_Ungroup_text_shoot1->layer = 0;
    ui_g_Ungroup_text_shoot1->color = 1;
    ui_g_Ungroup_text_shoot1->start_x = 36;
    ui_g_Ungroup_text_shoot1->start_y = 851;
    ui_g_Ungroup_text_shoot1->width = 2;
    ui_g_Ungroup_text_shoot1->font_size = 20;
    ui_g_Ungroup_text_shoot1->str_length = 5;
    strcpy(ui_g_Ungroup_text_shoot1->string, "HEAT:");

    ui_g_Ungroup_text_shoot2->figure_type = 7;
    ui_g_Ungroup_text_shoot2->operate_type = 1;
    ui_g_Ungroup_text_shoot2->layer = 0;
    ui_g_Ungroup_text_shoot2->color = 1;
    ui_g_Ungroup_text_shoot2->start_x = 35;
    ui_g_Ungroup_text_shoot2->start_y = 766;
    ui_g_Ungroup_text_shoot2->width = 2;
    ui_g_Ungroup_text_shoot2->font_size = 20;
    ui_g_Ungroup_text_shoot2->str_length = 4;
    strcpy(ui_g_Ungroup_text_shoot2->string, "AIM:");

    ui_g_Ungroup_text_power->figure_type = 7;
    ui_g_Ungroup_text_power->operate_type = 1;
    ui_g_Ungroup_text_power->layer = 0;
    ui_g_Ungroup_text_power->color = 1;
    ui_g_Ungroup_text_power->start_x = 35;
    ui_g_Ungroup_text_power->start_y = 810;
    ui_g_Ungroup_text_power->width = 2;
    ui_g_Ungroup_text_power->font_size = 20;
    ui_g_Ungroup_text_power->str_length = 4;
    strcpy(ui_g_Ungroup_text_power->string, "PWR:");

    /* 追加名字 9，保留原有元素的名字与坐标，升级后不会覆盖 HEAT/AIM。 */
    ui_g_Ungroup_text_power_value->figure_type = 7;
    ui_g_Ungroup_text_power_value->operate_type = 1;
    ui_g_Ungroup_text_power_value->layer = 0;
    ui_g_Ungroup_text_power_value->color = 8;
    ui_g_Ungroup_text_power_value->start_x = 235;
    ui_g_Ungroup_text_power_value->start_y = 809;
    ui_g_Ungroup_text_power_value->width = 2;
    ui_g_Ungroup_text_power_value->font_size = 18;
    memset(ui_g_Ungroup_text_power_value->string, 0, sizeof(ui_g_Ungroup_text_power_value->string));
    ui_g_Ungroup_text_power_value->str_length = 2;
    strcpy(ui_g_Ungroup_text_power_value->string, "--");

    ui_g_Ungroup_text_heat_value->figure_type = 7;
    ui_g_Ungroup_text_heat_value->operate_type = 1;
    ui_g_Ungroup_text_heat_value->layer = 0;
    ui_g_Ungroup_text_heat_value->color = 8;
    ui_g_Ungroup_text_heat_value->start_x = 235;
    ui_g_Ungroup_text_heat_value->start_y = 851;
    ui_g_Ungroup_text_heat_value->width = 2;
    ui_g_Ungroup_text_heat_value->font_size = 18;
    memset(ui_g_Ungroup_text_heat_value->string, 0, sizeof(ui_g_Ungroup_text_heat_value->string));
    ui_g_Ungroup_text_heat_value->str_length = 2;
    strcpy(ui_g_Ungroup_text_heat_value->string, "--");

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

}

int ui_create_g(void) {
    if (!SCAN_AND_SEND()) return 0;

    for (int i = 0; i < TOTAL_FIGURE; i++) {
        ui_g_now_figures[i].operate_type = 2;
#ifndef MANUAL_DIRTY
        ui_g_last_figures[i] = ui_g_now_figures[i];
#endif
    }
    for (int i = 0; i < TOTAL_STRING; i++) {
        ui_g_now_strings[i].operate_type = 2;
#ifndef MANUAL_DIRTY
        ui_g_last_strings[i] = ui_g_now_strings[i];
#endif
    }
    return 1;
}

int ui_init_g(void) {
    ui_prepare_g();
    return ui_create_g();
}

int ui_update_g(void) {
#ifndef MANUAL_DIRTY
    for (int i = 0; i < TOTAL_FIGURE; i++) {
        if (memcmp(&ui_g_now_figures[i], &ui_g_last_figures[i], sizeof(ui_g_now_figures[i])) != 0) {
            ui_g_dirty_figure[i] = ui_g_max_send_count[i];
            ui_g_last_figures[i] = ui_g_now_figures[i];
        }
    }
    for (int i = 0; i < TOTAL_STRING; i++) {
        if (memcmp(&ui_g_now_strings[i], &ui_g_last_strings[i], sizeof(ui_g_now_strings[i])) != 0) {
            ui_g_dirty_string[i] = ui_g_max_send_count[TOTAL_FIGURE + i];
            ui_g_last_strings[i] = ui_g_now_strings[i];
        }
    }
#endif
    return SCAN_AND_SEND();
}
