//
// Created by RM UI Designer
// Dynamic Edition
//

#ifndef UI_g_H
#define UI_g_H

#include "ui_interface.h"

extern ui_interface_figure_t ui_g_now_figures[6];
extern uint8_t ui_g_dirty_figure[6];
extern ui_interface_string_t ui_g_now_strings[5];
extern uint8_t ui_g_dirty_string[5];

extern uint8_t ui_g_max_send_count[11];

#define ui_g_Ungroup_aim ((ui_interface_line_t*)&(ui_g_now_figures[0]))
#define ui_g_Ungroup_Rect_shoot1 ((ui_interface_rect_t*)&(ui_g_now_figures[1]))
#define ui_g_Ungroup_Rect_power ((ui_interface_rect_t*)&(ui_g_now_figures[2]))
#define ui_g_Ungroup_shoot_hot ((ui_interface_line_t*)&(ui_g_now_figures[3]))
#define ui_g_Ungroup_power ((ui_interface_line_t*)&(ui_g_now_figures[4]))
#define ui_g_Ungroup_auto_shoot ((ui_interface_number_t*)&(ui_g_now_figures[5]))

#define ui_g_Ungroup_text_shoot1 (&(ui_g_now_strings[0]))
#define ui_g_Ungroup_text_shoot2 (&(ui_g_now_strings[1]))
#define ui_g_Ungroup_text_power (&(ui_g_now_strings[2]))
#define ui_g_Ungroup_text_power_value (&(ui_g_now_strings[3]))
#define ui_g_Ungroup_text_heat_value (&(ui_g_now_strings[4]))

#define ui_g_Ungroup_aim_max_send_count (ui_g_max_send_count[0])
#define ui_g_Ungroup_Rect_shoot1_max_send_count (ui_g_max_send_count[1])
#define ui_g_Ungroup_Rect_power_max_send_count (ui_g_max_send_count[2])
#define ui_g_Ungroup_shoot_hot_max_send_count (ui_g_max_send_count[3])
#define ui_g_Ungroup_power_max_send_count (ui_g_max_send_count[4])
#define ui_g_Ungroup_auto_shoot_max_send_count (ui_g_max_send_count[5])

#define ui_g_Ungroup_text_shoot1_max_send_count (ui_g_max_send_count[6])
#define ui_g_Ungroup_text_shoot2_max_send_count (ui_g_max_send_count[7])
#define ui_g_Ungroup_text_power_max_send_count (ui_g_max_send_count[8])
#define ui_g_Ungroup_text_power_value_max_send_count (ui_g_max_send_count[9])
#define ui_g_Ungroup_text_heat_value_max_send_count (ui_g_max_send_count[10])

#ifdef MANUAL_DIRTY
#define ui_g_Ungroup_aim_dirty (ui_g_dirty_figure[0])
#define ui_g_Ungroup_Rect_shoot1_dirty (ui_g_dirty_figure[1])
#define ui_g_Ungroup_Rect_power_dirty (ui_g_dirty_figure[2])
#define ui_g_Ungroup_shoot_hot_dirty (ui_g_dirty_figure[3])
#define ui_g_Ungroup_power_dirty (ui_g_dirty_figure[4])
#define ui_g_Ungroup_auto_shoot_dirty (ui_g_dirty_figure[5])

#define ui_g_Ungroup_text_shoot1_dirty (ui_g_dirty_string[0])
#define ui_g_Ungroup_text_shoot2_dirty (ui_g_dirty_string[1])
#define ui_g_Ungroup_text_power_dirty (ui_g_dirty_string[2])
#define ui_g_Ungroup_text_power_value_dirty (ui_g_dirty_string[3])
#define ui_g_Ungroup_text_heat_value_dirty (ui_g_dirty_string[4])
#endif

int ui_init_g(void);
int ui_update_g(void);
/* 允许任务在首次发送前填入实时值，避免重绘时短暂显示默认数据。 */
void ui_prepare_g(void);
int ui_create_g(void);

#endif // UI_g_H
