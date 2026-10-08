//
// Created by bismarckkk on 2025/3/22.
// Dynamic Edition
//

#ifndef UI_INTERFACE_H
#define UI_INTERFACE_H

#include "ui_types.h"
#include "ui_port.h"

extern int ui_self_id;

// User Code Begin
#define SEND_MESSAGE(message, length) ui_port_send((const uint8_t *)(message), (uint16_t)(length))
// User Code End

#define ui_set(obj, field, value) { \
    obj->field = value; \
    obj##_dirty = obj##_max_send_count; \
}

void ui_proc_1_frame(ui_1_frame_t *msg);
void ui_proc_2_frame(ui_2_frame_t *msg);
void ui_proc_5_frame(ui_5_frame_t *msg);
void ui_proc_7_frame(ui_7_frame_t *msg);
void ui_proc_string_frame(ui_string_frame_t *msg);
void ui_proc_delete_frame(ui_delete_frame_t *msg);

void ui_delete_layer(const uint8_t delete_type, const uint8_t layer);

/* 返回1表示本轮全部成功；失败包的dirty保持，交由下一轮重试。 */
int ui_scan_and_send(const ui_interface_figure_t* ui_now_figures, uint8_t* ui_dirty_figure, const ui_interface_string_t* ui_now_strings, uint8_t* ui_dirty_string, int total_figures, int total_strings);

#endif //UI_INTERFACE_H
