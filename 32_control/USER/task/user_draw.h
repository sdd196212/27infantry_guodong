#ifndef USER_DRAW_H
#define USER_DRAW_H

/* 新动态UI任务入口；刷新请求可由其他任务提出，实际发送仍由UI任务完成。 */
void draw_UI_task(void const *argument);
void ui_request_redraw(void);

#endif
