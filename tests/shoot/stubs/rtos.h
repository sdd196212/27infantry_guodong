#ifndef TEST_RTOS_H
#define TEST_RTOS_H
#include "main.h"
typedef void (*TestTask)(void const *);
typedef struct { TestTask function; } osThreadDef_t;
typedef void *osThreadId;
typedef struct { int unused; } StaticTask_t;
typedef unsigned StackType_t;
#define configMINIMAL_STACK_SIZE 128
#define configTIMER_TASK_STACK_DEPTH 128
#define configTICK_RATE_HZ 1000
#define taskENTER_CRITICAL() ((void)0)
#define taskEXIT_CRITICAL() ((void)0)
#define osThreadDef(name,func,priority,instances,stack) const osThreadDef_t os_thread_def_##name = {func}
#define osThread(name) (&os_thread_def_##name)
osThreadId osThreadCreate(const osThreadDef_t *, void *);
uint32_t xTaskGetTickCount(void);
void vTaskDelay(uint32_t);
void osDelay(uint32_t);
#endif
