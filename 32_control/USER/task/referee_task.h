#ifndef REFEREE_TASK_H
#define REFEREE_TASK_H
#include "main.h"

#define USART_RX_BUF_LENGHT 512
#define REFEREE_FIFO_BUF_LENGTH 1024

/* Keil Watch 可直接观察；计数自上电累积，不向裁判串口输出调试文本。
 * 中断计数与任务计数分别由各自上下文维护，读取用于诊断而非控制。 */
typedef struct {
    uint32_t started;
    uint32_t task_loops;
    uint32_t idle_events;
    uint32_t dma_full_events;
    uint32_t rx_bytes;
    uint32_t fifo_drop_bytes;
    uint32_t uart_error_events;
    uint32_t dma_error_events;
    uint32_t restart_count;
    uint32_t last_uart_error;
    uint32_t last_dma_error;
} referee_rx_debug_t;
extern volatile referee_rx_debug_t referee_rx_debug;

void referee_usart_task(void const *argument);
/* DMA2_Stream1 专属于裁判接收，由中断向量调用，不能再交给 HAL DMA 回调。 */
void referee_rx_dma_irq_handler(void);
void referee_rx_poll_dma(void);
void referee_rx_poll_reset(void);
/* 任务上下文轮询 DMA 写入位置，避免短帧依赖 USART IDLE 中断。 */
void referee_rx_poll_dma(void);
#endif
