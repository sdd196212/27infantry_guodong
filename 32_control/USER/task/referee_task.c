/**
 * @file referee_task.c
 * @brief 裁判 USART6 接收：DMA 双缓冲 -> FIFO -> 任务内协议解析。
 */
#include "referee_task.h"
#include "cmsis_os.h"
#include "FreeRTOS.h"
#include "task.h"
#include "user_usart.h"
#include "detect_task.h"
#include "fifo.h"
#include "referee.h"

extern UART_HandleTypeDef huart6;
uint8_t usart6_buf[2][USART_RX_BUF_LENGHT];
fifo_s_t referee_fifo;
uint8_t referee_fifo_buf[REFEREE_FIFO_BUF_LENGTH];
volatile referee_rx_debug_t referee_rx_debug;
static uint16_t referee_rx_polled_pos[2];
static uint8_t referee_rx_polled_ct;
static uint8_t referee_rx_poll_initialized;

#define REF_RX_DMA_ERRORS (DMA_LISR_TEIF1 | DMA_LISR_DMEIF1 | DMA_LISR_FEIF1)
#define REF_RX_UART_ERRORS (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)

/* 中断/任务只入队，不执行 CRC、UI 或 printf。FIFO 满时明确累计丢失字节。 */
static void referee_rx_enqueue_data(const uint8_t *source, uint16_t length)
{
    int written;
    if (length == 0) return;
    referee_rx_debug.rx_bytes += length;
    written = fifo_s_puts(&referee_fifo, (char *)source, length);
    if (written < 0) written = 0;
    referee_rx_debug.fifo_drop_bytes += length - (uint16_t)written;
    detect_hook(REFEREE_TOE);
}

static void referee_rx_enqueue_range(uint8_t target, uint16_t begin, uint16_t end)
{
    if (end > begin)
        referee_rx_enqueue_data(usart6_buf[target] + begin, (uint16_t)(end - begin));
}

void referee_rx_poll_reset(void)
{
    referee_rx_polled_pos[0] = referee_rx_polled_pos[1] = 0;
    referee_rx_polled_ct = (huart6.hdmarx->Instance->CR & DMA_SxCR_CT) ? 1U : 0U;
    referee_rx_poll_initialized = 1;
}

/* DMA 满块中断只清标志并计数，实际复制由任务轮询统一完成，避免 DMA
 * 中断与 USART IDLE 同时改 NDTR/CT 导致重复或漏收。 */
static void referee_rx_collect_full(void)
{
    DMA_HandleTypeDef *dma = huart6.hdmarx;
    if (__HAL_DMA_GET_FLAG(dma, DMA_LISR_TCIF1))
    {
        __HAL_DMA_CLEAR_FLAG(dma, DMA_LISR_TCIF1 | DMA_LISR_HTIF1);
        ++referee_rx_debug.dma_full_events;
    }
}

void referee_rx_poll_dma(void)
{
    DMA_HandleTypeDef *dma = huart6.hdmarx;
    uint8_t first_ct;
    uint8_t second_ct;
    uint16_t ndtr;
    uint16_t position;
    if (!referee_rx_debug.started) return;

    do
    {
        first_ct = (dma->Instance->CR & DMA_SxCR_CT) ? 1U : 0U;
        ndtr = __HAL_DMA_GET_COUNTER(dma);
        second_ct = (dma->Instance->CR & DMA_SxCR_CT) ? 1U : 0U;
    } while (first_ct != second_ct);

    if (!referee_rx_poll_initialized)
    {
        referee_rx_polled_pos[0] = referee_rx_polled_pos[1] = 0;
        referee_rx_polled_ct = first_ct;
        referee_rx_poll_initialized = 1;
    }
    position = (ndtr <= USART_RX_BUF_LENGHT) ?
               (uint16_t)(USART_RX_BUF_LENGHT - ndtr) : 0;
    if (first_ct != referee_rx_polled_ct)
    {
        referee_rx_enqueue_range(referee_rx_polled_ct,
                                 referee_rx_polled_pos[referee_rx_polled_ct],
                                 USART_RX_BUF_LENGHT);
        referee_rx_polled_pos[referee_rx_polled_ct] = 0;
        referee_rx_polled_ct = first_ct;
    }
    if (position > referee_rx_polled_pos[first_ct])
    {
        referee_rx_enqueue_range(first_ct, referee_rx_polled_pos[first_ct], position);
        referee_rx_polled_pos[first_ct] = position;
    }
}

/* 仅 DMA 错误或 DMA/DMAR 意外关闭时重启；FIFO 中已入队数据保留。
 * UART 错误在 IDLE 中清除，不丢弃 DMA 已经接收但任务尚未读取的数据。 */
static void referee_rx_restart(void)
{
    ++referee_rx_debug.restart_count;
    usart6_init(usart6_buf[0], usart6_buf[1], USART_RX_BUF_LENGHT);
    referee_rx_poll_reset();
}

void referee_rx_dma_irq_handler(void)
{
    uint32_t errors;
    if (!referee_rx_debug.started) return;
    errors = __HAL_DMA_GET_FLAG(huart6.hdmarx, REF_RX_DMA_ERRORS);
    if (errors != 0)
    {
        ++referee_rx_debug.dma_error_events;
        referee_rx_debug.last_dma_error = errors;
        referee_rx_restart();
        return;
    }
    referee_rx_collect_full();
}

void USART6_IRQHandler(void)
{
    uint32_t status = huart6.Instance->SR;
    if (!referee_rx_debug.started) return;
    /* 对齐已正常通信的参考工程：USART6 只启用 IDLE 接收中断。
     * 未空闲时不读取 DR，避免错误 IRQ 与 DMA 争用接收数据寄存器。 */
    if (!(status & UART_FLAG_IDLE)) return;

    ++referee_rx_debug.idle_events;
    if (status & REF_RX_UART_ERRORS)
    {
        ++referee_rx_debug.uart_error_events;
        referee_rx_debug.last_uart_error = status & REF_RX_UART_ERRORS;
    }

    /* SR 后读 DR 清 IDLE/ORE/FE/NE/PE，与参考工程一致。
     * 保留 NDTR、CT 和交付游标，由任务取数、CRC 拒绝坏帧并重新同步。
     * 清标志不能挽回噪声或溢出已经损坏/丢失的字节。 */
    __HAL_UART_CLEAR_PEFLAG(&huart6);
}

void referee_usart_task(void const *argument)
{
    (void)argument;
    HAL_NVIC_DisableIRQ(USART6_IRQn);
    HAL_NVIC_DisableIRQ(DMA2_Stream1_IRQn);
    init_referee_struct_data();
    fifo_s_init(&referee_fifo, referee_fifo_buf, REFEREE_FIFO_BUF_LENGTH);
    usart6_init(usart6_buf[0], usart6_buf[1], USART_RX_BUF_LENGHT);
    referee_rx_poll_reset();
    referee_rx_debug.started = 1;
    HAL_NVIC_EnableIRQ(DMA2_Stream1_IRQn);
    HAL_NVIC_EnableIRQ(USART6_IRQn);

    while (1)
    {
        ++referee_rx_debug.task_loops;
        /* DMA/DMAR 意外关闭才重启；临界区避免与 DMA 错误中断重复恢复。
         * 不再重新开启 UART EIE，错误在 IDLE 中统一记录和清除。 */
        taskENTER_CRITICAL();
        if (!(huart6.hdmarx->Instance->CR & DMA_SxCR_EN) ||
            !(huart6.Instance->CR3 & USART_CR3_DMAR))
            referee_rx_restart();
        taskEXIT_CRITICAL();
        referee_rx_poll_dma();
        while (fifo_s_used(&referee_fifo))
        {
            uint8_t byte = fifo_s_get(&referee_fifo);
            referee_receive_bytes(&byte, 1);
        }
        osDelay(10);
    }
}
