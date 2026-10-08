/**
 * @file referee_task.c
 * @author {白秉鑫}-{bbx20010518@outlook.com}
 * @brief 裁判系统数据获取任务
 * @version 0.1
 * @date 2023-04-25
 *
 * @copyright Copyright (c) 2023
 *
 */
#include "referee_task.h"
#include "main.h"
#include "cmsis_os.h"

#include "user_usart.h"
#include "detect_task.h"

#include "fifo.h"
#include "referee.h"

/**
 * @brief          single byte upacked
 * @param[in]      void
 * @retval         none
 */
/**
 * @brief          单字节解包
 * @param[in]      void
 * @retval         none
 */
static void referee_unpack_fifo_data(void);

extern UART_HandleTypeDef huart6;

uint8_t usart6_buf[2][USART_RX_BUF_LENGHT];

fifo_s_t referee_fifo;
uint8_t referee_fifo_buf[REFEREE_FIFO_BUF_LENGTH];


/**
 * @brief          裁判系统
 * @param[in]      pvParameters: NULL
 * @retval         none
 */
void referee_usart_task(void const *argument)
{
  /* Prepare all receive state before admitting DMA/IDLE interrupts. */
  HAL_NVIC_DisableIRQ(USART6_IRQn);
  HAL_NVIC_DisableIRQ(DMA2_Stream1_IRQn);
  init_referee_struct_data();
  fifo_s_init(&referee_fifo, referee_fifo_buf, REFEREE_FIFO_BUF_LENGTH);
  usart6_init(usart6_buf[0], usart6_buf[1], USART_RX_BUF_LENGHT);
  __HAL_UART_CLEAR_PEFLAG(&huart6);
  HAL_NVIC_EnableIRQ(DMA2_Stream1_IRQn);
  HAL_NVIC_EnableIRQ(USART6_IRQn);

  while (1)
  {
    referee_unpack_fifo_data();
    osDelay(10);
  }
}

/**
 * @brief          single byte upacked
 * @param[in]      void
 * @retval         none
 */
/**
 * @brief          单字节解包
 * @param[in]      void
 * @retval         none
 */
void referee_unpack_fifo_data(void)
{
  /* DMA 中断只搬运字节；帧长/CRC 检查及遥测更新全部在本任务执行。
   * 解码器保留半帧状态，因此两个 DMA 缓冲区和不同任务周期可拼成一帧。 */
  while (fifo_s_used(&referee_fifo))
  {
    uint8_t byte = fifo_s_get(&referee_fifo);
    referee_receive_bytes(&byte, 1);
  }
}

void USART6_IRQHandler(void)
{
  static volatile uint8_t res;
  if (USART6->SR & UART_FLAG_IDLE)
  {
    __HAL_UART_CLEAR_PEFLAG(&huart6);

    static uint16_t this_time_rx_len = 0;

    if ((huart6.hdmarx->Instance->CR & DMA_SxCR_CT) == RESET)
    {
      __HAL_DMA_DISABLE(huart6.hdmarx);
      this_time_rx_len = USART_RX_BUF_LENGHT - __HAL_DMA_GET_COUNTER(huart6.hdmarx);
      __HAL_DMA_SET_COUNTER(huart6.hdmarx, USART_RX_BUF_LENGHT);
      huart6.hdmarx->Instance->CR |= DMA_SxCR_CT;
      __HAL_DMA_ENABLE(huart6.hdmarx);
      fifo_s_puts(&referee_fifo, (char *)usart6_buf[0], this_time_rx_len);
      detect_hook(REFEREE_TOE);
    }
    else
    {
      __HAL_DMA_DISABLE(huart6.hdmarx);
      this_time_rx_len = USART_RX_BUF_LENGHT - __HAL_DMA_GET_COUNTER(huart6.hdmarx);
      __HAL_DMA_SET_COUNTER(huart6.hdmarx, USART_RX_BUF_LENGHT);
      huart6.hdmarx->Instance->CR &= ~(DMA_SxCR_CT);
      __HAL_DMA_ENABLE(huart6.hdmarx);
      fifo_s_puts(&referee_fifo, (char *)usart6_buf[1], this_time_rx_len);
      detect_hook(REFEREE_TOE);
    }
  }
}
