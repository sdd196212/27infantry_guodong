#ifndef REF_RX_TEST_MAIN_H
#define REF_RX_TEST_MAIN_H
#include <stdint.h>
#include <stdio.h>
#include <stdarg.h>
#include "struct_typedef.h"
typedef struct { uint32_t CR, NDTR, PAR, M0AR, M1AR, FCR; } DMA_Stream_TypeDef;
typedef struct { uint32_t SR, DR, CR1, CR3; } USART_TypeDef;
typedef struct { DMA_Stream_TypeDef *Instance; uint32_t flags; } DMA_HandleTypeDef;
typedef struct { USART_TypeDef *Instance; DMA_HandleTypeDef *hdmarx, *hdmatx; } UART_HandleTypeDef;
extern USART_TypeDef uart1_regs, uart6_regs;
#define USART1 (&uart1_regs)
#define USART6 (&uart6_regs)
#define RESET 0U
#define DMA_SxCR_EN 1U
#define DMA_SxCR_DMEIE 2U
#define DMA_SxCR_TEIE 4U
#define DMA_SxCR_TCIE 16U
#define DMA_SxCR_CT (1U<<19)
#define DMA_SxCR_DBM (1U<<18)
#define DMA_IT_TC DMA_SxCR_TCIE
#define DMA_IT_TE DMA_SxCR_TEIE
#define DMA_IT_DME DMA_SxCR_DMEIE
#define DMA_LISR_FEIF1 (1U<<6)
#define DMA_LISR_DMEIF1 (1U<<8)
#define DMA_LISR_TEIF1 (1U<<9)
#define DMA_LISR_HTIF1 (1U<<10)
#define DMA_LISR_TCIF1 (1U<<11)
#define DMA_HISR_TCIF6 (1U<<21)
#define DMA_HISR_TCIF7 (1U<<27)
#define USART_SR_PE 1U
#define USART_SR_FE 2U
#define USART_SR_NE 4U
#define USART_SR_ORE 8U
#define UART_FLAG_IDLE 16U
#define UART_IT_IDLE (1U<<4)
#define USART_CR3_EIE 1U
#define USART_CR3_DMAR (1U<<6)
#define USART_CR3_DMAT (1U<<7)
#define USART6_IRQn 71
#define DMA2_Stream1_IRQn 57
#define SET_BIT(reg,bits) ((reg)|=(bits))
#define CLEAR_BIT(reg,bits) ((reg)&=~(bits))
#define __HAL_DMA_DISABLE(d) ((d)->Instance->CR &= ~DMA_SxCR_EN)
#define __HAL_DMA_ENABLE(d) ((d)->Instance->CR |= DMA_SxCR_EN)
#define __HAL_DMA_SET_COUNTER(d,n) ((d)->Instance->NDTR=(n))
#define __HAL_DMA_GET_COUNTER(d) ((d)->Instance->NDTR)
#define __HAL_DMA_CLEAR_FLAG(d,f) ((d)->flags &= ~(f))
#define __HAL_DMA_GET_FLAG(d,f) ((d)->flags & (f))
#define __HAL_DMA_ENABLE_IT(d,f) ((d)->Instance->CR |= (f))
#define __HAL_UART_ENABLE_IT(u,f) ((u)->Instance->CR1 |= (f))
#define __HAL_UART_CLEAR_PEFLAG(u) ((u)->Instance->SR=0)
#define __disable_irq() ((void)0)
#define __enable_irq() ((void)0)
#define __get_PRIMASK() 0U
#define __set_PRIMASK(x) ((void)(x))
void HAL_NVIC_DisableIRQ(int irq);
void HAL_NVIC_EnableIRQ(int irq);
uint32_t HAL_GetTick(void);
int HAL_UART_Receive_IT(UART_HandleTypeDef *, uint8_t *, uint16_t);
int HAL_UART_Receive_DMA(UART_HandleTypeDef *, uint8_t *, uint16_t);
int HAL_UART_Transmit_DMA(UART_HandleTypeDef *, uint8_t *, uint16_t);
#endif
