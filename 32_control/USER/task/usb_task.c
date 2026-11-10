/**
 * @file usb_task.c
 * @author {白秉鑫}-{bbx20010518@outlook.com}
 * @brief usb任务
 * @version 0.1
 * @date 2023-02-23
 *
 * @copyright Copyright (c) 2023
 *
 */
#include "usb_task.h"
#include "referee.h"
#include "user_c.h"


#include "user_usart.h"
#include "usart.h"

#include "cmsis_os.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"
#include "user_crc32.h"
#include "detect_task.h"
#include "fifo.h"


#define USART_RX_BUF_LENGHT 512
#define USART1_FIFO_BUF_LENGTH 1024

uint8_t usart1_buf[2][USART_RX_BUF_LENGHT];
fifo_s_t usart1_fifo;
uint8_t usart1_fifo_buf[USART1_FIFO_BUF_LENGTH];


extern gimbal_control_t gimbal_control;
extern ext_game_robot_state_t robot_state;

SendAoto USB_RxAutoNode;
SendPacket USB_RxDataNode;
OutputAUTOData_s OutputAUTOData;
SendShoot USB_RxShootNode;

float linear_x_auto;
float linear_y_auto;
float linear_z_auto;

uint8_t position_x_auto;
uint8_t position_y_auto;
uint8_t mode_auto;

static LastSendTime_t LAST_SEND_TIME;

/**
 * @brief USB-task;usb数据传输 串口
 *
 * @param argument
 */
void usb_task(void const *argument)
{
    (void)argument;
    usb_jetson_init();
    Usart1Init();
    MX_USB_DEVICE_Init();
    while (1) {
        osDelay(5);
        DataUnpack();
        usb_rxdata_printf();
        cmd();
        auto_to_usart1();
    }
}

//串口初始化
void Usart1Init(void)
{
    fifo_s_init(&usart1_fifo, usart1_fifo_buf, USART1_FIFO_BUF_LENGTH);
    usart1_init(usart1_buf[0], usart1_buf[1], USART_RX_BUF_LENGHT);
}

void USART1_IRQHandler(void)
{
    static volatile uint8_t res;
    if (USART1->SR & UART_FLAG_IDLE) {
        __HAL_UART_CLEAR_PEFLAG(&huart1);

        static uint16_t this_time_rx_len = 0;

        if ((huart1.hdmarx->Instance->CR & DMA_SxCR_CT) == RESET) {
            __HAL_DMA_DISABLE(huart1.hdmarx);
            this_time_rx_len = USART_RX_BUF_LENGHT - __HAL_DMA_GET_COUNTER(huart1.hdmarx);
            __HAL_DMA_SET_COUNTER(huart1.hdmarx, USART_RX_BUF_LENGHT);
            huart1.hdmarx->Instance->CR |= DMA_SxCR_CT;
            __HAL_DMA_ENABLE(huart1.hdmarx);
            fifo_s_puts(&usart1_fifo, (char *)usart1_buf[0], this_time_rx_len);
        } else {
            __HAL_DMA_DISABLE(huart1.hdmarx);
            this_time_rx_len = USART_RX_BUF_LENGHT - __HAL_DMA_GET_COUNTER(huart1.hdmarx);
            __HAL_DMA_SET_COUNTER(huart1.hdmarx, USART_RX_BUF_LENGHT);
            huart1.hdmarx->Instance->CR &= ~(DMA_SxCR_CT);
            __HAL_DMA_ENABLE(huart1.hdmarx);
            fifo_s_puts(&usart1_fifo, (char *)usart1_buf[1], this_time_rx_len);
        }
    }
}

void DataUnpack(void)
{
    uint16_t crc_data = 0;
    uint16_t get_crcdata = 0;

    uint8_t buffer[20] = {0};  // 用于暂存完整的接收数据
    uint8_t data_len = 0;      // 数据段长度
    uint8_t total_len = 0;     // 总长度（包括帧头、数据段、固定字节和 CRC16）

    while (fifo_s_used(&usart1_fifo))
    {
        uint8_t byte = fifo_s_get(&usart1_fifo);

        // 检测帧头起始字节
        if (byte == FRAME_HEADER_SOF || byte == 0xA6)
        {
			if(byte == FRAME_HEADER_SOF)
			{
            // 读取完整的帧头
            fifo_s_gets(&usart1_fifo, (char *)(buffer + 1), FRAME_HEADER_LEN - 1);
            buffer[0] = byte;  // 存储帧头起始字节
            // 获取数据长度
            data_len = buffer[1];
            total_len = data_len + FRAME_HEADER_LEN + 2;  // 帧头 + 数据 + CRC16
            }
	      	else 
			{
			fifo_s_gets(&usart1_fifo, (char *)(buffer + 1), 2 - 1);
            buffer[0] = byte;  // 存储帧头起始字节
			data_len = buffer[1];
            total_len = data_len + 2;  // 帧头 + 数据
			}
			
			
			
            // 检查 FIFO 中是否有足够的数据
			if(buffer[0] == 0xA5)
			{
            if (fifo_s_used(&usart1_fifo) >= total_len - FRAME_HEADER_LEN)
            {
                // 读取完整的数据帧
                fifo_s_gets(&usart1_fifo, (char *)(buffer + FRAME_HEADER_LEN), total_len - FRAME_HEADER_LEN);

                // 验证 CRC16 校验码
//                crc_data = PY_CRC_16_T8_USB_i(buffer, total_len - 2);
//                get_crcdata = (buffer[total_len - 2] << 8) | buffer[total_len - 1];

//                if (crc_data == get_crcdata)  // 如果 CRC 校验通过
//                {
				
                    // 解析数据
                    USB_RxAutoNode.header = buffer[0];
                    USB_RxAutoNode.len = buffer[1];

                    USB_RxAutoNode.u32_x = (buffer[5] << 24) | (buffer[4] << 16) | (buffer[3] << 8) | buffer[2];
                    USB_RxAutoNode.u32_y = (buffer[9] << 24) | (buffer[8] << 16) | (buffer[7] << 8) | buffer[6];
                    USB_RxAutoNode.u32_z = (buffer[13] << 24) | (buffer[12] << 16) | (buffer[11] << 8) | buffer[10];

                    USB_RxAutoNode.fixed_byte_1 = buffer[14];
                    USB_RxAutoNode.fixed_byte_2 = buffer[15];
                    USB_RxAutoNode.CRCcode1 = (buffer[16] << 8) | buffer[17];
							
                
            }
		}
		else
		{
			if (fifo_s_used(&usart1_fifo) >= total_len - 2)
            {
                // 读取完整的数据帧
                fifo_s_gets(&usart1_fifo, (char *)(buffer + 2), total_len - 2);
					
				USB_RxShootNode.header = buffer[0];
                USB_RxShootNode.len = buffer[1];	
				USB_RxShootNode.tail = buffer[2];
			}
		}
			
        }
    }
}




void cmd()
{
	  if ((HAL_GetTick() - LAST_SEND_TIME.Imu) >= USB_JETSON_TX_PERIOD_MS) {
		   LAST_SEND_TIME.Imu = HAL_GetTick();                                  
		   usb_send_auto();                                                  
		}         
			   linear_x_auto =USB_RxAutoNode.x;
               linear_y_auto =USB_RxAutoNode.y;
               linear_z_auto =USB_RxAutoNode.z;
}
void auto_to_usart1(void)
{        
	      static uint8_t last_game_progress = 0;  // 上次的进度状态

        static uint8_t last_robot_hp_state = 0; // 上次的机器人生命值状态
	  		static uint8_t last_robot_hp_i = 0; 
        static uint8_t usart_tx_buf[2];
		 	 static uint8_t usart_tx_hp[2];
         
	       
	
		   	uint8_t current_game_progress_state = 4;
	
	
	    	
			
				
        uint8_t current_robot_hp_state = 0;
			
		        if(	robot_state.current_HP < 180 && robot_state.current_HP > 100)
				{
                 current_robot_hp_state = 3;
					last_robot_hp_i = 1;
				}
				else   if(robot_state.current_HP  < 100 && robot_state.current_HP  > 50)
				{
						current_robot_hp_state = 6;
			    		last_robot_hp_i = 1;
				}
				else   if(robot_state.current_HP  == 0 )
				{
						current_robot_hp_state = 7;
			    		last_robot_hp_i = 1;
				}
				
				else   if(last_robot_hp_i == 1 &&	robot_state.current_HP == 400 )
				{
						current_robot_hp_state = 4;
			    		last_robot_hp_i = 0;
				}
				
			if (current_game_progress_state != last_game_progress   )
            {
            // 更新状态
             last_game_progress = current_game_progress_state;
				
        // 设置数据包内容
		   	usart_tx_buf[0] = 0xA5;
            usart_tx_buf[1] = current_game_progress_state;

        // 发送数据
            usart1_tx_dma_enable(usart_tx_buf, 2);
				
           }
			
			
			if (current_robot_hp_state != last_robot_hp_state)
      {
        // 更新状态
        last_robot_hp_state = current_robot_hp_state;

        // 设置数据包内容
		   	usart_tx_hp[0] = 0xA5;
        usart_tx_hp[1] = current_robot_hp_state;

        // 发送数据
        usart1_tx_dma_enable(usart_tx_hp, 2);
    }
		
}

// /**
// * @brief      发送数据到NUC
// * @param      t 数据发送周期
// * @retval     None
// */

/* Bench feedback only: controller-native attitude; no coordinate alignment
 * is implied. Speed is unavailable (0), not a fabricated measured value. */
void usb_send_auto(void)
{
    uint8_t tx[USB_JETSON_TX_SIZE];
    uint8_t result, flags;
    uint32_t saved_mask = __get_PRIMASK();
    __disable_irq();
    OutputAUTOData.gimbal_yaw = gimbal_control.gimbal_yaw_motor.absolute_angle;
    OutputAUTOData.gimbal_pitch = gimbal_control.gimbal_pitch_motor.absolute_angle;
    __set_PRIMASK(saved_mask);
    OutputAUTOData.header = 0x5aU;
    if (robot_state.robot_id == 3U) OutputAUTOData.detect_color = 1U;
    else if (robot_state.robot_id == 103U) OutputAUTOData.detect_color = 0U;
    OutputAUTOData.reset_tracker = 0U;
    OutputAUTOData.reserved = 0U;
    OutputAUTOData.bullet_speed = 0.0f;
    flags = (uint8_t)OutputAUTOData.detect_color;
    usb_jetson_encode_feedback(tx, flags, OutputAUTOData.bullet_speed,
                              OutputAUTOData.gimbal_yaw, OutputAUTOData.gimbal_pitch);
    OutputAUTOData.checksum = (uint16_t)(((uint16_t)tx[14] << 8) | tx[15]);
    result = CDC_Transmit_FS(tx, sizeof(tx));
    if (result == USBD_OK) ++usb_jetson_debug.tx_frames;
    else if (result == USBD_BUSY) ++usb_jetson_debug.tx_busy;
    else ++usb_jetson_debug.tx_unavailable;
}

/* Keep the public API, but never interleave text with the Jetson binary stream. */
void usb_printf(const char *fmt, ...)
{
    (void)fmt;
    ++usb_jetson_debug.text_suppressed;
}

/* Historical function name retained. Received values are observation only;
 * USB_RxDataNode stays untouched and cannot feed the old control path. */
void usb_rxdata_printf(void)
{
    uint8_t bytes[APP_RX_DATA_SIZE];
    static uint32_t previous_epoch;
    uint32_t epoch, batch;
    uint16_t length;
    /* Bounded work per task iteration, even if the host continuously transmits. */
    for (batch = 0; batch < CDC_RX_QUEUE_SIZE / APP_RX_DATA_SIZE; ++batch) {
        length = CDC_Read_FS(bytes, sizeof(bytes), &epoch);
        if (epoch != previous_epoch) {
            usb_jetson_reset_stream();
            previous_epoch = epoch;
        }
        if (length == 0U) break;
        usb_jetson_receive(bytes, length, HAL_GetTick());
    }
    usb_jetson_poll(HAL_GetTick());
}

//CRC16-USB校验方式
uint16_t PY_CRC_16_T8_USB_i(uint8_t *di, uint32_t len)
{
	uint16_t crc_poly = 0xA001; //Bit sequence inversion of 0x8005
	uint16_t data_t = 0xFFFF; //CRC register

    for(uint32_t i = 0; i < len; i++)
    {
    	data_t ^= di[i]; //8-bit data

        for (uint8_t j = 0; j < 8; j++)
        {
            if (data_t & 0x0001)   
            	data_t = (data_t >> 1) ^ crc_poly;
            else
            	data_t >>= 1;
        }
    }
    return data_t ^ 0xFFFF;
}


