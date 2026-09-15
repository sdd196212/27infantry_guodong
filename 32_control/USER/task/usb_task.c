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
#include "user_c.h"


#include "user_usart.h"
#include "usart.h"

#include "cmsis_os.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"
#include "user_crc32.h"
#include "detect_task.h"
#include "fifo.h"


// #include "voltage_task.h"

//用于存储最后一帧的接收内容
uint8_t usb_rxbuffer[USB_RXLENGTH];

#define SET_OUTPUT_AUTO_HEDER 0x5A




#define USART_RX_BUF_LENGHT 512
#define USART1_FIFO_BUF_LENGTH 1024

uint8_t usart1_buf[2][USART_RX_BUF_LENGHT];
fifo_s_t usart1_fifo;
uint8_t usart1_fifo_buf[USART1_FIFO_BUF_LENGTH];


static uint8_t usb_buf[256];
static const char status[2][7] = {"OK", "ERROR!"};
const error_t *error_list_usb_local;

extern shoot_control_t shoot_control; // 射击数据
extern gimbal_control_t gimbal_control;

extern uint8_t UserRxBufferFS[APP_RX_DATA_SIZE];
extern uint8_t UserTxBufferFS[APP_TX_DATA_SIZE];

extern USBD_HandleTypeDef hUsbDeviceFS;
extern ext_game_robot_state_t robot_state;



extern shoot_control_t shoot_control; // 射击数据
VcpRx_t USB_Temp={
	.rxlen = 0,
	.flag = 0
};




SendAoto USB_RxAutoNode;
SendPacket USB_RxDataNode;
OutputAUTOData_s OutputAUTOData;
SendShoot USB_RxShootNode;

static const fp32 *gimbal_INT_gyro_angle_point;
static const fp32 *gimbal_INT_accel_angle_point;
static const fp32 *gimbal_INT_angle_angle_point;
static fp32 gimbal_mag[3];
const fp32 *gimbal_INT_angle_point;



float linear_x_auto;
float linear_y_auto;
float linear_z_auto;

uint8_t position_x_auto;
uint8_t position_y_auto;
uint8_t mode_auto;

pid_type_def Input_radians;
pid_type_def PITCH_PID;
fp32 INT_Yaw_angle,INT_TargetYaw,INT_Pitch_angle,INT_TargetPitch;
fp32 pid[3]={0.1f,0.0f,0.0f};
uint8_t data[6]={0x01,0x02,0x03,0x04,0xd4,0x5e};


static LastSendTime_t LAST_SEND_TIME;

/**
 * @brief USB-task;usb数据传输 串口
 *
 * @param argument
 */
void usb_task(void const *argument)
{	
	Usart1Init();
  MX_USB_DEVICE_Init();
	static const fp32 Radian_PID[3]={0.05,0,0};//0.05,0,0
	static const fp32 Pitch[3]={0.10,0,0};
	PID_init(&Input_radians,PID_POSITION,Radian_PID,RADIAN_SPEED_PID_MAX_OUT,RADIAN_SPEED_PID_MAX_IOUT);
	PID_init(&PITCH_PID,PID_POSITION,Pitch,RADIAN_SPEED_PID_MAX_OUT,RADIAN_SPEED_PID_MAX_IOUT);
	Kalman_Init();
	gimbal_INT_angle_point = get_INS_angle_point();
	error_list_usb_local = get_error_list_point();

  while (1)
  {
		osDelay(5);
		DataUnpack();																				
		usb_rxdata_printf();
		cmd();
	    auto_to_usart1();
//		printf("hello");
//		printf("%c",SET_OUTPUT_AUTO_HEDER);
//   printf("%f,%f,%f\n",USB_RxAutoNode.x,USB_RxAutoNode.y,USB_RxAutoNode.z);
 //   printf("%f,%f,%f\n",INT_Yaw_angle,INT_TargetYaw,USB_RxDataNode.yaw);
//		printf("%f,%f,%f\n",INT_Pitch_angle,INT_TargetPitch,USB_RxDataNode.pitch); 
//		osDelay(1);
//		usb_printf("%0.2f,%0.2f,%0.2f,%0.2f\r\n",shoot_control.motor_fric[1].speed,shoot_control.motor_fric[1].speed_set,shoot_control.motor_fric[0].speed,shoot_control.motor_fric[0].speed_set);
		
		
//    osDelay(1000);
//    usb_printf(
//        "******************************\r\n\
//voltage percentage:%d%% \r\n\
//DBUS:%s\r\n\
//chassis motor1:%s\r\n\
//chassis motor2:%s\r\n\
//chassis motor3:%s\r\n\
//chassis motor4:%s\r\n\
//yaw motor:%s\r\n\
//pitch motor:%s\r\n\
//trigger motor:%s\r\n\
//gyro sensor:%s\r\n\
//accel sensor:%s\r\n\
//mag sensor:%s\r\n\
//referee usart:%s\r\n\
//******************************\r\n",
//        get_battery_percentage(),
//        status[error_list_usb_local[DBUS_TOE].error_exist],
//        status[error_list_usb_local[CHASSIS_MOTOR1_TOE].error_exist],
//        status[error_list_usb_local[CHASSIS_MOTOR2_TOE].error_exist],
//        status[error_list_usb_local[CHASSIS_MOTOR3_TOE].error_exist],
//        status[error_list_usb_local[CHASSIS_MOTOR4_TOE].error_exist],
//        status[error_list_usb_local[YAW_GIMBAL_MOTOR_TOE].error_exist],
//        status[error_list_usb_local[PITCH_GIMBAL_MOTOR_TOE].error_exist],
//        status[error_list_usb_local[TRIGGER_MOTOR_TOE].error_exist],
//        status[error_list_usb_local[BOARD_GYRO_TOE].error_exist],
//        status[error_list_usb_local[BOARD_ACCEL_TOE].error_exist],
//        status[error_list_usb_local[BOARD_MAG_TOE].error_exist],
//        status[error_list_usb_local[REFEREE_TOE].error_exist]);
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
	  if ((HAL_GetTick() - LAST_SEND_TIME.Imu) >= 100) { 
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

void usb_send_auto()
{
	    OutputAUTOData.header = SET_OUTPUT_AUTO_HEDER;
		if( robot_state.robot_id == 3)
		{
			OutputAUTOData.detect_color = 1;
		}
		else if(robot_state.robot_id == 103)
		{
			OutputAUTOData.detect_color = 0;
		}
		OutputAUTOData.reset_tracker = 0; 

        OutputAUTOData.checksum = PY_CRC_16_T8_USB_i((uint8_t *)&OutputAUTOData,sizeof(OutputAUTOData_s) - sizeof(OutputAUTOData.checksum));
        CDC_Transmit_FS((uint8_t *)&OutputAUTOData, sizeof(OutputAUTOData));
}

/**
 * @brief usb发送数据 (重定义printf)
 *
 * @param fmt
 * @param ...
 */
void usb_printf(const char *fmt, ...)
{
  static va_list ap;
  uint16_t len = 0;

  va_start(ap, fmt);

  len = vsprintf((char *)usb_buf, fmt, ap);

  va_end(ap);

  CDC_Transmit_FS(usb_buf, len);
}


/**
 * @brief usb接收数据
 *
 * @param uint8_t* Buf, uint32_t *Len
 * @param ...
 */
void usb_rxdata_printf(void)
{
	uint16_t crc_data=0;
	uint16_t get_crcdata=0;
	uint32_t len=0;
	uint32_t yaw_data=0;
	uint32_t pitch_data=0;
	uint8_t i=0;
	static int first_entry = 1;
	INT_Yaw_angle = (*gimbal_INT_angle_point+0);
	INT_Pitch_angle = (*(gimbal_INT_angle_point+1));
	
	get_shoot_heat0_limit_and_heat0(&shoot_control.heat_limit, &shoot_control.heat);
	if(USB_Temp.flag)
	{
		crc_data = PY_CRC_16_T8_USB_i(usb_rxbuffer,USB_Temp.last_rxlen-2);
		get_crcdata = usb_rxbuffer[USB_Temp.last_rxlen-2]<<8 | usb_rxbuffer[USB_Temp.last_rxlen-1];
		if(crc_data == get_crcdata)		//CRC校验成功
		{
			USB_RxDataNode.header = usb_rxbuffer[len++];
			USB_RxDataNode.reserved = (usb_rxbuffer[len]&0x80)>>7;
			USB_RxDataNode.armors_num = (usb_rxbuffer[len]&0x70)>>3;
			USB_RxDataNode.id = (usb_rxbuffer[len]&0x0e)>>1;
			USB_RxDataNode.tracking = usb_rxbuffer[len++]&0x01;
				if(USB_RxDataNode.tracking == 0)
				{
					buzzer_on(1,400);
					USB_Temp.flag = 0;
					USB_Temp.last_rxlen = 0;
					USB_RxDataNode.yaw = 0;
					USB_RxDataNode.pitch = 0;
//					if(game_state.game_progress == 4)
//					{	
						first_entry = 1;		

						//shoot_control.shoot_mode = SHOOT_STOP;//停止发弹
//					}
				}
				else
				{
					for(i=0;i<4;i++){
						yaw_data|=usb_rxbuffer[len++]<<i*8;
					}
					USB_RxDataNode.u32_yaw = yaw_data;
					for(i=0;i<4;i++){
						pitch_data|=usb_rxbuffer[len++]<<i*8;
					}
					USB_RxDataNode.u32_pitch = pitch_data;
					buzzer_off();
					//USB_RxDataNode.yaw=KalmanFilter(&kfp,USB_RxDataNode.pitch);
				
					if(USB_RxDataNode.yaw <= 0.05f && USB_RxDataNode.yaw >=-0.05f)
					{
						USB_RxDataNode.yaw=0;
					}
					
	//				if(USB_RxDataNode.pitch <= 0.05f && USB_RxDataNode.pitch >=-0.05f)
	//				{
	//					USB_RxDataNode.pitch=0;
	//				}
					/**消除初次识别的大范围摆头**/
	//				if(first_entry == 1)
	//				{
	//     				INT_TargetYaw = INT_Yaw_angle + first_yaw;
	//					first_entry = 0;
	//				}
	//				else if(first_entry == 0)
	//				{
	//					INT_TargetYaw = INT_Yaw_angle + (USB_RxDataNode.yaw);
	//				}
					
					
					INT_TargetYaw = INT_Yaw_angle + (USB_RxDataNode.yaw);
					INT_TargetPitch = (INT_Pitch_angle + (USB_RxDataNode.pitch))+0.01;
					
					
					if(INT_TargetPitch >= 0.029)
					{
						INT_TargetPitch = 0.029;
					}
	//				else if(INT_TargetPitch <= -0.18)
	//				{
	//					INT_TargetPitch = -0.18;
	//				}
					
					USB_RxDataNode.yaw_radion = PID_calc(&Input_radians,INT_Yaw_angle,INT_TargetYaw);
					USB_RxDataNode.pitch_radion = PID_calc(&PITCH_PID,INT_Pitch_angle,INT_TargetPitch);
		
					
//					if(game_state.game_progress == 4)
//      {
					//shoot_control.shoot_mode = SHOOT_READY_FRIC;//开始发弹
				    if (!toe_is_error(REFEREE_TOE) && (shoot_control.heat + SHOOT_HEAT_REMAIN_VALUE > shoot_control.heat_limit))
					{
						if (shoot_control.shoot_mode == SHOOT_BULLET || shoot_control.shoot_mode == SHOOT_CONTINUE_BULLET)
						{
							shoot_control.shoot_mode = SHOOT_READY_BULLET;
						}
					}
//				}
//				if(game_state.game_progress == 5)
//				{
//					shoot_control.shoot_mode = SHOOT_STOP;
//				}
			}
		}
		//数据校验成功或失败均在完成一次接收处理后，对数组内容清空
		USB_Temp.flag = 0;
		USB_Temp.last_rxlen = 0;
		
	}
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


Kalman kfp;


void Kalman_Init()
{
	kfp.Last_P = 0.5;			
	kfp.Now_P = 0;		
	kfp.out = 0;			
	kfp.Kg = 0;		
	kfp.Q = 2;
	kfp.R = 1;    
}

/**
 *卡尔曼滤波器
 *@param 	Kalman *kfp 卡尔曼结构体参数
 *   			float input 需要滤波的参数的测量值（即传感器的采集值）
 *@return 滤波后的参数（最优值）
 */
float KalmanFilter(Kalman *kfp,float input)
{
   //预测协方差方程：k时刻系统估算协方差 = k-1时刻的系统协方差 + 过程噪声协方差
   kfp->Now_P = kfp->Last_P + kfp->Q;
   //卡尔曼增益方程：卡尔曼增益 = k时刻系统估算协方差 / （k时刻系统估算协方差 + 观测噪声协方差）
   kfp->Kg = kfp->Now_P / (kfp->Now_P + kfp->R);
   //更新最优值方程：k时刻状态变量的最优值 = 状态变量的预测值 + 卡尔曼增益 * （测量值 - 状态变量的预测值）
   kfp->out = kfp->out + kfp->Kg * (input -kfp->out);//因为这一次的预测值就是上一次的输出值
   //更新协方差方程: 本次的系统协方差付给 kfp->LastP 威下一次运算准备。
   kfp->Last_P = (1-kfp->Kg) * kfp->Now_P;
   return kfp->out;
}




