#ifndef __USB_TASK_H
#define __USB_TASK_H

#include "usb_jetson.h"
#include "user_c.h"

#if defined ( __CC_ARM   )
#pragma anon_unions
#endif





#define FRAME_HEADER_LEN 2
#define FRAME_HEADER_SOF 0xA5
#define DATA_LEN 14 



void usb_task(void const *argument);
void usb_printf(const char *fmt, ...);
void usb_rxdata_printf(void);
void usb_send_auto(void);
void cmd(void);

uint16_t PY_CRC_16_T8_USB_i(uint8_t *di, uint32_t len);




typedef struct
{
    uint32_t Imu;
} LastSendTime_t;



extern float linear_x_auto;
extern float linear_y_auto;
extern float linear_z_auto;

extern uint8_t mode_auto;
extern uint8_t position_x_auto;
extern uint8_t position_y_auto;


//定义接收NUC数据格式
typedef struct{
	uint8_t header;		//帧头
	
	uint8_t tracking : 1;		//检测是否识别成功
	uint8_t id : 3;					//装甲板ID（未识别装甲板ID为0）
  uint8_t armors_num : 3;	//装甲板类型（步兵，工程，哨兵）
  uint8_t reserved : 1;		//保留内容
							// 上面占一个字节，id表示识别到的数字，armors_num表示装甲板类型（2-balance 3-outpost 4-normal）
	union{
		uint32_t u32_yaw;
		float yaw; 				// 目标在摄像头视角内左右方向的偏角，左正右负
	};
	union{
		uint32_t u32_pitch;
		float pitch; 				// 目标与摄像头距离(误差较大)
	};
	fp32 yaw_radion;
	fp32 pitch_radion;
}SendPacket;

typedef struct{

	uint8_t header;			
	uint8_t len;
	uint8_t tail;
}SendShoot;

typedef struct{

	uint8_t header;			
	uint8_t len;
	union{
		uint32_t u32_x;
		float x; 	
	};         
	union{
		uint32_t u32_y;
		float y; 		
	};          
	union{
		uint32_t u32_z;
		float z; 	
	}; 
	
  uint8_t fixed_byte_1;      
  uint8_t fixed_byte_2;      
  uint16_t CRCcode1;
	
}SendAoto;

#pragma pack(push, 1)
typedef struct
{
    uint8_t header;
    uint8_t detect_color:1;//0-red 1-blue
	uint8_t reset_tracker:1;
	uint8_t reserved:6;
	
    float bullet_speed;
    float gimbal_yaw;
    float gimbal_pitch;
    uint16_t checksum; /* Native diagnostic value; explicit serializer sets wire order. */
}OutputAUTOData_s;
#pragma pack(pop)

extern OutputAUTOData_s OutputAUTOData;

/* Legacy control mailbox: the Jetson observation link never writes it. */
extern SendPacket USB_RxDataNode;
extern SendShoot USB_RxShootNode;
extern SendAoto USB_RxAutoNode;

extern void Usart1Init(void);

extern void DataUnpack(void);

extern void auto_to_usart1(void);

#endif /*__USB_TASK_H*/
