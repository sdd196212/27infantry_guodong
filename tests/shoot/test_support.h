/* Shared host adapters for the real shooting, PID and CAN code. */
#include <setjmp.h>
#include "user_c.h"
#include "referee.h"
#include "dm_gimbal_pitch.h"
extern shoot_control_t shoot_control;
extern error_t error_list[];
void MX_FREERTOS_Init(void);
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *can);
CAN_HandleTypeDef hcan1={1},hcan2={2};
/* CAN_receive.c 里的达妙 pitch 反馈桩：射击测试不关心该电机。 */
int dm_gimbal_pitch_feedback(const uint8_t *data, uint8_t length) {
  (void)data; (void)length;
  return 0;
}
int shoot_flag=2;
static RC_ctrl_t rc;
static unsigned failures,tx_count;
static int16_t output[4];
static TestTask detection;
static unsigned referee_registered, ui_registered;
static uint32_t tick;
uint32_t HAL_GetTick(void) { return tick; }
void referee_get_telemetry(referee_telemetry_t *out) {
  memset(out, 0, sizeof(*out));
  out->status_valid=1; out->heat_valid=1; out->heat_limit=1000;
  out->heat_17mm=0; out->cooling_per_second=10; out->now_ms=tick;
}
static unsigned delays;
static int inject_rc;
static jmp_buf task_end;
static int button_pin=1;
static uint32_t feedback_id;
static uint8_t feedback_data[8];
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n",__func__,__LINE__,#c); failures++; } } while(0)
const RC_ctrl_t *get_remote_control_point(void) { return &rc; }
int HAL_GPIO_ReadPin(int port,int pin) { (void)port;(void)pin;return button_pin; }
void usb_task(void const *p) {(void)p;}
void led_RGB_flow_task(void const *p) {(void)p;}
void INS_task(void const *p) {(void)p;}
void referee_usart_task(void const *p) {(void)p;}
void draw_UI_task(void const *p) {(void)p;}
void chassis_task(void const *p) {(void)p;}
void gimbal_task(void const *p) {(void)p;}
void MX_USB_DEVICE_Init(void) {}
osThreadId osThreadCreate(const osThreadDef_t *def,void *arg) {
  (void)arg;
  if(def->function==detect_task)detection=def->function;
  if(def->function==referee_usart_task)referee_registered++;
  if(def->function==draw_UI_task)ui_registered++;
  return (osThreadId)def;
}
uint32_t xTaskGetTickCount(void) {return tick;}
void vTaskDelay(uint32_t ms) {
  tick+=ms;
  if(inject_rc == 1) detect_hook(DBUS_TOE);
  if(inject_rc == 2) {
    unsigned i; tick--;
    for(i=0;i<ERROR_LIST_LENGHT;i++)detect_hook((uint8_t)i);
    tick++;
  }
  if(++delays>=40)longjmp(task_end,1);
}
void osDelay(uint32_t ms) {vTaskDelay(ms);}
int HAL_CAN_AddTxMessage(CAN_HandleTypeDef *can,CAN_TxHeaderTypeDef *header,uint8_t *data,uint32_t *mailbox) {
  unsigned i;
  CHECK(can==&hcan2); CHECK(header->StdId==0x1FF); CHECK(header->DLC==8);
  for(i=0;i<4;i++)output[i]=(int16_t)((data[2*i]<<8)|data[2*i+1]);
  CHECK(output[3]==0);
  *mailbox=0;tx_count++;return 0;
}
int HAL_CAN_GetRxMessage(CAN_HandleTypeDef *can,uint32_t fifo,CAN_RxHeaderTypeDef *header,uint8_t *data) {
  (void)can;(void)fifo;memset(header,0,sizeof(*header));
  header->StdId=feedback_id;memcpy(data,feedback_data,8);return 0;
}
static void motor_feedback(unsigned id,int16_t rpm) {
  feedback_id=id;memset(feedback_data,0,sizeof(feedback_data));
  feedback_data[2]=(uint16_t)rpm >> 8;feedback_data[3]=(uint8_t)rpm;
  HAL_CAN_RxFifo0MsgPendingCallback(&hcan2);
}
static void step(unsigned cycles) {
  unsigned i;
  for(i=0;i<cycles;i++) { tick++;shoot_control_loop(); }
}
static void switch_level(int level,unsigned cycles) {button_pin=level;step(cycles);}
static void reset_shoot(void) {
  memset(&rc,0,sizeof(rc));
  rc.rc.s[SHOOT_RC_DEBUG_CHANNEL]=RC_SW_MID;rc.rc.s[SHOOT_RC_MODE_CHANNEL]=RC_SW_MID;button_pin=1;
  motor_feedback(0x205,0);motor_feedback(0x206,0);motor_feedback(0x207,0);
  memset(error_list,0,sizeof(error_t)*(ERROR_LIST_LENGHT+1));
  shoot_flag=2;tx_count=0;memset(output,0,sizeof(output));shoot_init();
}
static void keyboard_mode(void) {
  reset_shoot();step(1);rc.key.v=SHOOT_ON_KEYBOARD;step(1);rc.key.v=0;step(1);
  CHECK(output[0]>0 && output[1]<0);CHECK(output[2]==0);
}
static void expect_zero(void) { CHECK(output[0]==0 && output[1]==0 && output[2]==0); }
static void expect_trigger_idle(void) {
  CHECK(shoot_control.trigger_speed_set==0.0f);CHECK(output[2]==0);
  CHECK(output[0]>0 && output[1]<0);
}
