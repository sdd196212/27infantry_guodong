#include <setjmp.h>
#include "user_c.h"
extern shoot_control_t shoot_control;
extern error_t error_list[];
void MX_FREERTOS_Init(void);
CAN_HandleTypeDef hcan1={1},hcan2={2};
int shoot_flag=2;
static RC_ctrl_t rc;
static unsigned failures,tx_count;
static int16_t output[4];
static TestTask detection;
static uint32_t tick;
static unsigned delays;
static int inject_rc;
static jmp_buf task_end;
int button_pin=1;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n",__LINE__,#c); failures++; } } while(0)
const RC_ctrl_t *get_remote_control_point(void) { return &rc; }
int HAL_GPIO_ReadPin(int port,int pin) { (void)port;(void)pin;return button_pin; }
void laser_on(void) {}
void laser_off(void) {}
bool_t gimbal_cmd_to_shoot_stop(void) { return 0; }
void get_shoot_heat0_limit_and_heat0(uint16_t *limit,uint16_t *heat) { *limit=200;*heat=0; }
fp32 loop_fp32_constrain(fp32 value,fp32 min,fp32 max) { while(value>max)value-=max-min;while(value<min)value+=max-min;return value; }
void usb_task(void const *p) {(void)p;}
void led_RGB_flow_task(void const *p) {(void)p;}
void INS_task(void const *p) {(void)p;}
void chassis_task(void const *p) {(void)p;}
void gimbal_task(void const *p) {(void)p;}
void MX_USB_DEVICE_Init(void) {}
osThreadId osThreadCreate(const osThreadDef_t *def,void *arg) {
  (void)arg;
  if(def->function==detect_task)detection=def->function;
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
  *mailbox=0;tx_count++;return 0;
}
int HAL_CAN_GetRxMessage(CAN_HandleTypeDef *can,uint32_t fifo,CAN_RxHeaderTypeDef *header,uint8_t *data) {
  (void)can;(void)fifo;memset(header,0,sizeof(*header));memset(data,0,8);return 0;
}
static void reset_shoot(void) {
  memset(&shoot_control,0,sizeof(shoot_control));memset(&rc,0,sizeof(rc));
  memset(error_list,0,sizeof(error_t)*(ERROR_LIST_LENGHT+1));
  rc.rc.s[0]=RC_SW_MID;rc.rc.s[1]=RC_SW_MID;
  shoot_flag=2;tx_count=0;memset(output,0,sizeof(output));shoot_init();
}
static void expect_stopped(void) {
  CHECK(shoot_control.shoot_mode==SHOOT_STOP);
  CHECK(tx_count==1);
  CHECK(output[0]==0 && output[1]==0 && output[2]==0 && output[3]==0);
  CHECK(shoot_control.motor_fric[0].speed_set==0 && shoot_control.motor_fric[1].speed_set==0);
}
static void test_stop(void) {
  reset_shoot();shoot_control_loop();
  printf("STOP output: %d,%d,%d; targets: %.2f,%.2f\n",output[0],output[1],output[2],shoot_control.motor_fric[0].speed_set,shoot_control.motor_fric[1].speed_set);
  expect_stopped();
  shoot_control.fric_motor_pid[0].Iout=1500;shoot_control.fric_motor_pid[1].Iout=-1500;
  shoot_control.trigger_motor_pid.Iout=1000;tx_count=0;shoot_control_loop();expect_stopped();
  CHECK(shoot_control.fric_motor_pid[0].Iout==0 && shoot_control.fric_motor_pid[1].Iout==0);
  CHECK(shoot_control.trigger_motor_pid.Iout==0);
}
static void test_offline_and_manual_start(void) {
  unsigned i;
  reset_shoot();rc.key.v=SHOOT_ON_KEYBOARD;shoot_control_loop();
  CHECK(shoot_control.shoot_mode!=SHOOT_STOP);CHECK(output[0]>0 && output[1]<0);
  rc.key.v=SHOOT_OFF_KEYBOARD;tx_count=0;shoot_control_loop();expect_stopped();
  rc.key.v=0;error_list[DBUS_TOE].error_exist=1;tx_count=0;
  shoot_control_loop();expect_stopped();
  for(i=FRICTION_LEFT_MOTOR_TOE;i<=TRIGGER_MOTOR_TOE;i++)error_list[i].error_exist=1;
  tx_count=0;shoot_control_loop();expect_stopped();
}
static void test_detection_startup(void) {
  reset_shoot();memset(&rc,0,sizeof(rc));
  MX_FREERTOS_Init();CHECK(detection!=NULL);
  tick=0;delays=0;inject_rc=0;
  if(detection && setjmp(task_end)==0)detection(NULL);
  printf("Remote absent: DBUS error=%u, detector registered=%u\n",toe_is_error(DBUS_TOE),detection!=NULL);
  CHECK(toe_is_error(DBUS_TOE));
  tx_count=0;shoot_control_loop();
  /* With all devices absent, no frame or an explicit zero frame is safe. */
  CHECK(output[0]==0 && output[1]==0 && output[2]==0);
  if(detection) {
    delays=0;inject_rc=1;
    if(setjmp(task_end)==0)detection(NULL);
    CHECK(!toe_is_error(DBUS_TOE));
    delays=0;inject_rc=2;
    if(setjmp(task_end)==0)detection(NULL);
    {
      unsigned i;
      for(i=0;i<ERROR_LIST_LENGHT;i++)CHECK(!toe_is_error((uint8_t)i));
    }
  }
}
static void test_basic_trigger_and_direction(void) {
  unsigned i;
  reset_shoot();
  rc.key.v=SHOOT_ON_KEYBOARD;
  shoot_control_loop();
  CHECK(output[0] > 0); /* right friction, ID 0x205 */
  CHECK(output[1] < 0); /* left friction, ID 0x206 */

  rc.key.v=0;
  rc.mouse.press_l=1;
  shoot_control_loop();
  CHECK(output[2] < 0); /* trigger ID 0x207 keeps negative direction */

  reset_shoot();
  rc.key.v=SHOOT_ON_KEYBOARD;
  shoot_control_loop();
  button_pin=0;
  rc.key.v=0;
  rc.mouse.press_l=1;
  shoot_control_loop();
  CHECK(output[2] == 0); /* pressed micro-switch gates trigger */
  button_pin=1;

  reset_shoot();
  rc.key.v=SHOOT_ON_KEYBOARD;
  shoot_control_loop();
  rc.key.v=0;
  rc.mouse.press_l=1;
  for (i=0; i<720; i++) shoot_control_loop();
  CHECK(output[2] > 0); /* blocked trigger reverses after BLOCK_TIME */
  for (i=0; i<REVERSE_TIME + 2; i++) shoot_control_loop();
  CHECK(output[2] < 0); /* reverse phase ends and normal direction resumes */
}
int main(void) {
  test_basic_trigger_and_direction();
  test_stop();test_offline_and_manual_start();test_detection_startup();
  printf("Shoot safety tests: %u failure(s)\n",failures);return failures?1:0;
}
