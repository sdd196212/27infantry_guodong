#include <setjmp.h>
#include "user_c.h"
extern shoot_control_t shoot_control;
extern error_t error_list[];
void MX_FREERTOS_Init(void);
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *can);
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
static int button_pin=1;
static uint32_t feedback_id;
static uint8_t feedback_data[8];
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n",__func__,__LINE__,#c); failures++; } } while(0)
const RC_ctrl_t *get_remote_control_point(void) { return &rc; }
int HAL_GPIO_ReadPin(int port,int pin) { (void)port;(void)pin;return button_pin; }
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
static void test_powerless_and_restore(void) {
  reset_shoot();rc.rc.s[SHOOT_RC_MODE_CHANNEL]=RC_SW_DOWN;rc.key.v=SHOOT_ON_KEYBOARD;
  rc.rc.s[SHOOT_RC_DEBUG_CHANNEL]=RC_SW_UP;rc.mouse.press_l=1;step(1);expect_zero();
  motor_feedback(0x205,1000);motor_feedback(0x206,-1000);motor_feedback(0x207,-500);
  step(1);expect_zero(); /* Powerless must not brake even when motors move. */
  motor_feedback(0x205,0);motor_feedback(0x206,0);motor_feedback(0x207,0);
  rc.rc.s[SHOOT_RC_MODE_CHANNEL]=RC_SW_MID;step(1);expect_zero();
  step(110);expect_zero(); /* Holding stale Q/mouse after restoring must not start. */
  rc.key.v=0;rc.mouse.press_l=0;step(1);
  rc.key.v=SHOOT_ON_KEYBOARD;step(1);CHECK(output[0]>0 && output[1]<0);
}
static void test_stop_brakes_all_three(void) {
  keyboard_mode();motor_feedback(0x205,1000);motor_feedback(0x206,-1000);motor_feedback(0x207,-500);
  rc.key.v=SHOOT_OFF_KEYBOARD;step(1);
  CHECK(output[0]<0 && output[1]>0 && output[2]>0);
  CHECK(shoot_control.motor_fric[0].speed_set==0 && shoot_control.motor_fric[1].speed_set==0);
  CHECK(shoot_control.trigger_speed_set==0);
  motor_feedback(0x205,0);motor_feedback(0x206,0);motor_feedback(0x207,0);step(3);expect_zero();
}
static void test_command_priority_and_debug_toggle(void) {
  reset_shoot();step(1);rc.key.v=SHOOT_ON_KEYBOARD;step(1);rc.key.v=0;
  CHECK(shoot_control.shoot_state==SHOOT_STATE_KEY_MOUSE);
  rc.rc.s[SHOOT_RC_DEBUG_CHANNEL]=RC_SW_UP;step(1);
  CHECK(shoot_control.shoot_state==SHOOT_STATE_DEBUG);
  step(20);CHECK(output[2]<0); /* 左拨杆保持上档时不重复切换。 */
  rc.rc.s[SHOOT_RC_DEBUG_CHANNEL]=RC_SW_MID;step(1);rc.rc.s[SHOOT_RC_DEBUG_CHANNEL]=RC_SW_UP;step(1);
  CHECK(shoot_control.shoot_state==SHOOT_STATE_STOP);
  rc.key.v=SHOOT_ON_KEYBOARD;step(1);rc.key.v=0;
  CHECK(shoot_control.shoot_state==SHOOT_STATE_KEY_MOUSE);
  rc.key.v=SHOOT_OFF_KEYBOARD;step(1);rc.key.v=0;
  CHECK(shoot_control.shoot_state==SHOOT_STATE_STOP);
  /* 同周期出现多个命令时，代码中后处理的左拨杆指令覆盖前面的 Q/E。 */
  rc.rc.s[SHOOT_RC_DEBUG_CHANNEL]=RC_SW_MID;step(1);
  rc.key.v=SHOOT_ON_KEYBOARD|SHOOT_OFF_KEYBOARD;rc.rc.s[SHOOT_RC_DEBUG_CHANNEL]=RC_SW_UP;step(1);
  CHECK(shoot_control.shoot_state==SHOOT_STATE_DEBUG);
}
static void test_single_switch_cycle(void) {
  keyboard_mode();rc.mouse.press_l=1;step(1);CHECK(output[2]<0);
  rc.mouse.press_l=0;step(10);CHECK(shoot_control.trigger_speed_set<0);
  switch_level(0,3);CHECK(shoot_control.trigger_speed_set<0); /* Pressed means loaded, not inhibited. */
  switch_level(1,1);CHECK(shoot_control.trigger_speed_set<0);
  switch_level(0,1);switch_level(1,2);CHECK(shoot_control.trigger_speed_set<0);
  step(1);expect_trigger_idle();step(10);expect_trigger_idle();
  switch_level(0,3);switch_level(1,3);expect_trigger_idle(); /* Idle switch activity cannot fire. */
}
static void test_three_rounds_and_right_hold(void) {
  unsigned i;
  keyboard_mode();switch_level(0,3);rc.mouse.press_r=1;step(1);
  CHECK(output[2]<0);
  for(i=0;i<3;i++) {
    if(i) switch_level(0,3);
    switch_level(1,3);
    if(i<2) CHECK(shoot_control.trigger_speed_set<0);
    else expect_trigger_idle();
  }
  step(150);expect_trigger_idle(); /* Right hold is not continuous. */
  rc.mouse.press_r=0;step(1);rc.mouse.press_r=1;step(1);CHECK(output[2]<0);
}
static void test_left_hold_and_release(void) {
  keyboard_mode();switch_level(0,3);rc.mouse.press_l=1;step(1);switch_level(1,3);
  expect_trigger_idle();step(90);expect_trigger_idle();step(10);CHECK(output[2]<0);
  switch_level(0,3);switch_level(1,3);CHECK(shoot_control.trigger_speed_set<0);
  rc.mouse.press_l=0;step(1);CHECK(shoot_control.trigger_speed_set<0);
  switch_level(0,3);switch_level(1,3);expect_trigger_idle();step(110);expect_trigger_idle();
}
static void test_stop_cancels_pending_burst_and_held_mouse(void) {
  keyboard_mode();switch_level(0,3);rc.mouse.press_r=1;step(1);switch_level(1,3);
  rc.key.v=SHOOT_OFF_KEYBOARD;step(1);expect_zero();rc.key.v=0;step(1);
  rc.key.v=SHOOT_ON_KEYBOARD;step(1);rc.key.v=0;step(110);expect_trigger_idle();
  rc.mouse.press_r=0;step(1);rc.mouse.press_r=1;step(1);CHECK(output[2]<0);
  rc.rc.s[SHOOT_RC_MODE_CHANNEL]=RC_SW_DOWN;step(1);expect_zero();
}
static void test_reverse_does_not_count_round(void) {
  unsigned i;
  keyboard_mode();switch_level(0,3);rc.mouse.press_r=1;step(1);rc.mouse.press_r=0;
  step(BLOCK_TIME);CHECK(output[2]>0);
  switch_level(1,3); /* Release caused by reverse must not consume a bullet. */
  step(REVERSE_TIME);CHECK(shoot_control.trigger_speed_set<0);
  motor_feedback(0x207,-500); /* Prevent another stall while completing rounds. */
  for(i=0;i<3;i++) {
    switch_level(0,3);switch_level(1,3);
    if(i<2) CHECK(shoot_control.trigger_speed_set<0);
    else CHECK(shoot_control.trigger_speed_set==0);
  }
  motor_feedback(0x207,0);step(1);expect_trigger_idle();
}
static void test_switch_timeout(void) {
  keyboard_mode();rc.mouse.press_l=1;step(1);rc.mouse.press_l=0;
  step(3050);expect_zero(); /* Never-loaded switch must not run forever. */
  rc.key.v=SHOOT_ON_KEYBOARD;step(1);expect_trigger_idle();
  switch_level(0,3);rc.mouse.press_l=1;step(1);rc.mouse.press_l=0;step(3050);expect_zero();
}
static void test_remote_loss(void) {
  keyboard_mode();rc.mouse.press_l=1;step(110);error_list[DBUS_TOE].error_exist=1;
  motor_feedback(0x205,1000);motor_feedback(0x207,-500);step(1);expect_zero();
  motor_feedback(0x205,0);motor_feedback(0x207,0);
  rc.key.v=SHOOT_ON_KEYBOARD;step(2);expect_zero();
  error_list[DBUS_TOE].error_exist=0;step(110);expect_zero();
}
static void test_detection_startup(void) {
  reset_shoot();memset(&rc,0,sizeof(rc));MX_FREERTOS_Init();CHECK(detection!=NULL);
  tick=0;delays=0;inject_rc=0;
  if(detection && setjmp(task_end)==0)detection(NULL);
  CHECK(toe_is_error(DBUS_TOE));step(1);expect_zero();
  if(detection) {
    delays=0;inject_rc=1;
    if(setjmp(task_end)==0)detection(NULL);
    CHECK(!toe_is_error(DBUS_TOE));
    delays=0;inject_rc=2;
    if(setjmp(task_end)==0)detection(NULL);
    { unsigned i;for(i=0;i<ERROR_LIST_LENGHT;i++)CHECK(!toe_is_error((uint8_t)i)); }
  }
}
/* These cases catch start edges leaking through mode boundaries, stale mouse
 * levels, per-session (instead of per-round) timeouts and reverse miscounts. */
static void test_invalid_switch_and_restore_edge(void) {
  keyboard_mode();rc.rc.s[SHOOT_RC_MODE_CHANNEL]=0;step(1);expect_zero();
  CHECK(shoot_control.shoot_state==SHOOT_STATE_POWERLESS);
  rc.rc.s[SHOOT_RC_MODE_CHANNEL]=RC_SW_MID;rc.rc.s[SHOOT_RC_DEBUG_CHANNEL]=RC_SW_UP;rc.key.v=SHOOT_ON_KEYBOARD;
  step(1);CHECK(shoot_control.shoot_state==SHOOT_STATE_DEBUG);
  CHECK(output[2]<0);
  step(10);CHECK(output[2]<0);
  rc.rc.s[SHOOT_RC_DEBUG_CHANNEL]=RC_SW_MID;step(1);rc.rc.s[SHOOT_RC_DEBUG_CHANNEL]=RC_SW_UP;step(1);
  CHECK(shoot_control.shoot_state==SHOOT_STATE_STOP);
}
static void test_right_switch_baseline_and_q_persistence(void) {
  reset_shoot();step(1);
  rc.rc.s[SHOOT_RC_MODE_CHANNEL]=RC_SW_UP;step(1);
  CHECK(shoot_control.shoot_state==SHOOT_STATE_STOP);
  rc.key.v=SHOOT_ON_KEYBOARD;step(1);rc.key.v=0;step(20);
  CHECK(shoot_control.shoot_state==SHOOT_STATE_KEY_MOUSE);
  rc.rc.s[SHOOT_RC_MODE_CHANNEL]=RC_SW_MID;step(1);
  CHECK(shoot_control.shoot_state==SHOOT_STATE_STOP);
  rc.key.v=SHOOT_ON_KEYBOARD;step(1);rc.key.v=0;step(1);
  rc.key.v=SHOOT_OFF_KEYBOARD;step(1);rc.key.v=0;
  CHECK(shoot_control.shoot_state==SHOOT_STATE_STOP);
}
static void test_held_left_on_entry(void) {
  reset_shoot();step(1);rc.mouse.press_l=1;step(150);
  rc.key.v=SHOOT_ON_KEYBOARD;step(1);rc.key.v=0;step(150);expect_trigger_idle();
  rc.mouse.press_l=0;step(1);rc.mouse.press_l=1;step(1);CHECK(output[2]<0);
}
static void test_debug_keeps_running_across_rounds(void) {
  unsigned i;
  reset_shoot();step(1);rc.rc.s[SHOOT_RC_DEBUG_CHANNEL]=RC_SW_UP;step(1);
  motor_feedback(0x207,-500);
  for(i=0;i<7;i++) {
    switch_level(0,3);switch_level(1,3);
    CHECK(shoot_control.trigger_speed_set<0);
    step(500);
    CHECK(shoot_control.shoot_state==SHOOT_STATE_DEBUG);
    CHECK(shoot_control.trigger_speed_set<0);
  }
}
static void test_debug_does_not_exit_on_cycle_timeout(void) {
  reset_shoot();step(1);rc.rc.s[SHOOT_RC_DEBUG_CHANNEL]=RC_SW_UP;step(1);
  motor_feedback(0x207,-1000);
  step(SHOOT_TRIGGER_TIMEOUT + 20);
  CHECK(shoot_control.shoot_state==SHOOT_STATE_DEBUG);
  CHECK(shoot_control.trigger_active);
  CHECK(shoot_control.trigger_speed_set<0);
}
static void test_continuous_timeout_is_per_round(void) {
  unsigned i;
  keyboard_mode();rc.mouse.press_l=1;step(110);motor_feedback(0x207,-500);
  for(i=0;i<7;i++) {
    switch_level(0,3);switch_level(1,3);step(500);
    CHECK(shoot_control.shoot_state==SHOOT_STATE_KEY_MOUSE);
    CHECK(shoot_control.trigger_speed_set<0);
  }
  rc.mouse.press_l=0;step(1);switch_level(0,3);switch_level(1,3);
  CHECK(shoot_control.trigger_speed_set==0);
}
static void test_timeout_brakes_same_cycle_and_latches(void) {
  keyboard_mode();rc.mouse.press_l=1;step(1);rc.mouse.press_l=0;
  motor_feedback(0x205,1000);motor_feedback(0x206,-1000);motor_feedback(0x207,-500);
  step(2999);
  CHECK(shoot_control.shoot_state==SHOOT_STATE_STOP);
  CHECK(shoot_control.trigger_timeout);
  CHECK(output[0]<0 && output[1]>0 && output[2]>0);
  step(5);CHECK(shoot_control.trigger_timeout);
  rc.key.v=SHOOT_ON_KEYBOARD;step(1);CHECK(!shoot_control.trigger_timeout);
}
static void test_stop_clears_drive_integral_immediately(void) {
  keyboard_mode();rc.mouse.press_l=1;step(500);
  motor_feedback(0x205,1);motor_feedback(0x206,-1);motor_feedback(0x207,-1);
  rc.key.v=SHOOT_OFF_KEYBOARD;step(1);
  CHECK(output[0]<0 && output[1]>0 && output[2]>=0);
}
static void test_reverse_feedback_cannot_consume_round(void) {
  keyboard_mode();switch_level(0,3);rc.mouse.press_r=1;step(1);step(700);
  CHECK(shoot_control.reverse_active);motor_feedback(0x207,500);
  step(600);switch_level(1,3);
  CHECK(shoot_control.burst_remaining==3);
  motor_feedback(0x207,-500);switch_level(0,3);switch_level(1,3);
  CHECK(shoot_control.burst_remaining==2);
}
static void test_busy_burst_does_not_queue_left_hold(void) {
  unsigned i;
  keyboard_mode();rc.mouse.press_r=1;step(1);rc.mouse.press_l=1;step(110);
  for(i=0;i<3;i++){switch_level(0,3);switch_level(1,3);}
  step(150);expect_trigger_idle();
  rc.mouse.press_l=0;step(1);rc.mouse.press_l=1;step(1);CHECK(output[2]<0);
}
static void test_reinit_clears_pending_burst(void) {
  keyboard_mode();rc.mouse.press_r=1;step(1);step(710);
  reset_shoot();CHECK(shoot_control.shoot_state==SHOOT_STATE_POWERLESS);
  CHECK(shoot_control.burst_remaining==0 && shoot_control.reverse_time==0);
  CHECK(shoot_control.trigger_speed_set==0 && shoot_control.given_current==0);
}
int main(void) {
  test_powerless_and_restore();test_stop_brakes_all_three();test_command_priority_and_debug_toggle();
  test_single_switch_cycle();test_three_rounds_and_right_hold();test_left_hold_and_release();
  test_stop_cancels_pending_burst_and_held_mouse();test_reverse_does_not_count_round();
  test_switch_timeout();test_remote_loss();test_detection_startup();
  test_invalid_switch_and_restore_edge();test_held_left_on_entry();
  test_right_switch_baseline_and_q_persistence();
  test_debug_keeps_running_across_rounds();test_debug_does_not_exit_on_cycle_timeout();
  test_continuous_timeout_is_per_round();
  test_timeout_brakes_same_cycle_and_latches();test_stop_clears_drive_integral_immediately();
  test_reverse_feedback_cannot_consume_round();test_busy_burst_does_not_queue_left_hold();
  test_reinit_clears_pending_burst();
  printf("Shoot state machine tests: %u failure(s)\n",failures);return failures?1:0;
}
