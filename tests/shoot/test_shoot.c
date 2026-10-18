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
static void test_pending_shots_wait_for_switch_without_timeout(void) {
  unsigned burst,loaded,i;
  /* 单发/三发在开关一直按下或一直松开时，等待实际完成事件，不按时间退出。 */
  for(burst=0;burst<2;burst++) {
    for(loaded=0;loaded<2;loaded++) {
      keyboard_mode();motor_feedback(0x207,-500);
      if(loaded) switch_level(0,3);
      if(burst) rc.mouse.press_r=1; else rc.mouse.press_l=1;
      step(1);rc.mouse.press_l=rc.mouse.press_r=0;
      step(3050);
      CHECK(shoot_control.shoot_state==SHOOT_STATE_KEY_MOUSE);
      CHECK(shoot_control.trigger_active && output[2]<0);
      CHECK(shoot_control.burst_remaining==(burst?3:1));
      step(67000); /* 跨过旧 uint16_t 计时范围，也不能自动停机或扣减余量。 */
      CHECK(shoot_control.shoot_state==SHOOT_STATE_KEY_MOUSE);
      CHECK(shoot_control.trigger_active && output[0]>0 && output[1]<0 && output[2]<0);
      CHECK(!shoot_control.trigger_timeout);
      CHECK(shoot_control.burst_remaining==(burst?3:1));
      for(i=0;i<(burst?3U:1U);i++) {
        switch_level(0,3);switch_level(1,3);
      }
      motor_feedback(0x207,0);step(1);expect_trigger_idle();
    }
  }
}
static void test_remote_loss(void) {
  keyboard_mode();rc.mouse.press_l=1;step(110);error_list[DBUS_TOE].error_exist=1;
  motor_feedback(0x205,1000);motor_feedback(0x207,-500);step(1);expect_zero();
  motor_feedback(0x205,0);motor_feedback(0x207,0);
  rc.key.v=SHOOT_ON_KEYBOARD;step(2);expect_zero();
  error_list[DBUS_TOE].error_exist=0;step(110);expect_zero();
}
static void test_detection_startup(void) {
  referee_registered=ui_registered=0;
  reset_shoot();memset(&rc,0,sizeof(rc));MX_FREERTOS_Init();CHECK(detection!=NULL);
  CHECK(referee_registered==1 && ui_registered==1);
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
 * levels, unintended automatic stops and reverse miscounts. */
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
static void test_debug_keeps_running_without_switch_events(void) {
  reset_shoot();step(1);rc.rc.s[SHOOT_RC_DEBUG_CHANNEL]=RC_SW_UP;step(1);
  motor_feedback(0x207,-1000);
  step(70000);
  CHECK(shoot_control.shoot_state==SHOOT_STATE_DEBUG);
  CHECK(shoot_control.trigger_active);
  CHECK(shoot_control.trigger_speed_set<0);
}
static void test_continuous_keeps_running_across_rounds(void) {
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
static void test_long_continuous_run_stops_on_new_command(void) {
  keyboard_mode();rc.mouse.press_l=1;step(110);motor_feedback(0x207,-500);
  step(70000);
  CHECK(shoot_control.shoot_state==SHOOT_STATE_KEY_MOUSE);
  CHECK(shoot_control.trigger_active);
  CHECK(output[0]>0 && output[1]<0);
  motor_feedback(0x205,1000);motor_feedback(0x206,-1000);
  rc.key.v=SHOOT_OFF_KEYBOARD;step(1);
  CHECK(shoot_control.shoot_state==SHOOT_STATE_STOP);
  CHECK(output[0]<0 && output[1]>0 && output[2]>0);
  CHECK(!shoot_control.trigger_active && !shoot_control.trigger_timeout);
}
static void test_long_stall_keeps_reverse_recovery_and_remote_stop(void) {
  unsigned i;
  int saw_forward=0,saw_reverse=0;
  keyboard_mode();rc.mouse.press_l=1;step(1);rc.mouse.press_l=0;
  step(70000);
  CHECK(shoot_control.shoot_state==SHOOT_STATE_KEY_MOUSE);
  CHECK(shoot_control.burst_remaining==1 && shoot_control.trigger_active);
  for(i=0;i<1400;i++) {
    step(1);
    if(shoot_control.reverse_active && output[2]>0) saw_reverse=1;
    if(!shoot_control.reverse_active && output[2]<0) saw_forward=1;
  }
  CHECK(saw_forward && saw_reverse);
  error_list[DBUS_TOE].error_exist=1;step(1);expect_zero();
  CHECK(shoot_control.shoot_state==SHOOT_STATE_POWERLESS);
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
/* 使用当前可调参数比较 RPM 与旧单位闭环，调参后仍验证单位换算和电流输出。 */
static void test_rpm_feedback_targets_and_current_equivalence(void) {
  const fp32 old_fric_scale=0.0004158097489034945f;
  const fp32 old_trigger_scale=0.002908882086657216f;
  const fp32 old_right_gains[3]={FRICTION_MOTOR_RIGHT_SPEED_PID_KP/old_fric_scale,
      FRICTION_MOTOR_RIGHT_SPEED_PID_KI/old_fric_scale,FRICTION_MOTOR_RIGHT_SPEED_PID_KD/old_fric_scale};
  const fp32 old_left_gains[3]={FRICTION_MOTOR_LEFT_SPEED_PID_KP/old_fric_scale,
      FRICTION_MOTOR_LEFT_SPEED_PID_KI/old_fric_scale,FRICTION_MOTOR_LEFT_SPEED_PID_KD/old_fric_scale};
  const fp32 old_trigger_gains[3]={TRIGGER_SPEED_PID_KP/old_trigger_scale,
      TRIGGER_SPEED_PID_KI/old_trigger_scale,TRIGGER_SPEED_PID_KD/old_trigger_scale};
  pid_type_def reference[3];
  unsigned i,j;
  int16_t rpm[3];
  reset_shoot();step(1);
  PID_init(&reference[0],PID_POSITION,old_right_gains,16000.0f,2000.0f);
  PID_init(&reference[1],PID_POSITION,old_left_gains,16000.0f,2000.0f);
  PID_init(&reference[2],PID_POSITION,old_trigger_gains,10000.0f,9000.0f);
  rc.rc.s[SHOOT_RC_DEBUG_CHANNEL]=RC_SW_UP;
  for(i=0;i<80;i++) {
    rpm[0]=(int16_t)(6000+20*i);
    rpm[1]=(int16_t)(-6200-10*i);
    rpm[2]=(int16_t)(-1100-8*i);
    if(i<5)rpm[0]=rpm[1]=rpm[2]=0; /* 启动饱和，随后接近目标并跨越零误差。 */
    for(j=0;j<3;j++)motor_feedback(0x205+j,rpm[j]);
    step(1);
    CHECK(shoot_control.motor_fric[0].speed==(fp32)rpm[0]);
    CHECK(shoot_control.motor_fric[1].speed==(fp32)rpm[1]);
    CHECK(shoot_control.speed==(fp32)rpm[2]);
    CHECK(shoot_control.motor_fric[0].speed_set==FRIC_SPEED_RPM);
    CHECK(shoot_control.motor_fric[1].speed_set==-FRIC_SPEED_RPM);
    CHECK(shoot_control.trigger_speed_set==TRIGGER_SPEED_RPM);
    PID_calc(&reference[0],rpm[0]*old_fric_scale,FRIC_SPEED_RPM*old_fric_scale);
    PID_calc(&reference[1],rpm[1]*old_fric_scale,-FRIC_SPEED_RPM*old_fric_scale);
    PID_calc(&reference[2],rpm[2]*old_trigger_scale,TRIGGER_SPEED_RPM*old_trigger_scale);
    for(j=0;j<3;j++)CHECK(abs(output[j]-(int16_t)reference[j].out)<=1);
  }
  /* E 停止后仍以原来的电流强度制动。 */
  motor_feedback(0x205,1000);motor_feedback(0x206,-1000);motor_feedback(0x207,-500);
  rc.key.v=SHOOT_OFF_KEYBOARD;step(1);
  for(j=0;j<3;j++)PID_clear(&reference[j]);
  PID_calc(&reference[0],1000*old_fric_scale,0);
  PID_calc(&reference[1],-1000*old_fric_scale,0);
  PID_calc(&reference[2],-500*old_trigger_scale,0);
  for(j=0;j<3;j++)CHECK(abs(output[j]-(int16_t)reference[j].out)<=1);
}
static void test_rpm_stall_boundary_and_reverse_target(void) {
  keyboard_mode();motor_feedback(0x207,-344);rc.mouse.press_l=1;
  step(BLOCK_TIME+10);
  CHECK(!shoot_control.reverse_active && shoot_control.block_time==0);
  motor_feedback(0x207,-343);step(BLOCK_TIME-1);
  CHECK(!shoot_control.reverse_active);
  step(1);CHECK(shoot_control.reverse_active);
  CHECK(shoot_control.trigger_speed_set==-TRIGGER_SPEED_RPM);
  step(REVERSE_TIME);CHECK(!shoot_control.reverse_active);
  CHECK(shoot_control.trigger_speed_set<0);
}
static void test_burst_has_dedicated_speed_and_restores_after_reverse(void) {
  unsigned i;
  keyboard_mode();rc.mouse.press_r=1;step(1);rc.mouse.press_r=0;
  CHECK(shoot_control.trigger_speed_set==-3000.0f);
  CHECK(shoot_control.speed_set==-3000.0f && output[2]<0);
  step(BLOCK_TIME);
  CHECK(shoot_control.reverse_active);
  CHECK(shoot_control.trigger_speed_set==-TRIGGER_SPEED_RPM);
  step(REVERSE_TIME);motor_feedback(0x207,-3000);step(1);
  CHECK(!shoot_control.reverse_active && shoot_control.burst_remaining==3);
  CHECK(shoot_control.trigger_speed_set==-3000.0f);
  for(i=0;i<3;i++) {
    switch_level(0,3);switch_level(1,3);
    CHECK(shoot_control.burst_remaining==2-i);
    CHECK(shoot_control.trigger_speed_set==(i<2 ? -3000.0f : 0.0f));
  }
  /* 三发结束后的单发、长按连发和调试仍使用普通拨弹转速。 */
  rc.mouse.press_l=1;step(1);
  CHECK(shoot_control.fire_mode==SHOOT_FIRE_SINGLE);
  CHECK(shoot_control.trigger_speed_set<0);
  step(SHOOT_CONTINUOUS_DELAY);
  CHECK(shoot_control.fire_mode==SHOOT_FIRE_CONTINUOUS);
  CHECK(shoot_control.trigger_speed_set<0);
  rc.rc.s[SHOOT_RC_DEBUG_CHANNEL]=RC_SW_UP;step(1);
  CHECK(shoot_control.shoot_state==SHOOT_STATE_DEBUG);
  CHECK(shoot_control.trigger_speed_set==TRIGGER_SPEED_RPM);
}
int main(void) {
  test_burst_has_dedicated_speed_and_restores_after_reverse();
  test_rpm_feedback_targets_and_current_equivalence();test_rpm_stall_boundary_and_reverse_target();
  test_powerless_and_restore();test_stop_brakes_all_three();test_command_priority_and_debug_toggle();
  test_single_switch_cycle();test_three_rounds_and_right_hold();test_left_hold_and_release();
  test_stop_cancels_pending_burst_and_held_mouse();test_reverse_does_not_count_round();
  test_pending_shots_wait_for_switch_without_timeout();test_remote_loss();test_detection_startup();
  test_invalid_switch_and_restore_edge();test_held_left_on_entry();
  test_right_switch_baseline_and_q_persistence();
  test_debug_keeps_running_across_rounds();test_debug_keeps_running_without_switch_events();
  test_continuous_keeps_running_across_rounds();
  test_long_continuous_run_stops_on_new_command();test_long_stall_keeps_reverse_recovery_and_remote_stop();
  test_stop_clears_drive_integral_immediately();
  test_reverse_feedback_cannot_consume_round();test_busy_burst_does_not_queue_left_hold();
  test_reinit_clears_pending_burst();
  printf("Shoot state machine tests: %u failure(s)\n",failures);return failures?1:0;
}
