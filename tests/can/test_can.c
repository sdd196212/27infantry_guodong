#include <stdio.h>
#include <string.h>
#include "user_c.h"
#include "supercap.h"
#include "can2_debug.h"
uint32_t HAL_GetTick(void) { return 50; }
CAN_HandleTypeDef hcan1 = {1}, hcan2 = {2};
static struct { unsigned bus; CAN_TxHeaderTypeDef header; uint8_t data[8]; } frames[8];
static unsigned count, failures;
static uint32_t feedback_id;
static uint32_t cap_ide, cap_rtr, cap_dlc=8;
static int rx_error;
static uint8_t last_hook;
static uint8_t dm_pitch_last[8];
static unsigned dm_pitch_frames;
static int dm_pitch_reject;
#define CHECK(condition) do { if (!(condition)) { printf("FAIL line %d: %s\n", __LINE__, #condition); failures++; } } while (0)
int HAL_CAN_AddTxMessage(CAN_HandleTypeDef *can, CAN_TxHeaderTypeDef *header, uint8_t *data, uint32_t *mailbox) {
  if (count >= 8) return 1;
  frames[count].bus = can->bus;
  frames[count].header = *header;
  memcpy(frames[count].data, data, 8);
  count++;
  *mailbox = 0;
  return 0;
}
int HAL_CAN_GetRxMessage(CAN_HandleTypeDef *can, uint32_t fifo, CAN_RxHeaderTypeDef *header, uint8_t *data) {
  const uint8_t feedback[8] = {0x12,0x34,0xFF,0xFE,0x03,0xE8,42,0};
  (void)can; (void)fifo;
  memset(header, 0, sizeof(*header));
  header->StdId = feedback_id;
  header->IDE = cap_ide;
  header->RTR = cap_rtr;
  header->DLC = cap_dlc;
  memcpy(data, feedback, 8);
  if (feedback_id == 0x100) {
    const uint8_t cap[8]={1,1,80,200,222,85,0,0};
    memcpy(data,cap,8);
  }
  if (rx_error) return 1;
  return 0;
}
void detect_hook(uint8_t index) { last_hook = index; }
/* pitch 达妙驱动在主机测试里的桩：只记录收到的反馈帧。 */
int dm_gimbal_pitch_feedback(const uint8_t *data, uint8_t length) {
  if (length != 8U || dm_pitch_reject) return 1;
  memcpy(dm_pitch_last, data, 8U);
  dm_pitch_frames++;
  return 0;
}
static void expect_frame(unsigned index, unsigned bus, unsigned id, unsigned dlc, const uint8_t *expected) {
  CHECK(index < count);
  if (index >= count) return;
  CHECK(frames[index].bus == bus);
  CHECK(frames[index].header.StdId == id);
  CHECK(frames[index].header.DLC == dlc);
  CHECK(frames[index].header.IDE == CAN_ID_STD);
  CHECK(frames[index].header.RTR == CAN_RTR_DATA);
  CHECK(memcmp(frames[index].data, expected, 8) == 0);
}
static void test_gimbal(void) {
  const uint8_t yaw[8] = {0x12,0x34,0,0,0,0,0,0};
  const uint8_t yaw_negative[8] = {0x9E,0x58,0,0,0,0,0,0};
  const uint8_t zero[8] = {0};
  count = 0;
  CAN_cmd_gimbal(0x1234);
  CHECK(count == 1);
  expect_frame(0,1,0x2FF,6,yaw);
  count = 0;
  CAN_cmd_gimbal(-30000);
  CHECK(count == 1);
  expect_frame(0,1,0x2FF,6,yaw_negative);
  count = 0;
  CAN_cmd_gimbal(0);
  CHECK(count == 1);
  expect_frame(0,1,0x2FF,6,zero);
}
static void test_friction_chassis(void) {
  const uint8_t friction[8] = {0x12,0x34,0xFE,0xDC,0x03,0xE8,0,0};
  const uint8_t chassis[8] = {0,1,0xFF,0xFE,0x03,0xE8,0xFC,0x18};
  const uint8_t zero[8] = {0};
  count = 0;
  CAN_cmd_Friction(0x1234,-292,1000,0);
  CAN_cmd_chassis(1,-2,1000,-1000);
  CHECK(count == 2);
  expect_frame(0,2,0x1FF,8,friction);
  expect_frame(1,1,0x200,8,chassis);
  count = 0;
  CAN_cmd_Friction(0,0,0,0);
  CAN_cmd_chassis(0,0,0,0);
  expect_frame(0,2,0x1FF,8,zero);
  expect_frame(1,1,0x200,8,zero);
}
static void test_feedback(void) {
  const struct { unsigned bus,id; const motor_measure_t *motor; } cases[] = {
    {1,0x201,get_chassis_motor_measure_point(0)},
    {1,0x202,get_chassis_motor_measure_point(1)},
    {1,0x203,get_chassis_motor_measure_point(2)},
    {1,0x204,get_chassis_motor_measure_point(3)},
    {2,0x205,get_friction_rigth_motor_measure_point()},
    {2,0x206,get_friction_left_motor_measure_point()},
    {2,0x207,get_trigger_motor_measure_point()},
    {1,0x209,get_yaw_gimbal_motor_measure_point()}
  };
  unsigned i;
  for (i=0; i<sizeof(cases)/sizeof(cases[0]); i++) {
    feedback_id = cases[i].id;
    HAL_CAN_RxFifo0MsgPendingCallback(cases[i].bus == 1 ? &hcan1 : &hcan2);
    CHECK(cases[i].motor->ecd == 0x1234);
    CHECK(cases[i].motor->speed_rpm == -2);
    CHECK(cases[i].motor->given_current == 1000);
    CHECK(cases[i].motor->temperate == 42);
    CHECK(last_hook == i+1);
  }
}
static void test_supercap_routing(void) {
  const uint8_t command[8]={1,0,120,0,0,0,0,0};
  supercap_feedback_t cap;
  supercap_init(); count=0;
  CHECK(CAN_cmd_supercap(command));
  expect_frame(0,1,0x001,8,command);
  count=8; CHECK(!CAN_cmd_supercap(command)); count=0;
  feedback_id=0x100;
  HAL_CAN_RxFifo0MsgPendingCallback(&hcan2);
  supercap_get_feedback(50,&cap); CHECK(!cap.online);
  cap_dlc=7; HAL_CAN_RxFifo0MsgPendingCallback(&hcan1);
  supercap_get_feedback(50,&cap); CHECK(!cap.online);
  cap_dlc=8; cap_ide=4; HAL_CAN_RxFifo0MsgPendingCallback(&hcan1);
  supercap_get_feedback(50,&cap); CHECK(!cap.online);
  cap_ide=0; cap_rtr=2; HAL_CAN_RxFifo0MsgPendingCallback(&hcan1);
  supercap_get_feedback(50,&cap); CHECK(!cap.online);
  cap_rtr=0; rx_error=1; HAL_CAN_RxFifo0MsgPendingCallback(&hcan1);
  supercap_get_feedback(50,&cap); CHECK(!cap.online);
  rx_error=0; HAL_CAN_RxFifo0MsgPendingCallback(&hcan1);
  supercap_get_feedback(50,&cap);
  CHECK(cap.online && cap.motor_power_w==400 && cap.energy_percent==80);
}
static void test_dm_pitch_feedback(void) {
  /* HAL_CAN_GetRxMessage 桩固定返回这帧 8 字节数据 */
  const uint8_t expected[8] = {0x12,0x34,0xFF,0xFE,0x03,0xE8,42,0};
  unsigned before;

  memset(dm_pitch_last, 0, sizeof(dm_pitch_last));
  dm_pitch_frames = 0U;
  can2_debug.raw_rx_count = 0U;
  can2_debug.master_rx_count = 0U;
  feedback_id = 0x00U;
  last_hook = 0xFFU;
  HAL_CAN_RxFifo0MsgPendingCallback(&hcan2);
  CHECK(dm_pitch_frames == 1U);
  CHECK(memcmp(dm_pitch_last, expected, 8U) == 0);
  CHECK(last_hook == PITCH_GIMBAL_MOTOR_TOE);
  CHECK(can2_debug.raw_rx_count == 1U && can2_debug.raw_rx_id == 0U);
  CHECK(can2_debug.master_rx_count == 1U);
  CHECK(can2_debug.master_rx_data[0] == expected[0]);

  /* The same ID on another bus must not become pitch feedback. */
  before = dm_pitch_frames;
  last_hook = 0xFFU;
  HAL_CAN_RxFifo0MsgPendingCallback(&hcan1);
  CHECK(dm_pitch_frames == before);
  CHECK(last_hook == 0xFFU);
  CHECK(can2_debug.raw_rx_count == 1U && can2_debug.master_rx_count == 1U);

  /* DLC 不是 8 的帧不进入达妙驱动 */
  cap_dlc = 7U;
  last_hook = 0xFFU;
  HAL_CAN_RxFifo0MsgPendingCallback(&hcan2);
  CHECK(dm_pitch_frames == before);
  CHECK(last_hook == 0xFFU);
  cap_dlc = 8U;
  CHECK(can2_debug.raw_rx_count == 2U && can2_debug.raw_rx_dlc == 7U);
  CHECK(can2_debug.raw_rx_data[7] == 0U && can2_debug.master_rx_count == 1U);

  feedback_id = 0x22U;
  HAL_CAN_RxFifo0MsgPendingCallback(&hcan2);
  CHECK(dm_pitch_frames == before);
  CHECK(last_hook == 0xFFU);
  feedback_id = 0x09U;
  HAL_CAN_RxFifo0MsgPendingCallback(&hcan2);
  CHECK(dm_pitch_frames == before);
  CHECK(last_hook == 0xFFU);
  feedback_id = 0x00U;
  cap_ide = 4U;
  HAL_CAN_RxFifo0MsgPendingCallback(&hcan2);
  CHECK(dm_pitch_frames == before);
  cap_ide = 0U;
  cap_rtr = 2U;
  HAL_CAN_RxFifo0MsgPendingCallback(&hcan2);
  CHECK(dm_pitch_frames == before);
  cap_rtr = 0U;
  dm_pitch_reject = 1;
  HAL_CAN_RxFifo0MsgPendingCallback(&hcan2);
  CHECK(last_hook == 0xFFU);
  dm_pitch_reject = 0;
}
static int current_slot(unsigned slot) {
  return (int16_t)((uint16_t)frames[0].data[2*slot] << 8 | frames[0].data[2*slot+1]);
}
static void test_final_current_limits(void) {
  const struct { int16_t input, m3508, m6020, m2006; } cases[] = {
    {-32768,-16000,-25000,-9000}, {-25001,-16000,-25000,-9000},
    {-25000,-16000,-25000,-9000}, {-16001,-16000,-16001,-9000},
    {-16000,-16000,-16000,-9000}, {-9001,-9001,-9001,-9000},
    {-9000,-9000,-9000,-9000}, {-1,-1,-1,-1}, {0,0,0,0}, {1,1,1,1},
    {9000,9000,9000,9000}, {9001,9001,9001,9000},
    {16000,16000,16000,9000}, {16001,16000,16001,9000},
    {25000,16000,25000,9000}, {25001,16000,25000,9000}, {32767,16000,25000,9000}
  };
  unsigned i,j;
  for(i=0;i<sizeof(cases)/sizeof(cases[0]);++i) {
    int16_t x=cases[i].input;
    count=0; CAN_cmd_chassis(x,x,x,x);
    CHECK(count==1);
    for(j=0;j<4;++j) CHECK(current_slot(j)==cases[i].m3508);
    count=0; CAN_cmd_Friction(x,x,x,0);
    CHECK(count==1);
    CHECK(current_slot(0)==cases[i].m3508);
    CHECK(current_slot(1)==cases[i].m3508);
    CHECK(current_slot(2)==cases[i].m2006);
    CHECK(current_slot(3)==0);
    count=0; CAN_cmd_gimbal(x);
    CHECK(count==1); CHECK(current_slot(0)==cases[i].m6020);
    for(j=1;j<4;++j) CHECK(current_slot(j)==0);
  }
}
int main(void) {
  test_final_current_limits();
  test_supercap_routing();
  test_gimbal(); test_friction_chassis(); test_feedback();
  test_dm_pitch_feedback();
  printf("CAN tests: %u failure(s)\n",failures);
  return failures ? 1 : 0;
}
