#include <stdio.h>
#include <string.h>
#include "user_c.h"
CAN_HandleTypeDef hcan1 = {1}, hcan2 = {2};
static struct { unsigned bus; CAN_TxHeaderTypeDef header; uint8_t data[8]; } frames[8];
static unsigned count, failures;
static uint32_t feedback_id;
static uint8_t last_hook;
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
  header->DLC = 8;
  memcpy(data, feedback, 8);
  return 0;
}
void detect_hook(uint8_t index) { last_hook = index; }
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
  const uint8_t pitch[8] = {0,0,0xFE,0xDC,0,0,0,0};
  const uint8_t yaw_negative[8] = {0x8A,0xD0,0,0,0,0,0,0};
  const uint8_t pitch_positive[8] = {0,0,0x75,0x30,0,0,0,0};
  const uint8_t zero[8] = {0};
  count = 0;
  CAN_cmd_gimbal(0x1234, -292, 0);
  CHECK(count == 2);
  expect_frame(0,1,0x2FF,6,yaw);
  expect_frame(1,2,0x2FF,6,pitch);
  count = 0;
  CAN_cmd_gimbal(-30000,30000,123);
  CHECK(count == 2);
  expect_frame(0,1,0x2FF,6,yaw_negative);
  expect_frame(1,2,0x2FF,6,pitch_positive);
  count = 0;
  CAN_cmd_gimbal(0,0,0);
  CHECK(count == 2);
  expect_frame(0,1,0x2FF,6,zero);
  expect_frame(1,2,0x2FF,6,zero);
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
    {1,0x209,get_yaw_gimbal_motor_measure_point()},
    {2,0x20A,get_pitch_gimbal_motor_measure_point()}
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
int main(void) {
  test_gimbal(); test_friction_chassis(); test_feedback();
  printf("CAN tests: %u failure(s)\n",failures);
  return failures ? 1 : 0;
}
