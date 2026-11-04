/*
 * dm_gimbal_pitch 主机测试：验证 pitch 达妙电机的使能/失能时序、
 * MIT 前馈力矩帧内容、反馈换算和错误后重新使能。
 */
#include <stdio.h>
#include <string.h>

#include "dm_gimbal_pitch.h"
#include "can2_debug.h"
volatile can2_debug_t can2_debug;

#define MAX_FRAMES 16U

typedef struct
{
  uint32_t id;
  uint8_t dlc;
  uint8_t data[8];
} captured_frame_t;

static captured_frame_t frames[MAX_FRAMES];
static unsigned frame_count;
static int failures;
static HAL_StatusTypeDef send_status = HAL_OK;
static uint32_t test_tick;
uint32_t HAL_GetTick(void) { return test_tick; }

CAN_HandleTypeDef hcan2;

HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *hcan,
                                       CAN_TxHeaderTypeDef *header,
                                       uint8_t *data,
                                       uint32_t *mailbox)
{
  if (hcan != &hcan2 || header->IDE != CAN_ID_STD || header->RTR != CAN_RTR_DATA)
    return HAL_ERROR;
  if (send_status != HAL_OK) return send_status;
  if (mailbox != NULL)
  {
    *mailbox = 0U;
  }
  if (frame_count >= MAX_FRAMES)
  {
    return HAL_ERROR;
  }
  frames[frame_count].id = header->StdId;
  frames[frame_count].dlc = (uint8_t)header->DLC;
  memcpy(frames[frame_count].data, data, 8U);
  frame_count++;
  return HAL_OK;
}

#define CHECK(condition)                                                       \
  do                                                                          \
  {                                                                           \
    if (!(condition))                                                         \
    {                                                                         \
      printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #condition);             \
      failures++;                                                             \
    }                                                                         \
  } while (0)

static void clear_frames(void)
{
  frame_count = 0U;
}

/* 达妙管理命令帧：ID 为电机 ID，前 7 字节 0xFF，末字节为命令码。 */
static int frame_is_command(unsigned index, uint8_t command)
{
  const captured_frame_t *frame = &frames[index];
  unsigned i;

  if (frame->id != 0x09U || frame->dlc != 8U)
  {
    return 0;
  }
  for (i = 0U; i < 7U; ++i)
  {
    if (frame->data[i] != 0xFFU)
    {
      return 0;
    }
  }
  return frame->data[7] == command;
}

/* 按驱动默认 MIT 范围组一帧反馈，便于验证解码后的换算。 */
static void build_feedback(uint8_t *data, uint8_t error, float position,
                           float velocity, float torque)
{
  uint32_t position_raw = dm_float_to_uint(position, -12.5f, 12.5f, 16U);
  uint32_t velocity_raw = dm_float_to_uint(velocity, -30.0f, 30.0f, 12U);
  uint32_t torque_raw = dm_float_to_uint(torque, -10.0f, 10.0f, 12U);

  data[0] = (uint8_t)((error << 4) | 9U);
  data[1] = (uint8_t)(position_raw >> 8);
  data[2] = (uint8_t)position_raw;
  data[3] = (uint8_t)(velocity_raw >> 4);
  data[4] = (uint8_t)(((velocity_raw & 0x0FU) << 4) | (torque_raw >> 8));
  data[5] = (uint8_t)torque_raw;
  data[6] = 40U;
  data[7] = 35U;
}

int main(void)
{
  const motor_measure_t *measure;
  uint8_t feedback[8];
  uint16_t ecd_before;

  /* 1. 初始化不发帧 */
  CHECK(dm_gimbal_pitch_init() == HAL_OK);
  CHECK(frame_count == 0U);

  /* 2. 第一次出力：先使能，再发 MIT 纯前馈力矩帧 */
  clear_frames();
  CHECK(dm_gimbal_pitch_set_torque(0.8f) == HAL_OK);
  CHECK(frame_count == 2U);
  CHECK(frame_is_command(0U, 0xFCU));
  CHECK(can2_debug.pitch_control_calls == 1U);
  CHECK(can2_debug.tx_attempts == 2U && can2_debug.tx_queued == 2U);
  CHECK(can2_debug.enable_queued == 1U && can2_debug.tx_failed == 0U);
  CHECK(frames[1].id == 0x09U);
  CHECK(frames[1].dlc == 8U);
  {
    /* 位置 0、速度 0、Kp 0、Kd 0、力矩 0.8Nm => 0.8*4095/20 取整后 0x8A3 */
    const uint8_t expected[8] = {0x7FU, 0xFFU, 0x7FU, 0xF0U, 0x00U, 0x00U, 0x08U, 0xA3U};
    CHECK(memcmp(frames[1].data, expected, 8U) == 0);
  }

  /* 3. 已使能后每个周期只发力矩帧；负力矩用于反方向控制 */
  clear_frames();
  CHECK(dm_gimbal_pitch_set_torque(-0.8f) == HAL_OK);
  CHECK(frame_count == 1U);
  CHECK(frames[0].data[6] == 0x07U);
  CHECK(frames[0].data[7] == 0x5BU);

  clear_frames();
  CHECK(dm_gimbal_pitch_set_torque(0.0f) == HAL_OK);
  CHECK(frame_count == 1U);
  CHECK(frames[0].data[6] == 0x07U);
  CHECK(frames[0].data[7] == 0xFFU);

  /* A queued FC is not motor confirmation. Retry every 100 ms without RX. */
  test_tick = 99U;
  clear_frames();
  CHECK(dm_gimbal_pitch_set_torque(0.0f) == HAL_OK);
  CHECK(frame_count == 1U);
  test_tick = 100U;
  clear_frames();
  CHECK(dm_gimbal_pitch_set_torque(0.0f) == HAL_OK);
  CHECK(frame_count == 2U);
  CHECK(frame_is_command(0U, 0xFCU));

  /* ERR=1 means enabled, not a fault: do not resend FC every cycle. */
  build_feedback(feedback, 1U, 0.0f, 0.0f, 0.0f);
  CHECK(dm_gimbal_pitch_feedback(feedback, 8U) == HAL_OK);
  clear_frames();
  CHECK(dm_gimbal_pitch_set_torque(0.8f) == HAL_OK);
  CHECK(frame_count == 1U);
  CHECK(frames[0].id == 0x09U);
  CHECK(!frame_is_command(0U, 0xFCU));

  test_tick = 1000U;
  CHECK(dm_gimbal_pitch_feedback(feedback, 8U) == HAL_OK);
  clear_frames();
  CHECK(dm_gimbal_pitch_set_torque(0.0f) == HAL_OK);
  CHECK(frame_count == 1U);
  test_tick = 1100U;
  clear_frames();
  CHECK(dm_gimbal_pitch_set_torque(0.0f) == HAL_OK);
  CHECK(frame_count == 2U);
  CHECK(frame_is_command(0U, 0xFCU));

  /* 4. 失能只发一次 */
  clear_frames();
  CHECK(dm_gimbal_pitch_disable() == HAL_OK);
  CHECK(frame_count == 1U);
  CHECK(frame_is_command(0U, 0xFDU));

  clear_frames();
  CHECK(dm_gimbal_pitch_disable() == HAL_OK);
  CHECK(frame_count == 0U);

  /* 5. 反馈换算：达妙输出端弧度 -> 单圈编码值 */
  measure = dm_gimbal_pitch_measure();
  CHECK(measure != NULL);

  build_feedback(feedback, 0U, 0.5f, 3.0f, 0.0f);
  CHECK(dm_gimbal_pitch_feedback(feedback, 8U) == HAL_OK);
  CHECK(measure->ecd == 651U);
  CHECK(measure->speed_rpm == 28);
  CHECK(measure->temperate == 40U);

  build_feedback(feedback, 0U, -0.5f, 0.0f, 0.0f);
  CHECK(dm_gimbal_pitch_feedback(feedback, 8U) == HAL_OK);
  /* 截断取整，-0.5rad 对应 -652 个编码值，折算到 0~8191 为 7540 */
  CHECK(measure->ecd == 7540U);
  CHECK(measure->last_ecd == 651U);

  build_feedback(feedback, 0U, 7.0f, 0.0f, 0.0f);
  CHECK(dm_gimbal_pitch_feedback(feedback, 8U) == HAL_OK);
  CHECK(measure->ecd == 934U);

  /* 6. 非法帧长直接拒绝，不破坏已有反馈 */
  ecd_before = measure->ecd;
  CHECK(dm_gimbal_pitch_feedback(feedback, 7U) == HAL_ERROR);
  CHECK(measure->ecd == ecd_before);

  /* 7. CAN timeout requires FB clear, FC enable, then MIT torque. */
  build_feedback(feedback, 0x0DU, 0.0f, 0.0f, 0.0f);
  CHECK(dm_gimbal_pitch_feedback(feedback, 8U) == HAL_OK);

  clear_frames();
  CHECK(dm_gimbal_pitch_set_torque(0.8f) == HAL_OK);
  CHECK(frame_count == 3U);
  CHECK(frame_is_command(0U, 0xFBU));
  CHECK(frame_is_command(1U, 0xFCU));
  CHECK(frames[2].id == 0x09U);

  /* Failed recovery must be retried before sending torque. */
  CHECK(dm_gimbal_pitch_feedback(feedback, 8U) == HAL_OK);
  clear_frames();
  send_status = HAL_ERROR;
  CHECK(dm_gimbal_pitch_set_torque(0.8f) == HAL_ERROR);
  CHECK(frame_count == 0U);
  CHECK(can2_debug.tx_failed == 1U && can2_debug.last_tx_status == HAL_ERROR);
  CHECK(can2_debug.last_tx_kind == 0xFBU);
  send_status = HAL_OK;
  CHECK(dm_gimbal_pitch_set_torque(0.8f) == HAL_OK);
  CHECK(frame_count == 3U);
  CHECK(frame_is_command(0U, 0xFBU));
  CHECK(frame_is_command(1U, 0xFCU));

  /* A disabled feedback after motor power cycling needs FC again. */
  build_feedback(feedback, 0U, 0.0f, 0.0f, 0.0f);
  CHECK(dm_gimbal_pitch_feedback(feedback, 8U) == HAL_OK);
  clear_frames();
  CHECK(dm_gimbal_pitch_set_torque(0.8f) == HAL_OK);
  CHECK(frame_count == 2U);
  CHECK(frame_is_command(0U, 0xFCU));

  /* Shared Master IDs must not mix feedback from different motors. */
  ecd_before = measure->ecd;
  build_feedback(feedback, 1U, 1.0f, 0.0f, 0.0f);
  feedback[0] = 0x18U;
  CHECK(dm_gimbal_pitch_feedback(feedback, 8U) == HAL_ERROR);
  CHECK(measure->ecd == ecd_before);
  CHECK(dm_gimbal_pitch_feedback(NULL, 8U) == HAL_ERROR);

  /* Retry timing must survive the millisecond tick wrapping. */
  clear_frames();
  CHECK(dm_gimbal_pitch_disable() == HAL_OK);
  test_tick = 0xFFFFFFD0U;
  clear_frames();
  CHECK(dm_gimbal_pitch_set_torque(0.0f) == HAL_OK);
  CHECK(frame_count == 2U);
  test_tick = 0x33U;
  clear_frames();
  CHECK(dm_gimbal_pitch_set_torque(0.0f) == HAL_OK);
  CHECK(frame_count == 1U);
  test_tick = 0x34U;
  clear_frames();
  CHECK(dm_gimbal_pitch_set_torque(0.0f) == HAL_OK);
  CHECK(frame_count == 2U);
  CHECK(frame_is_command(0U, 0xFCU));

  if (failures != 0)
  {
    printf("%d checks failed\n", failures);
    return 1;
  }

  printf("dm_gimbal_pitch tests passed\n");
  return 0;
}
