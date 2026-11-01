#include <math.h>
#include <stdio.h>
#include <string.h>

#include "dm_motor.h"

static CAN_HandleTypeDef can1 = {1U};
static CAN_TxHeaderTypeDef last_header;
static uint8_t last_data[8];
static uint32_t send_count;
static HAL_StatusTypeDef send_status = HAL_OK;

static unsigned failures;

#define CHECK(condition) do { \
  if (!(condition)) { \
    printf("FAIL line %d: %s\n", __LINE__, #condition); \
    ++failures; \
  } \
} while (0)

HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *hcan,
                                       CAN_TxHeaderTypeDef *header,
                                       uint8_t *data,
                                       uint32_t *mailbox)
{
  (void)hcan;
  last_header = *header;
  memcpy(last_data, data, sizeof(last_data));
  ++send_count;
  if (mailbox != NULL) *mailbox = 0U;
  return send_status;
}

static void clear_frame(void)
{
  memset(&last_header, 0, sizeof(last_header));
  memset(last_data, 0, sizeof(last_data));
  send_count = 0U;
  send_status = HAL_OK;
}

static void test_models_and_conversion(void)
{
  dm_motor_t motor;
  dm_motor_limits_t limits;

  CHECK(dm_motor_init(&motor, DM_MOTOR_4340P, 0x33U) == HAL_OK);
  CHECK(dm_motor_init(&motor, (dm_motor_model_t)-1, 0x33U) == HAL_ERROR);
  CHECK(dm_motor_init(&motor, DM_MOTOR_8009P, 0x800U) == HAL_ERROR);
  CHECK(dm_motor_init(&motor, DM_MOTOR_8009P, 0x04U) == HAL_OK);
  CHECK(dm_motor_get_limits(&motor, &limits) == HAL_OK);
  CHECK(fabsf(limits.position_min + 12.5f) < 0.0001f);
  CHECK(fabsf(limits.position_max - 12.5f) < 0.0001f);
  CHECK(fabsf(limits.velocity_min + 30.0f) < 0.0001f);
  CHECK(fabsf(limits.torque_max - 10.0f) < 0.0001f);
  limits.position_min = -3.14f;
  limits.position_max = 3.14f;
  limits.velocity_min = -45.0f;
  limits.velocity_max = 45.0f;
  limits.torque_min = -54.0f;
  limits.torque_max = 54.0f;
  CHECK(dm_motor_set_limits(&motor, &limits) == HAL_OK);
  CHECK(dm_motor_get_limits(&motor, &limits) == HAL_OK);
  CHECK(fabsf(limits.position_min + 3.14f) < 0.0001f);
  CHECK(fabsf(limits.velocity_max - 45.0f) < 0.0001f);
  CHECK(fabsf(limits.torque_max - 54.0f) < 0.0001f);
  CHECK(dm_float_to_uint(-12.5f, -12.5f, 12.5f, 16U) == 0U);
  CHECK(dm_float_to_uint(12.5f, -12.5f, 12.5f, 16U) == 65535U);
  CHECK(dm_float_to_uint(-100.0f, -12.5f, 12.5f, 16U) == 0U);
  CHECK(dm_float_to_uint(100.0f, -12.5f, 12.5f, 16U) == 65535U);
  CHECK(fabsf(dm_uint_to_float(32768U, -12.5f, 12.5f, 16U)) < 0.001f);
}

static void test_mit_frame(void)
{
  dm_motor_t motor;
  CHECK(dm_motor_init(&motor, DM_MOTOR_4340P, 0x33U) == HAL_OK);
  clear_frame();
  CHECK(dm_motor_mit_control(&can1, &motor, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f) == HAL_OK);
  CHECK(send_count == 1U);
  CHECK(last_header.StdId == 0x33U);
  CHECK(last_header.IDE == CAN_ID_STD);
  CHECK(last_header.RTR == CAN_RTR_DATA);
  CHECK(last_header.DLC == 8U);
  CHECK(last_data[0] == 0x7FU && last_data[1] == 0xFFU);
  CHECK(last_data[2] == 0x7FU && last_data[3] == 0xF0U);
  CHECK(last_data[4] == 0x00U && last_data[5] == 0x00U);
  CHECK(last_data[6] == 0x07U && last_data[7] == 0xFFU);

  clear_frame();
  CHECK(dm_motor_mit_control(&can1, &motor, -100.0f, 100.0f, 999.0f, 999.0f, -100.0f) == HAL_OK);
  CHECK(last_data[0] == 0x00U && last_data[1] == 0x00U);
  CHECK(last_data[2] == 0xFFU && last_data[3] == 0xFFU);
  CHECK(last_data[4] == 0xFFU && last_data[5] == 0xFFU);
  CHECK(last_data[6] == 0xF0U && last_data[7] == 0x00U);
}

static void test_other_commands(void)
{
  dm_motor_t motor;
  CHECK(dm_motor_init(&motor, DM_MOTOR_8009P, 0x04U) == HAL_OK);
  clear_frame();
  CHECK(dm_motor_position_speed_control(&can1, &motor, 1.0f, -2.0f) == HAL_OK);
  CHECK(last_header.StdId == 0x104U && last_header.DLC == 8U);
  CHECK(last_data[0] == 0x00U && last_data[1] == 0x00U && last_data[2] == 0x80U && last_data[3] == 0x3FU);
  CHECK(last_data[4] == 0x00U && last_data[5] == 0x00U && last_data[6] == 0x00U && last_data[7] == 0xC0U);

  clear_frame();
  CHECK(dm_motor_speed_control(&can1, &motor, 2.0f) == HAL_OK);
  CHECK(last_header.StdId == 0x204U && last_header.DLC == 4U);
  CHECK(last_data[0] == 0x00U && last_data[1] == 0x00U && last_data[2] == 0x00U && last_data[3] == 0x40U);

  clear_frame();
  CHECK(dm_motor_enable(&can1, &motor) == HAL_OK);
  CHECK(last_header.StdId == 0x04U && last_header.DLC == 8U && last_data[7] == 0xFCU);
  CHECK(dm_motor_disable(&can1, &motor) == HAL_OK && last_data[7] == 0xFDU);
  CHECK(dm_motor_save_zero(&can1, &motor) == HAL_OK && last_data[7] == 0xFEU);
}

static void test_feedback_and_errors(void)
{
  dm_motor_t motor;
  const uint8_t feedback[8] = {0xA4U, 0x80U, 0x00U, 0x80U, 0x08U, 0x00U, 55U, 66U};
  CHECK(dm_motor_init(&motor, DM_MOTOR_8009P, 0x04U) == HAL_OK);
  CHECK(dm_motor_decode_feedback(&motor, feedback, sizeof(feedback)) == HAL_OK);
  CHECK(motor.feedback.id == 4U && motor.feedback.error == 0xAU);
  CHECK(fabsf(motor.feedback.position) < 0.001f);
  CHECK(fabsf(motor.feedback.velocity) < 0.01f);
  CHECK(fabsf(motor.feedback.torque) < 0.01f);
  CHECK(motor.feedback.mos_temperature == 55U && motor.feedback.rotor_temperature == 66U);
  CHECK(dm_motor_decode_feedback(&motor, feedback, 7U) == HAL_ERROR);
  send_status = HAL_ERROR;
  CHECK(dm_motor_enable(&can1, &motor) == HAL_ERROR);
}

static void test_8009_current_equivalent_limit(void)
{
  dm_motor_t motor;
  dm_motor_limits_t limits;
  const float inputs[] = {-1000.0f,-36.1f,-36.0f,-2.0f,0.0f,2.0f,36.0f,36.1f,1000.0f};
  unsigned i;
  CHECK(dm_motor_init(&motor, DM_MOTOR_8009P, 4U) == HAL_OK);
  limits=motor.limits;
  limits.torque_min=-54.0f; limits.torque_max=54.0f;
  CHECK(dm_motor_set_limits(&motor,&limits)==HAL_OK);
  for(i=0;i<sizeof(inputs)/sizeof(inputs[0]);++i) {
    unsigned raw;
    float actual, expected=inputs[i];
    if(expected>36.0f)expected=36.0f;
    if(expected< -36.0f)expected=-36.0f;
    clear_frame();
    CHECK(dm_motor_mit_control(&can1,&motor,0,0,0,0,inputs[i])==HAL_OK);
    CHECK(send_count==1U);
    raw=((unsigned)(last_data[6]&15U)<<8)|last_data[7];
    actual=(float)raw*108.0f/4095.0f-54.0f;
    CHECK(actual>=-36.0f && actual<=36.0f);
    CHECK(fabsf(actual-expected)<0.027f);
  }
  /* An output ceiling must never rescale protocol mapping or feedback. */
  CHECK(motor.limits.torque_min==-54.0f && motor.limits.torque_max==54.0f);
}

static void test_4340_24v_current_equivalent_limit(void)
{
  dm_motor_t motor;
  dm_motor_limits_t limits;
  /* 8 A peak * 90% * nominal 3 Nm/A = 21.6 Nm. */
  const struct { float input, expected; } cases[] = {
    {-1000.0f,-21.6f}, {-21.7f,-21.6f}, {-21.6f,-21.6f},
    {-21.5f,-21.5f}, {-2.0f,-2.0f}, {0.0f,0.0f}, {2.0f,2.0f},
    {21.5f,21.5f}, {21.6f,21.6f}, {21.7f,21.6f}, {1000.0f,21.6f}
  };
  unsigned i;
  CHECK(dm_motor_init(&motor, DM_MOTOR_4340P, 0x22U)==HAL_OK);
  limits=motor.limits;
  limits.torque_min=-54.0f; limits.torque_max=54.0f;
  CHECK(dm_motor_set_limits(&motor,&limits)==HAL_OK);
  for(i=0;i<sizeof(cases)/sizeof(cases[0]);++i) {
    unsigned raw;
    float actual;
    clear_frame();
    CHECK(dm_motor_mit_control(&can1,&motor,0,0,0,0,cases[i].input)==HAL_OK);
    CHECK(send_count==1U);
    raw=((unsigned)(last_data[6]&15U)<<8)|last_data[7];
    actual=(float)raw*108.0f/4095.0f-54.0f;
    CHECK(actual>=-21.6f && actual<=21.6f);
    CHECK(fabsf(actual-cases[i].expected)<0.027f);
  }
  CHECK(motor.limits.torque_min==-54.0f && motor.limits.torque_max==54.0f);
  /* The existing, tighter +/-10 Nm mapping must continue to win. */
  CHECK(dm_motor_init(&motor, DM_MOTOR_4340P, 0x22U)==HAL_OK);
  clear_frame();
  CHECK(dm_motor_mit_control(&can1,&motor,0,0,0,0,1000.0f)==HAL_OK);
  CHECK((last_data[6]&15U)==15U && last_data[7]==255U);
  CHECK(dm_motor_mit_control(&can1,&motor,0,0,0,0,-1000.0f)==HAL_OK);
  CHECK((last_data[6]&15U)==0U && last_data[7]==0U);
}

int main(void)
{
  test_4340_24v_current_equivalent_limit();
  test_8009_current_equivalent_limit();
  test_models_and_conversion();
  test_mit_frame();
  test_other_commands();
  test_feedback_and_errors();
  printf("DM motor tests: %u failure(s)\n", failures);
  return failures ? 1 : 0;
}
