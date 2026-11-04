#include <stdio.h>
#include "user_can.h"
volatile can2_debug_t can2_debug;
static CAN_TypeDef regs1, regs2;
CAN_HandleTypeDef hcan1 = {&regs1, 0}, hcan2 = {&regs2, 0};
static unsigned failures, calls;
#define CHECK(x) do { if (!(x)) { printf("FAIL %d: %s\n", __LINE__, #x); failures++; } } while (0)
int HAL_CAN_ConfigFilter(CAN_HandleTypeDef *can, CAN_FilterTypeDef *filter)
{
  CHECK(filter->SlaveStartFilterBank == 14U);
  CHECK(filter->FilterBank == (can == &hcan1 ? 0U : 14U));
  CHECK(filter->FilterFIFOAssignment == CAN_RX_FIFO0);
  CHECK(filter->FilterMode == CAN_FILTERMODE_IDMASK);
  CHECK(filter->FilterScale == CAN_FILTERSCALE_32BIT);
  CHECK(filter->FilterActivation == ENABLE);
  CHECK(filter->FilterIdHigh == 0U && filter->FilterIdLow == 0U);
  CHECK(filter->FilterMaskIdHigh == 0U && filter->FilterMaskIdLow == 0U);
  calls++;
  return HAL_OK;
}
int HAL_CAN_Start(CAN_HandleTypeDef *can) { (void)can; calls++; return HAL_OK; }
int HAL_CAN_ActivateNotification(CAN_HandleTypeDef *can, uint32_t flags)
{ (void)can; CHECK(flags == CAN_IT_RX_FIFO0_MSG_PENDING); calls++; return HAL_OK; }
uint32_t HAL_CAN_GetError(CAN_HandleTypeDef *can) { return can->ErrorCode; }
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *can) { (void)can; return 3U; }
uint32_t HAL_GetTick(void) { return 123U; }
int main(void)
{
  can_filter_init();
  CHECK(calls == 6U);
  CHECK(can2_debug.init_done == 1U);
  CHECK(can2_debug.filter_status == HAL_OK);
  CHECK(can2_debug.start_status == HAL_OK);
  CHECK(can2_debug.notification_status == HAL_OK);
  hcan2.ErrorCode = 0x20U;
  regs2.ESR = 0x123U;
  regs2.TSR = 0x456U;
  can2_debug_sample();
  CHECK(can2_debug.control_cycles == 1U && can2_debug.control_tick == 123U);
  CHECK(can2_debug.hal_error == 0x20U);
  CHECK(can2_debug.esr == 0x123U && can2_debug.tsr == 0x456U);
  CHECK(can2_debug.free_mailboxes == 3U);
  printf("CAN initialization tests: %u failure(s)\n", failures);
  return failures ? 1 : 0;
}
