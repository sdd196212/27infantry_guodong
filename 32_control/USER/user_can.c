/**
 * @file user_can.c
 * @author {白秉鑫}-{bbx20010518@outlook.com}
 * @brief can总线初始化
 * @version 0.1
 * @date 2023-02-23
 *
 * @copyright Copyright (c) 2023
 *
 */
#include "user_can.h"

extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;
/**
 * @brief  can初始化
 * @param none
 * @return none
 */
void can_filter_init(void)
{
  CAN_FilterTypeDef can_filter_st = {0};
  /* Both HAL calls write the shared CAN1/CAN2 filter-bank split. */
  can_filter_st.SlaveStartFilterBank = 14;
  can_filter_st.FilterActivation = ENABLE;
  can_filter_st.FilterMode = CAN_FILTERMODE_IDMASK;
  can_filter_st.FilterScale = CAN_FILTERSCALE_32BIT;
  can_filter_st.FilterIdHigh = 0x0000;
  can_filter_st.FilterIdLow = 0x0000;
  can_filter_st.FilterMaskIdHigh = 0x0000;
  can_filter_st.FilterMaskIdLow = 0x0000;
  can_filter_st.FilterBank = 0;
  can_filter_st.FilterFIFOAssignment = CAN_RX_FIFO0;
  HAL_CAN_ConfigFilter(&hcan1, &can_filter_st);
  HAL_CAN_Start(&hcan1);
  HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);

  can_filter_st.SlaveStartFilterBank = 14;
  can_filter_st.FilterBank = 14;
  can2_debug.filter_status = HAL_CAN_ConfigFilter(&hcan2, &can_filter_st);
  can2_debug.start_status = HAL_CAN_Start(&hcan2);
  can2_debug.notification_status = HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING);
  can2_debug.init_done = 1U;
}

void can2_debug_sample(void)
{
  can2_debug.control_cycles++;
  can2_debug.control_tick = HAL_GetTick();
  can2_debug.hal_error = HAL_CAN_GetError(&hcan2);
  can2_debug.esr = hcan2.Instance->ESR;
  can2_debug.tsr = hcan2.Instance->TSR;
  can2_debug.free_mailboxes = HAL_CAN_GetTxMailboxesFreeLevel(&hcan2);
}
