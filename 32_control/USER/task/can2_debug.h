#ifndef CAN2_DEBUG_H
#define CAN2_DEBUG_H
#include <stdint.h>

/* Keil Watch snapshot. Queued TX means HAL accepted a mailbox, not motor ACK. */
typedef struct {
  uint32_t init_done, filter_status, start_status, notification_status;
  uint32_t control_cycles, control_tick;
  uint32_t pitch_control_calls, tx_attempts, tx_queued, tx_failed;
  uint32_t enable_queued, last_tx_status, last_tx_kind;
  uint32_t raw_rx_count, raw_rx_id, raw_rx_ide, raw_rx_dlc;
  uint8_t raw_rx_data[8];
  uint32_t master_rx_count;
  uint8_t master_rx_data[8];
  uint32_t feedback_count, feedback_rejected, feedback_tick, motor_state;
  uint32_t hal_error, esr, tsr, free_mailboxes;
} can2_debug_t;

extern volatile can2_debug_t can2_debug;
#endif
