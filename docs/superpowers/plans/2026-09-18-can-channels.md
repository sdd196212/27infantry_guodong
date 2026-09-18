# CAN channel redistribution implementation plan

Goal: CAN1 carries chassis motors and yaw; CAN2 carries pitch, friction motors and trigger, with all CAN IDs unchanged.

Architecture: Keep task interfaces and feedback mapping. Split CAN_cmd_gimbal into two 0x2FF messages, with yaw in bytes 0-1 on CAN1 and pitch in bytes 2-3 on CAN2. Clear unused slots and ignore the reserved rev argument. Send the existing friction/trigger payload on CAN2. Preserve the existing six-byte gimbal DLC.

Tech stack: STM32F407 HAL, Keil ARMCC 5, native GCC tests with a HAL boundary stub.

- [x] Create tests/can/test_can.c and tests/can/stubs/user_c.h. Compile the real CAN_receive.c and execute tests that check bus, frame ID, DLC, signed payload, unused slots, stop commands and feedback at the existing IDs.
- [x] Confirm old code fails for missing CAN1 yaw and friction sent on CAN1.
- [x] Modify 32_control/USER/task/CAN_receive.h: replace GIMBAL_CAN with YAW_CAN=hcan1 and PITCH_CAN=hcan2; add FRICTION_CAN=hcan2.
- [x] Modify CAN_receive.c: split gimbal payloads, set unused bytes to zero, route friction through FRICTION_CAN. Keep ID enum and other motor data untouched.
- [x] Run GCC tests; build a disposable copy using Keil so existing generated artifacts are preserved.
- [x] Inspect the final diff and record verification results. No hardware flashing.
