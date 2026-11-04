# CAN initialization host test

Run `./tests/can_init/run.ps1` from the repository root in PowerShell.

Compiles production `user_can.c` with HAL stubs. Verifies both filter configurations
set the shared CAN1/CAN2 bank split to 14, use banks 0/14 and accept all IDs into FIFO0.
GCC pattern initialization makes an omitted initialization reproducibly fail.
Also checks CAN2 initialization diagnostics and register/error/mailbox snapshots.
This does not exercise physical CAN timing or hardware reception.
