# Supercap Plus design

Approved configuration: CAN1, standard data frames, default TX0x001/RX0x100, hold Shift for50W above the existing chassis budget, release to restore normal budget.

supercap.c owns feedback, protocol decoding, heartbeat scheduling, enable policy and boost eligibility. CAN_receive.c owns HAL transmit/receive routing. chassis_task.c calls service during startup waiting and every control cycle; RAW and remote loss suppress boost. chassis_power_control.c adds eligible extra watts to the existing buffered budget before the unchanged motor model limiter.

Referee limit goes unmodified into the one-byte protocol field when representable. Missing/stale status, zero or out-of-range limits disable the module; no fallback fabricated referee value. Device readiness gates extra motor budget, not the enable command. Reserved TX bytes are zero. RX and successful TX expire after100ms. A failed mailbox submission cancels boost. Buffer data must be valid for boost. All task snapshots exclude the CAN interrupt during copies.

Tests exercise real protocol/state logic and real CAN/power integration using only HAL/referee boundary adapters. Keil project must include the new C file. The existing model and EST UI remain estimates; decoded board measurements are diagnostics for future calibration, not an automatic model replacement.
