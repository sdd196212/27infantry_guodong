# DM pitch host tests

These tests compile the production `dm_gimbal_pitch.c` and `dm_motor.c` against a minimal HAL
stub. They verify that:

- the first torque call sends the enable command (`0xFC`) once, followed by a MIT frame whose
  position/velocity/Kp/Kd fields are zero and whose torque field encodes the requested Nm value
  (±0.8 Nm is used by the gimbal calibration);
- later torque calls only send MIT frames, so closed-loop control can call it every cycle, and
  `dm_gimbal_pitch_disable()` sends `0xFD` once;
- 8-byte MIT feedback is converted to the 0..8191 `ecd` used by the existing gimbal calibration
  (`2π/8192`) plus `speed_rpm` and MOS temperature;
- a motor error code clears the enabled flag so the next torque call re-enables the motor;
- short feedback frames are rejected without corrupting the stored measurement.

The stubs only cover `stm32f4xx_hal.h`, `CAN_receive.h` and `gimbal_task.h`; the CAN frames are
captured by the test, so bus timing and arbitration are not covered.

From the repository root in PowerShell:

```powershell
& ./tests/dm_pitch/run.ps1
```

CAN routing for the `CAN2/0x22` feedback frame is covered separately by `tests/can`.
