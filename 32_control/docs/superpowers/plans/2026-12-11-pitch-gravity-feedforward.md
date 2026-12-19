# Pitch Gravity Lookup Feedforward Implementation Plan

**Goal:** Add a 10-degree gravity torque table to the existing pitch output, ready for future measured data.

**Architecture:** A separate pitch_gravity_ff.c/.h module owns 37 zero-initialized torque entries in Nm at -180..180 degrees and interpolates using measured absolute pitch in radians. The gimbal torque producer adds this term after converting PID output to Nm, before PITCH_TURN and the existing 4 Nm total clamp. No gravity term in RAW or calibration. The user authorized the table now and will request measurement later; no automatic calibration or assumed torque data.

**Tech Stack:** STM32F407, C99 host GCC, Keil ARMCC5, Python regression runner.

## Files

- Create USER/task/pitch_gravity_ff.h/.c: constants, editable volatile torque table, enable and gain, interpolation and diagnostic declaration/storage.
- Modify USER/task/gimbal_task.c: add gravity torque for GYRO/ENCONDE closed loops, expose last calculated PID/gravity/motor output, retain RAW/calibration behavior, motor direction and final total torque clamp.
- Modify MDK-ARM/U_RM_CM.uvprojx: register the new C module in task group.
- Create tests/test_pitch_gravity.c and tests/test_pitch_gravity.py: compile actual module and extracted existing torque producer; hardware-independent.
- Create docs/pitch-gravity-feedforward.md and outputs calibration table: angle/index/Nm mapping, zero placeholder meaning and future collection variables.

## Contract

- Grid: minimum -180 deg, maximum +180 deg, step 10 deg, 37 entries. Index18=0 deg, index19=+10 deg.
- Lookup angle is gimbal_pitch_motor.absolute_angle (INS_ROLL, nose-up positive), not target angle or encoder-relative angle; table Nm follows controller pitch torque sign before PITCH_TURN.
- Interpolate between adjacent entries, clamp at endpoints, return zero for disabled state or nonfinite input/table/gain/result. Gain defaults1, enable defaults1; all entries default0 so no unmeasured compensation is applied.
- GYRO/ENCONDE: torque_nm=PID_current*PITCH_SPEED_OUT_TO_TORQUE+gravity_nm, then existing direction mapping and GIMBAL_PITCH_MAX_TORQUE clipping. Calibration receives its existing raw Nm; RAW zero force stays0.
- Expose measured angle, PID Nm, gravity Nm, actual motor command Nm, active and saturated flags for future tuning. Runtime edits are RAM only; source entries are persistent defaults.

## Tasks

- [x] Write lookup tests: zero table, signed nodes, 5-degree interpolation, rad conversion, endpoints, enable/gain and invalid numeric inputs; observe failure before module implementation.
- [x] Implement minimal lookup module and run tests.
- [x] Write output integration fixtures with nonzero synthetic table (not shipped data): 7500 PID units=1 Nm, 5deg between 1/3Nm gives2Nm gravity and total3Nm; assert current angle selection, RAW/calibration bypass, clipping and both PITCH_TURN settings. Observe original torque producer fails before integration.
- [x] Add closed-loop integration, diagnostics and Keil project source registration; run focused tests and existing control/communication regressions.
- [x] Build firmware in Keil, review diff, export current HEX, table notes and tuning notes. Do not flash or move hardware. Preserve user edits and leave code uncommitted.

## Result

Lookup tests passed. Before integration, nonzero-fixture tests failed against the existing torque producer, then passed with gravity compensation integrated. All 13 regression groups passed. Keil ARMCC5 compiled the new module and torque producer with 0 errors and 0 warnings, linked and generated HEX. All 37 production entries remain unmeasured zeros; no hardware motion or calibration was performed.
