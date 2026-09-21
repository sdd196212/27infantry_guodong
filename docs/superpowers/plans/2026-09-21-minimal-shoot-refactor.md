# Minimal shoot refactor plan

Goal: Reduce shoot.c/shoot.h to the requested motor, safety and command behaviors while preserving the three public functions and motor directions.

Public interfaces preserved:

- `shoot_init(void)`
- `shoot_control_loop(void)`
- `Friction_Control_Loop(shoot_control_t *)`
- `shoot_control_t`, `fric_motor_t`, and existing `SHOOT_*` enum names used by callers/tests.

Behavior retained:

- CAN2 0x1FF sends right friction ID 0x205 in slot 1, left friction ID 0x206 in slot 2, trigger ID 0x207 in slot 3.
- Right friction target/current direction is positive; left friction target/current direction is negative.
- Trigger target direction is negative (`TRIGGER_SPEED=-4`).
- Friction speed PID and trigger speed PID.
- Trigger micro-switch gate.
- RC switch and keyboard Q/E commands, mouse fire edge and RC down fire command.
- Trigger blocked detection with automatic reverse after `BLOCK_TIME`.

Deleted behavior:

- Referee heat logic, gimbal stop coupling, old PWM friction macros, USB packet dependency, stability gate, ramp/speed trim, unused user mode, extra debug output and the old multi-state shooting transitions.

Implementation order:

- [x] Inventory external dependencies and preserve public signatures.
- [x] Add failing regression coverage for retained directions, Q/E, RC fire, micro-switch gate and blocked reverse.
- [x] Replace shoot.h with the minimal public data and constants.
- [x] Replace shoot.c with direct command handling, feedback/PID, micro-switch gate and blocked reverse.
- [x] Run host regression tests and CAN tests.
- [x] Build the full Keil project and inspect the source diff.
