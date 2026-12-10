> SUPERSEDED FOR ANGLE SEMANTICS AND RX CRC ORDER: the user supplied the working
> Downloads/driver implementation after hardware testing. Current behavior uses
> relative yaw/pitch errors and accepts both CRC byte orders. See
> ../../jetson-feedforward.md (spec/plan text below is historical).

# Jetson gimbal feedforward design — 2026-12-10

Approved in chat: implement the previously proposed design. Scope is 32_control;
Jetson source under Downloads/.../src is the reference, not install/build.

## Wire contract
Commands are 22 bytes: A5, flags, yaw f32 at 2, yaw_vel f32 at 6,
pitch f32 at 10, pitch_vel f32 at 14, 0D 0A at 18, CRC at 20.
Feedback remains 16 bytes: 5A, flags, speed f32 at 2, yaw f32 at 6,
pitch f32 at 10, CRC at 14. Floats are IEEE754 little endian.
CRC reflects polynomial 0x8005 (0xA001), init FFFF, xorout FFFF, and
covers all bytes except the final two. CRC wire order is HIGH BYTE FIRST,
matching actual src/rm_serial_driver/src/crc.cpp despite its protocol comments.
Known check: ASCII 123456789 produces B4 C8.
Receiver retains stream synchronization, split/concatenated frame handling,
and rejects invalid tail, CRC, or any of the four nonfinite float values.
Expose received/calculated CRC alongside error counters for bench diagnosis.

## Control contract
Commands are absolute angles, rad, with velocities rad/s in the SAME frame
and sign as the attitude returned to Jetson. Pitch is nose-up positive.
Remove the obsolete relative-error interpretation and its per-frame vision PID.
Retain target velocity/acceleration limits and existing mechanical/lead limits.
Each motor carries an active flag and limited vision velocity feedforward.
Feedforward gains default to 1; speed and acceleration bounds default to the
existing auto-aim target bounds: yaw 3 rad/s, 30 rad/s2; pitch 1 rad/s, 10 rad/s2.
Pitch (and optional PID yaw) adds feedforward before the speed PID and bounds
the summed rate to the angle PID output bound. Outward feedforward is suppressed
at pitch mechanical limits and yaw target lead limits.
Yaw SMC accepts explicit reference velocity during auto-aim, uses it once as
dref instead of differentiating the angle command again, and derives ddref
from that limited velocity. Manual/follow modes retain their existing angle
reference differentiation. Reset SMC derivative history on reference-mode changes.
At zero angle error, nonzero velocity error must still produce SMC control.

## Lifecycle and verification
No fresh tracked frame, remote offline, switch exit, RAW/encoder mode, and
follow-test interception clear both motors' feedforward before control runs.
Preserve timeout 150 ms, startup/calibration priority, and right-up aiming gate.
Tests compile the real receiver and control functions. Cover actual Jetson C++
packet/CRC interoperability, literal vectors, all stream split points, corruption,
resynchronization, nonfinite velocities, absolute angle signs/wrapping,
PID feedforward, SMC explicit derivative/no double counting, limits and resets.
Run existing mode and waveform tests and the Keil firmware build. No flashing.
Hardware timing, IMU/vision odom alignment and tuning require on-robot validation;
previous unexplained runtime CRC faults are not declared solved by a host test.
