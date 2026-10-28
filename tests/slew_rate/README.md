# Slew rate limiter host tests

These tests compile the production `slew_rate_limiter.c` and check the logic ported from the
YAW_LQR project's torque slew limit:

- each update may change the output by at most `max_rate * dt` (100 Nm/s at 1 ms = 0.1 per step);
- the output reaches and then holds the target;
- decreasing targets are limited the same way;
- `max_rate <= 0` or `dt_s <= 0` disables the limit and passes the target through;
- `reset()` restarts the ramp from an arbitrary value;
- NaN/Inf targets keep the previous output instead of corrupting the limiter;
- a NULL limiter passes the target through.

From the repository root in PowerShell:

```powershell
& ./tests/slew_rate/run.ps1
```
