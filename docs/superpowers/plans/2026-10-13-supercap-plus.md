# Supercap Plus integration

User-approved scope: CAN1, Plus default IDs, hold Shift for an extra50W above the existing budget, release to restore it.

- [x] Read manual and downloaded example; verify byte3 power is doubled and TX limit is referee limit.
- [x] Run failing protocol tests before implementing supercap.c/.h.
- [x] Implement heartbeat, feedback snapshot and conservative extra-budget eligibility.
- [x] Add failing CAN tests, then route standard DLC8 feedback and transmit on CAN1.
- [x] Add failing power test expecting158W from normal108W plus50W, then connect budget addition.
- [x] Call heartbeat during startup wait, RAW and closed-loop; gate Shift on remote online and non-RAW.
- [x] Register supercap.c in Keil and rebuild an isolated copy.
- [x] Run supercap, CAN, power, shoot, UI and referee regression suites.
- [x] Document configuration, Watch diagnostics and on-device validation limitations.
