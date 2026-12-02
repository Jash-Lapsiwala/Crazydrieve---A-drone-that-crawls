# Suggested future logging (not implemented)

These are proposals for the humans to review. Adding variables changes the raw schema and can consume radio bandwidth, so this toolkit does not alter `LOG_GROUPS`.

- Record the firmware `lqr` log group (`cmd_thrust`, `cmd_roll`, `cmd_pitch`, `cmd_yaw`) to distinguish the custom controller from similarly named generic controller outputs.
- Record gyro and accelerometer signals to diagnose oscillation beyond attitude estimates.
- Record estimator selection, state/variance, and deck/range-fusion state.
- Review available `pm.*` battery/charging variables and motor-related signals for the installed firmware.
- Record active `lqr.use`, `lqr.fHover`, `lqr.S`, trims, and a gain-set identifier at run start.

Crazyflie log blocks have a **26-byte payload limit**. Split additions into independent blocks and validate every block on the actual firmware. More blocks can increase radio traffic and dropouts. Any experiment should first be bench-tested with **propellers removed** and must preserve the existing blocks.
