"""One place for analysis conventions and warning thresholds."""
from pathlib import Path

PACKAGE_DIR = Path(__file__).resolve().parent
REPO_ROOT = PACKAGE_DIR.parent
DEFAULT_OUTPUT_DIR = PACKAGE_DIR / "out"
DEFAULT_METADATA_DIR = PACKAGE_DIR / "metadata"

HARDWARE_STATES = {
    "stock_pre_nov9": "Stock Crazyflie (before Nov 9)",
    "upgraded_no_wheels": "Upgraded motors, no wheels",
    "wheels_v1": "Wheeled system, first iteration",
    "wheels_v2": "Wheeled system, second iteration",
    "other": "Other / describe in notes",
}

HOVER_DELAY_S = 1.0
HOVER_MAX_AFTER_EVENT_S = 5.0
MOTORS_ON_DUTY = 0.01
MOTOR_MAX = 65535.0
SATURATION_DUTY = 0.98
LARGE_GAP_S = 0.10
LOW_HEADROOM_PCT = 10.0
LOW_LOADED_VOLTAGE_V = 2.5
LIVE_QUEUE_SIZE = 512
LIVE_WINDOW_S = 15.0

REQUIRED_COLUMNS = ("timestamp_ms", "host_time_s", "event")
NUMERIC_COLUMNS = (
    "timestamp_ms", "host_time_s", "stateEstimate.x", "stateEstimate.y",
    "stateEstimate.z", "stateEstimate.roll", "stateEstimate.pitch",
    "stateEstimate.yaw", "pm.vbat", "pm.batteryLevel", "motor.m1",
    "motor.m2", "motor.m3", "motor.m4", "controller.cmd_thrust",
    "controller.cmd_roll", "controller.cmd_pitch", "controller.cmd_yaw",
    "range.zrange",
)
