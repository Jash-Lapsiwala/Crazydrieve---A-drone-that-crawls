"""Deterministic synthetic flights for demos, tests, and UI development."""
from pathlib import Path
import numpy as np
import pandas as pd


def synthetic_table(duration_s=18.0, sample_hz=50.0, voltage_v=3.55,
                    power_constant=1.9, imbalance=0.03, saturating=False,
                    dropout=False, seed=1) -> pd.DataFrame:
    rng = np.random.default_rng(seed)
    t = np.arange(0, duration_s, 1 / sample_hz)
    active = (t >= 1) & (t <= duration_s - 2)
    v = voltage_v - np.where(active, 0.52, 0) - 0.012 * t
    duty = np.where(active, power_constant / np.maximum(v, 0.1), 0)
    if saturating:
        duty += np.where(t > duration_s * .55, .25, 0)
    duty = np.clip(duty, 0, 1)
    events = np.full(len(t), "", dtype=object)
    for at, label in ((1, "takeoff"), (2, "hovering"), (7, "Moving Forward"),
                      (14, "landing"), (16, "landed")):
        events[np.argmin(abs(t - at))] = label
    offsets = np.array([-imbalance, 0, imbalance, 0])
    motors = np.clip(duty[:, None] + offsets + rng.normal(0, .004, (len(t), 4)), 0, 1)
    forward = np.clip((t - 7) / 7, 0, 1) * 2.5
    z = np.where(active, 1 + .02 * np.sin(2 * np.pi * .8 * t), 0)
    table = pd.DataFrame({
        "timestamp_ms": np.round(t * 1000), "host_time_s": t, "event": events,
        "stateEstimate.x": forward, "stateEstimate.y": .02 * np.sin(.4 * t),
        "stateEstimate.z": z, "stateEstimate.roll": 1.5 * np.sin(2*np.pi*2.2*t),
        "stateEstimate.pitch": 1.0 * np.sin(2*np.pi*1.7*t),
        "stateEstimate.yaw": .4 * np.sin(2*np.pi*.3*t), "pm.vbat": v,
        "pm.batteryLevel": np.clip((v - 3.0) * 100, 0, 100),
        "controller.cmd_thrust": np.where(active, .65, 0),
        "controller.cmd_roll": 0.0, "controller.cmd_pitch": 0.0,
        "controller.cmd_yaw": 0.0, "range.zrange": np.maximum(z * 1000 + rng.normal(0, 8, len(t)), 0),
    })
    for i in range(4): table[f"motor.m{i+1}"] = np.round(motors[:, i] * 65535)
    if dropout:
        table = table[~((table.host_time_s > 9) & (table.host_time_s < 9.4))]
    return table.reset_index(drop=True)


def write_synthetic_flight(path: Path | str, **kwargs) -> Path:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    synthetic_table(**kwargs).to_excel(path, sheet_name="Flight", index=False, engine="openpyxl")
    return path
