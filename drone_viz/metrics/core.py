"""Metrics use loaded voltage and label the voltage*duty quantity as a proxy."""
import math
import numpy as np
import pandas as pd

from drone_viz import config
from drone_viz.io.loader import FlightData

MOTORS = [f"motor.m{i}" for i in range(1, 5)]


def _mean_duty(table: pd.DataFrame) -> pd.Series:
    available = [c for c in MOTORS if c in table]
    return table[available].mean(axis=1) / config.MOTOR_MAX if available else pd.Series(np.nan, index=table.index)


def _per_motor_duty_pct(table: pd.DataFrame) -> pd.DataFrame:
    """Convert each firmware motor command independently to duty percent.

    ``motor.m*`` is a 0..65535 command, not a measured thrust signal. Keeping
    the four columns separate is important for alignment/imbalance diagnosis.
    """
    available = [c for c in MOTORS if c in table]
    return table[available].apply(pd.to_numeric, errors="coerce") / config.MOTOR_MAX * 100


def hover_window(flight: FlightData) -> pd.DataFrame:
    events = flight.events
    found = events[events["label"].str.match(r"hovering", case=False, na=False)]
    if found.empty:
        return flight.table.iloc[0:0].copy()
    event_t = float(found.iloc[0]["time_s"])
    later = events[events["time_s"] > event_t]
    end = min(event_t + config.HOVER_MAX_AFTER_EVENT_S,
              float(later.iloc[0]["time_s"]) if not later.empty else math.inf)
    table = flight.table[(flight.table["host_time_s"] >= event_t + config.HOVER_DELAY_S) &
                         (flight.table["host_time_s"] < end)].copy()
    table["mean_duty"] = _mean_duty(table)
    return table[table["mean_duty"] > config.MOTORS_ON_DUTY]


def _dominant_frequency(values: pd.Series, times: pd.Series) -> float | None:
    good = pd.DataFrame({"v": values, "t": times}).dropna()
    if len(good) < 8:
        return None
    dt = float(np.median(np.diff(good.t)))
    if dt <= 0:
        return None
    centered = good.v.to_numpy() - good.v.mean()
    power = np.abs(np.fft.rfft(centered)) ** 2
    freqs = np.fft.rfftfreq(len(centered), dt)
    if len(power) <= 1:
        return None
    return float(freqs[1 + np.argmax(power[1:])])


def saturation_voltage(points: pd.DataFrame) -> float | None:
    """Fit duty=a*(1/V)+b and solve for duty=1 for one hardware group."""
    clean = points[["loaded_voltage_v", "mean_duty_fraction"]].dropna()
    clean = clean[clean.loaded_voltage_v > 0]
    if len(clean) < 2 or clean.loaded_voltage_v.nunique() < 2:
        return None
    slope, intercept = np.polyfit(1.0 / clean.loaded_voltage_v, clean.mean_duty_fraction, 1)
    return float(slope / (1.0 - intercept)) if slope > 0 and intercept < 1 else None


def compute_metrics(flight: FlightData) -> dict:
    t = flight.table.copy()
    if t.empty:
        return {"duration_s": 0.0, "quality_flags": ["empty_file"] + flight.warnings}
    t["mean_duty"] = _mean_duty(t)
    t["power_proxy_v_duty"] = t["mean_duty"] * t.get("pm.vbat", np.nan)
    hover = hover_window(flight)
    if not hover.empty:
        hover["power_proxy_v_duty"] = hover.mean_duty * hover.get("pm.vbat", np.nan)
    motors_on = t[t.mean_duty > config.MOTORS_ON_DUTY]
    peak_i = t.mean_duty.idxmax() if t.mean_duty.notna().any() else None
    gaps = t.host_time_s.diff()
    flags = list(flight.warnings)
    if (gaps > config.LARGE_GAP_S).any(): flags.append("large_timestamp_gap")
    motor_fractions = _per_motor_duty_pct(t) / 100
    if (motor_fractions >= config.SATURATION_DUTY).any().any():
        flags.append("motor_saturation")
    if flight.events.label.str.contains("KILL|abort", case=False, regex=True, na=False).any(): flags.append("kill_or_abort")
    dt = t.host_time_s.diff().clip(lower=0).fillna(0)
    proxy_integral = float((t.power_proxy_v_duty * dt).sum())
    result = {
        "duration_s": float(t.host_time_s.max() - t.host_time_s.min()),
        "hover_loaded_voltage_v": float(hover["pm.vbat"].mean()) if "pm.vbat" in hover and not hover.empty else None,
        "hover_mean_duty_pct": float(100 * hover.mean_duty.mean()) if not hover.empty else None,
        "hover_power_proxy_v_duty": float(hover.power_proxy_v_duty.mean()) if not hover.empty else None,
        "hover_thrust_command": float(hover["controller.cmd_thrust"].mean()) if "controller.cmd_thrust" in hover and not hover.empty else None,
        "peak_duty_pct": float(100 * t.mean_duty.max()) if t.mean_duty.notna().any() else None,
        "loaded_voltage_at_peak_v": float(t.loc[peak_i, "pm.vbat"]) if peak_i is not None and "pm.vbat" in t and pd.notna(t.loc[peak_i, "pm.vbat"]) else None,
        "mean_headroom_pct": float(100 * (1 - hover.mean_duty.mean())) if not hover.empty else None,
        "minimum_headroom_pct": float(100 * (1 - t.mean_duty.max())) if t.mean_duty.notna().any() else None,
        "integrated_energy_proxy_v_duty_s": proxy_integral,
        "battery_level_pct_unreliable_under_load": float(motors_on["pm.batteryLevel"].mean()) if "pm.batteryLevel" in motors_on and not motors_on.empty else None,
        "quality_flags": sorted(set(flags)),
    }
    motor_pct = _per_motor_duty_pct(t)
    hover_motor_pct = _per_motor_duty_pct(hover)
    result["motor_mean_duty_pct"] = {
        c: float(motor_pct[c].mean()) for c in motor_pct if motor_pct[c].notna().any()
    }
    result["motor_peak_duty_pct"] = {
        c: float(motor_pct[c].max()) for c in motor_pct if motor_pct[c].notna().any()
    }
    result["hover_motor_mean_duty_pct"] = {
        c: float(hover_motor_pct[c].mean())
        for c in hover_motor_pct if hover_motor_pct[c].notna().any()
    }
    first_motor_time = float(motors_on.host_time_s.iloc[0]) if not motors_on.empty else math.inf
    pre = t[(t.host_time_s < first_motor_time) & (t.mean_duty <= config.MOTORS_ON_DUTY)]
    result["voltage_sag_v"] = (float(pre["pm.vbat"].tail(5).mean() - motors_on["pm.vbat"].head(25).mean())
                               if "pm.vbat" in t and not pre.empty and not motors_on.empty else None)
    available = [c for c in MOTORS if c in hover]
    if available and not hover.empty:
        means = hover[available].mean() / config.MOTOR_MAX * 100
        result["motor_imbalance_pct"] = {c: float(v - means.mean()) for c, v in means.items()}
        result["motor_max_spread_pct"] = float(means.max() - means.min())
    else:
        result["motor_imbalance_pct"], result["motor_max_spread_pct"] = {}, None
    for axis in ("roll", "pitch", "yaw"):
        col = f"stateEstimate.{axis}"
        result[f"hover_{axis}_std_deg"] = float(hover[col].std(ddof=0)) if col in hover and not hover.empty else None
        result[f"hover_{axis}_dominant_hz"] = _dominant_frequency(hover[col], hover.host_time_s) if col in hover and not hover.empty else None
    forward = flight.segments[flight.segments.segment == "forward"]
    leg = t.iloc[0:0]
    if not forward.empty:
        s = forward.iloc[0]
        leg = t[(t.host_time_s >= s.start_s) & (t.host_time_s <= s.end_s)]
    if len(leg) >= 2 and "stateEstimate.x" in leg:
        xyz = leg[[c for c in ("stateEstimate.x", "stateEstimate.y") if c in leg]].dropna()
        distance = float(np.sqrt((xyz.diff() ** 2).sum(axis=1)).sum()) if len(xyz) > 1 else 0.0
        displacement = float(abs(leg["stateEstimate.x"].iloc[-1] - leg["stateEstimate.x"].iloc[0]))
        duration = float(leg.host_time_s.iloc[-1] - leg.host_time_s.iloc[0])
        result.update(forward_distance_m=displacement, forward_path_distance_m=distance,
                      forward_speed_m_s=displacement / duration if duration > 0 else None,
                      energy_proxy_per_m=proxy_integral / displacement if displacement > 0 else None)
    else:
        result.update(forward_distance_m=None, forward_path_distance_m=None,
                      forward_speed_m_s=None, energy_proxy_per_m=None)
    if "stateEstimate.z" in t and "range.zrange" in t:
        result["zrange_z_rmse_m"] = float(np.sqrt(np.nanmean((t["stateEstimate.z"] - t["range.zrange"] / 1000) ** 2)))
    else: result["zrange_z_rmse_m"] = None
    if all(c in hover for c in ("stateEstimate.x", "stateEstimate.y")) and not hover.empty:
        result["hover_position_drift_m"] = float(np.hypot(hover["stateEstimate.x"].iloc[-1] - hover["stateEstimate.x"].iloc[0], hover["stateEstimate.y"].iloc[-1] - hover["stateEstimate.y"].iloc[0]))
    else: result["hover_position_drift_m"] = None
    return result
