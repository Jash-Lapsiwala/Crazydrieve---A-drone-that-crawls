from dataclasses import replace
import hashlib
from pathlib import Path
import pandas as pd
import pytest

from drone_viz import config
from drone_viz.io import load_flight
from drone_viz.metrics import compute_metrics, hover_window, saturation_voltage
from drone_viz.synthetic import synthetic_table, write_synthetic_flight

def digest(p): return hashlib.sha256(Path(p).read_bytes()).hexdigest()

def test_loader_never_modifies_raw_and_cache(tmp_path):
    raw=write_synthetic_flight(tmp_path/"flight_20260101_120000.xlsx"); before=digest(raw)
    first=load_flight(raw,tmp_path/"out"); second=load_flight(raw,tmp_path/"out")
    assert digest(raw)==before and len(first.table)==len(second.table)>0

def test_empty_and_missing_columns(tmp_path):
    raw=tmp_path/"empty.xlsx"; pd.DataFrame().to_excel(raw,sheet_name="Flight",index=False)
    loaded=load_flight(raw,tmp_path/"out",False)
    assert loaded.table.empty and any("Missing required" in x for x in loaded.warnings)

def test_no_hover_and_kill(tmp_path):
    table=synthetic_table(); table["event"]=""; table.loc[2,"event"]="KILL SWITCH (test)"
    raw=tmp_path/"kill.xlsx"; table.to_excel(raw,sheet_name="Flight",index=False)
    flight=load_flight(raw,tmp_path/"out",False); metrics=compute_metrics(flight)
    assert hover_window(flight).empty and "kill_or_abort" in metrics["quality_flags"]

def test_hover_window_rule(tmp_path):
    table=synthetic_table(sample_hz=10); raw=tmp_path/"hover.xlsx"; table.to_excel(raw,sheet_name="Flight",index=False)
    hover=hover_window(load_flight(raw,tmp_path/"out",False))
    assert hover.host_time_s.min()==pytest.approx(3.0)
    assert hover.host_time_s.max()<7.0

def test_hand_computed_metrics(tmp_path):
    rows=pd.DataFrame({"timestamp_ms":[0,1000,2000,3000],"host_time_s":[0.,1.,2.,3.],"event":["takeoff","hovering","","landing"],"pm.vbat":[4.,3.,3.,3.],"pm.batteryLevel":[100,50,50,50],"stateEstimate.x":[0,0,1,2],"stateEstimate.y":[0,0,0,0],"stateEstimate.z":[0,1,1,0],"stateEstimate.roll":[0,1,-1,0],"stateEstimate.pitch":[0,0,0,0],"stateEstimate.yaw":[0,0,0,0],"range.zrange":[0,1000,1000,0],"controller.cmd_thrust":[0,.5,.5,0]})
    for i in range(1,5): rows[f"motor.m{i}"]=[0,32767.5,32767.5,0]
    raw=tmp_path/"small.xlsx"; rows.to_excel(raw,sheet_name="Flight",index=False)
    m=compute_metrics(load_flight(raw,tmp_path/"out",False))
    assert m["duration_s"]==3; assert m["hover_mean_duty_pct"]==pytest.approx(50); assert m["hover_power_proxy_v_duty"]==pytest.approx(1.5); assert m["voltage_sag_v"]==pytest.approx(1.0)
    assert m["motor_max_spread_pct"]==pytest.approx(0)

def test_each_motor_command_has_its_own_duty_percentage(tmp_path):
    rows=synthetic_table(sample_hz=10)
    expected={"motor.m1":25.0,"motor.m2":50.0,"motor.m3":75.0,"motor.m4":100.0}
    hover=(rows.host_time_s>=3.0)&(rows.host_time_s<7.0)
    for column,pct in expected.items():
        rows.loc[hover,column]=config.MOTOR_MAX*pct/100
    raw=tmp_path/"per_motor.xlsx"; rows.to_excel(raw,sheet_name="Flight",index=False)
    metrics=compute_metrics(load_flight(raw,tmp_path/"out",False))
    assert metrics["hover_motor_mean_duty_pct"]==pytest.approx(expected)
    assert metrics["hover_mean_duty_pct"]==pytest.approx(62.5)
    assert "motor_saturation" in metrics["quality_flags"]

def test_saturation_extrapolation():
    # duty = 2/V, so duty reaches one at 2 V
    p=pd.DataFrame({"loaded_voltage_v":[4.,3.,2.5],"mean_duty_fraction":[.5,2/3,.8]})
    assert saturation_voltage(p)==pytest.approx(2.0)
