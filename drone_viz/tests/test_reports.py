from drone_viz.io.metadata import RunMetadata, save_metadata
from drone_viz.reporting import collect_runs, rolling_report, single_dashboard
from drone_viz.synthetic import write_synthetic_flight

def test_reports_and_rolling_lookup(tmp_path):
    files=[]; metadata=tmp_path/"meta"; out=tmp_path/"out"
    for i,tilt in enumerate((0,10,20)):
        raw=write_synthetic_flight(tmp_path/f"flight_2026010{i+1}_120000.xlsx",voltage_v=3.8-i*.3,seed=i)
        meta=RunMetadata(hardware_state="wheels_v2"); meta.rolling={"configuration":"wheels A","tilt_angle_deg":tilt}; save_metadata(raw,meta,metadata); files.append(raw)
    assert single_dashboard(files[0],out,png=True).exists()
    assert (out/"flights"/f"{files[0].stem}.png").exists()
    runs=collect_runs(files,out,metadata); assert rolling_report(runs,out).exists(); assert (out/"rolling_lookup.csv").exists()
