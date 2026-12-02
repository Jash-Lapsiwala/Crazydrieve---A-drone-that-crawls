"""Generate tagged synthetic runs and the full report set."""
from pathlib import Path
from drone_viz import config
from drone_viz.io.metadata import RunMetadata, save_metadata
from drone_viz.report import main as report_main
from drone_viz.synthetic import write_synthetic_flight

def main():
    raw_dir=config.DEFAULT_OUTPUT_DIR/"demo_raw"; files=[]
    specs=[("20261101_120000",3.9,1.9,0), ("20261101_123000",3.55,1.9,5), ("20261101_130000",3.25,1.9,10), ("20261102_120000",3.65,2.3,15)]
    for i,(stamp,v,p,tilt) in enumerate(specs):
        path=write_synthetic_flight(raw_dir/f"flight_{stamp}.xlsx",voltage_v=v,power_constant=p,seed=i)
        meta=RunMetadata(hardware_state="wheels_v2",battery_id=f"demo-{i+1}",notes="Synthetic demo only"); meta.rolling={"configuration":"demo wheels","tilt_angle_deg":tilt}; save_metadata(path,meta); files.append(str(path))
    report_main(files+["--out",str(config.DEFAULT_OUTPUT_DIR)]); print(f"Open: {config.DEFAULT_OUTPUT_DIR/'index.html'}")

if __name__=="__main__": main()
