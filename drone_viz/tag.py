"""Create metadata sidecars individually or by filename date."""
import argparse
from dataclasses import asdict
from pathlib import Path
from drone_viz import config
from drone_viz.io.metadata import load_metadata, save_metadata

def main(argv=None):
    p=argparse.ArgumentParser(); p.add_argument("files",nargs="+"); p.add_argument("--metadata-dir",type=Path,default=config.DEFAULT_METADATA_DIR); p.add_argument("--hardware-state",choices=config.HARDWARE_STATES); p.add_argument("--battery-id"); p.add_argument("--notes"); p.add_argument("--date",help="Only files whose name contains YYYYMMDD"); p.add_argument("--configuration"); p.add_argument("--tilt-angle",type=float)
    a=p.parse_args(argv); candidates=[]
    for value in a.files:
        x=Path(value); candidates.extend(x.glob("flight_*.xlsx")) if x.is_dir() else candidates.append(x)
    for raw in candidates:
        if a.date and a.date not in raw.name: continue
        meta=load_metadata(raw,a.metadata_dir)
        if a.hardware_state: meta.hardware_state=a.hardware_state
        if a.battery_id is not None: meta.battery_id=a.battery_id
        if a.notes is not None: meta.notes=a.notes
        if a.configuration is not None: meta.rolling["configuration"]=a.configuration
        if a.tilt_angle is not None: meta.rolling["tilt_angle_deg"]=a.tilt_angle
        if not any((a.hardware_state,a.battery_id is not None,a.notes is not None,a.configuration is not None,a.tilt_angle is not None)):
            print(asdict(meta)); continue
        print(save_metadata(raw,meta,a.metadata_dir))

if __name__=="__main__": main()
