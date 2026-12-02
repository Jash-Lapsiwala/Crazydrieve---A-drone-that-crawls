"""CLI for building one or many reports."""
import argparse
from pathlib import Path
from drone_viz import config
from drone_viz.reporting import collect_runs, comparison_report, index_report, rolling_report, single_dashboard

def discover(items):
    found=[]
    for item in items:
        p=Path(item)
        found.extend(sorted(p.glob("flight_*.xlsx"))) if p.is_dir() else found.append(p)
    return list(dict.fromkeys(p.resolve() for p in found if p.suffix.lower()==".xlsx"))

def main(argv=None):
    p=argparse.ArgumentParser(); p.add_argument("inputs",nargs="+"); p.add_argument("--out",type=Path,default=config.DEFAULT_OUTPUT_DIR); p.add_argument("--metadata-dir",type=Path,default=config.DEFAULT_METADATA_DIR); p.add_argument("--png",action="store_true")
    a=p.parse_args(argv); files=discover(a.inputs)
    if not files: p.error("No .xlsx flight files found")
    for f in files: print(single_dashboard(f,a.out,a.png))
    runs=collect_runs(files,a.out,a.metadata_dir); print(comparison_report(runs,a.out)); print(rolling_report(runs,a.out)); print(index_report(runs,a.out))

if __name__=="__main__": main()
