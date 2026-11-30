"""Read-only environment and import-path diagnostics."""
import argparse
import importlib
import importlib.metadata
from pathlib import Path
import sys
import tempfile

from drone_viz import config

EXPECTED={"numpy":"2.2.6","scipy":"1.15.3","PyQt6":"6.7.1","pyqtgraph":"0.14.0","openpyxl":"3.1.5","pandas":"2.2.3","plotly":"6.1.2","kaleido":"1.2.0","pytest":"8.3.5","cflib":"0.1.34"}

def line(ok,name,detail,fix=""):
    print(f"{'PASS' if ok else 'FAIL'} {name}: {detail}" + (f" | FIX: {fix}" if not ok else ""))

def main(argv=None):
    p=argparse.ArgumentParser(); p.add_argument("--sample",type=Path); a=p.parse_args(argv)
    py=(sys.version_info.major,sys.version_info.minor); line(py==(3,12),"Python",sys.version.split()[0],"Install 64-bit Python 3.12 and recreate drone_viz/.venv")
    for package,want in EXPECTED.items():
        try: got=importlib.metadata.version(package); line(got==want,package,got,f"Run .\\drone_viz\\setup.ps1 (expected {want})")
        except importlib.metadata.PackageNotFoundError: line(False,package,"not installed","Run .\\drone_viz\\setup.ps1")
    try:
        module=importlib.import_module("cflib"); expected=(config.REPO_ROOT/"cflib").resolve(); got=Path(module.__file__).resolve().parent
        line(got==expected,"cflib import",str(got),f"Launch from repo root; vendored copy must be {expected}")
    except Exception as exc: line(False,"cflib import",repr(exc),"Launch from the repository root")
    try:
        import usb.core
        radio=usb.core.find(idVendor=0x1915,idProduct=0x7777)
        line(radio is not None,"Crazyradio USB","visible" if radio else "not found","Connect Crazyradio PA and install the libusb-win32 driver; offline work is unaffected")
    except Exception as exc: line(False,"Crazyradio USB",f"check unavailable: {exc}","Install pyusb/libusb-package or skip for offline analysis")
    for name,path in (("output",config.DEFAULT_OUTPUT_DIR),("metadata",config.DEFAULT_METADATA_DIR)):
        try:
            path.mkdir(parents=True,exist_ok=True); probe=path/".doctor_write_test"; probe.write_text("ok"); probe.unlink(); line(True,f"{name} folder",str(path))
        except Exception as exc: line(False,f"{name} folder",repr(exc),f"Grant write access to {path}")
    if a.sample:
        try:
            from drone_viz.io import load_flight
            rows=len(load_flight(a.sample).table); line(True,"sample flight",f"loaded {rows} rows")
        except Exception as exc: line(False,"sample flight",repr(exc),"Pass a valid flight_*.xlsx with a Flight sheet")
    else: print("SKIP sample flight: pass --sample path\\to\\flight.xlsx")

if __name__=="__main__": main()
