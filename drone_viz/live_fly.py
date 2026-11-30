"""Safe live entry point: replay/simulate require no radio; hardware tees recorder callbacks."""
import argparse
import logging
from pathlib import Path
import queue
import sys
import threading
import time

from drone_viz import config
from drone_viz.io import load_flight
from drone_viz.live.stream import (BoundedStream, LiveSampleAssembler,
                                   replay_messages, simulate_messages)

LOG=logging.getLogger("drone_viz.live")


def _hardware(stream):
    root=config.REPO_ROOT; script_dir=root/"cflib"
    for path in (str(root),str(script_dir)):
        if path not in sys.path: sys.path.insert(0,path)
    import cflib
    if Path(cflib.__file__).resolve().parent != script_dir.resolve():
        raise RuntimeError(f"Refusing hardware mode: expected vendored cflib at {script_dir}, got {cflib.__file__}")
    import cflib_control as control
    Base=control.FlightRecorder
    assembler=LiveSampleAssembler(stream, clock_group=control.CLOCK_GROUP)
    class LiveFlightRecorder(Base):
        def _make_callback(self,name):
            original=super()._make_callback(name)
            def callback(timestamp,data,logconf):
                # Preserve the original logging callback exactly.  Live-view
                # failures are contained and can never propagate to cflib.
                original(timestamp,data,logconf)
                try:
                    assembler.offer_block(name, timestamp, time.time()-self.t0, dict(data))
                except Exception:
                    LOG.exception("Live tee failed; original recorder continues")
            return callback
        def mark(self,label):
            try: super().mark(label)
            finally:
                try: stream.offer({"kind":"event","time_s":time.time()-self.t0,"label":label})
                except Exception: LOG.exception("Live event tee failed")
    control.FlightRecorder=LiveFlightRecorder
    control.crtp.init_drivers(); kill=control.KillSwitch(); kill.install(); control.fly_loop(kill)


def main(argv=None):
    p=argparse.ArgumentParser(); mode=p.add_mutually_exclusive_group(); mode.add_argument("--replay",type=Path); mode.add_argument("--simulate",action="store_true"); p.add_argument("--speed",type=float,default=1.0); p.add_argument("--headless",action="store_true",help="Stream without opening a UI (tests)")
    p.add_argument("--hardware-state",choices=config.HARDWARE_STATES,default="other")
    p.add_argument("--history-folder",type=Path,help="Folder of prior raw workbooks (read-only)")
    p.add_argument("--metadata-dir",type=Path,default=config.DEFAULT_METADATA_DIR)
    p.add_argument("--history-count",type=int,default=5)
    a=p.parse_args(argv); logging.basicConfig(level=logging.INFO); stream=BoundedStream()
    if a.replay:
        table=load_flight(a.replay).table; producer=threading.Thread(target=replay_messages,args=(table,stream,a.speed,not a.headless),daemon=True)
    elif a.simulate:
        producer=threading.Thread(target=simulate_messages,args=(stream,a.speed,not a.headless),daemon=True)
    else:
        producer=threading.Thread(target=_hardware,args=(stream,),daemon=False)
    if a.headless:
        if not (a.replay or a.simulate):
            p.error("--headless is only supported with --replay or --simulate")
        producer.start(); consumed=0
        while producer.is_alive() or not stream.queue.empty():
            try:
                stream.queue.get(timeout=.1); consumed+=1
            except queue.Empty:
                pass
        producer.join()
        print(f"offered={stream.stats.offered} consumed={consumed} dropped={stream.stats.dropped}")
        return 0
    history=[]
    if a.history_folder:
        from drone_viz.live.history import load_history
        history=load_history(a.history_folder,a.hardware_state,a.history_count,a.metadata_dir)
    from drone_viz.live.ui import run_ui
    return run_ui(stream,producer,history)

if __name__=="__main__": raise SystemExit(main())
