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


def _offer_log(stream, message, level="INFO", time_s=None):
    """Offer UI text without ever waiting for the display queue."""
    if stream is None:
        return
    payload={"kind":"log","message":message,"level":level}
    if time_s is not None:
        payload["time_s"]=time_s
    try:
        stream.offer(payload)
    except Exception:
        LOG.exception("Could not offer live status; flight thread continues")


def _controller_value(name, value, use_pid=False):
    """Override only the original LQR enable write when PID is requested."""
    if use_pid and name == "lqr.use":
        return "0"
    return value


def _skip_lqr_gains_for_pid(control):
    control.load_gains=lambda path=None: [[0.0]*12 for _ in range(4)]
    control.send_lqr_gains=lambda scf,gains: LOG.info("PID mode: skipped unused LQR gain upload")


def _configure_gain_source(control, requested=None):
    """Replace the author's absolute K.csv default with a portable source."""
    candidate=Path(requested).resolve() if requested else config.REPO_ROOT/"Quadcopter_Simulation_WSK"/"K.csv"
    if not candidate.is_file():
        raise FileNotFoundError(f"LQR gains not found: {candidate}. Pass --lqr-gains PATH")
    original_load=control.load_gains
    control.load_gains=lambda path=None: original_load(candidate if path is None else path)
    return candidate


def _install_set_param_compat(control):
    """Support the legacy cleanup spelling used by the existing flight file.

    The original route calls ``scf.cf.set_param(scf, name, value)`` after
    landing, while cflib exposes ``scf.cf.param.set_value(name, value)``.
    Install only the missing alias and leave existing implementations alone.
    """
    crazyflie_class=control.Crazyflie
    if hasattr(crazyflie_class,"set_param"):
        return
    def set_param(cf, sync_cf, name, value):
        cf.param.set_value(name,value)
    crazyflie_class.set_param=set_param


def _load_control():
    root=config.REPO_ROOT; script_dir=root/"cflib"
    for path in (str(root),str(script_dir)):
        if path not in sys.path: sys.path.insert(0,path)
    import cflib
    if Path(cflib.__file__).resolve().parent != script_dir.resolve():
        raise RuntimeError(f"Refusing hardware mode: expected vendored cflib at {script_dir}, got {cflib.__file__}")
    import cflib_control as control
    return control


def _run_original_once(control, kill, stream=None):
    """Run exactly one iteration of the original guarded flight loop."""
    _offer_log(stream,"Scanning for the configured Crazyflie URI")
    control.check_uri()
    kill.reset()
    kill.busy.set()
    try:
        _offer_log(stream,"Starting the original scripted route")
        control.main(kill)
        _offer_log(stream,"Original scripted route returned; recorder cleanup/save completed")
    except Exception:
        if kill.triggered.is_set():
            LOG.warning("Flight aborted by the kill switch")
            _offer_log(stream,"Flight aborted by the original kill switch","WARNING")
        else:
            LOG.exception("Original scripted flight failed")
            _offer_log(stream,"Original scripted flight failed; see terminal traceback","ERROR")
    finally:
        kill.busy.clear()


def _hardware(stream, use_pid=False, control=None, kill=None, gains_path=None,
              run_once=False):
    control=control or _load_control()
    _install_set_param_compat(control)
    if use_pid:
        # The original script loads a machine-specific K.csv even though PID
        # does not use those gains. Avoid that irrelevant file dependency.
        _skip_lqr_gains_for_pid(control)
        from cflib.crazyflie.param import Param
        original_set_value=Param.set_value
        def set_value(param, complete_name, value):
            selected=_controller_value(complete_name,value,True)
            if complete_name=="lqr.use":
                LOG.warning("PID mode: overriding original lqr.use=%s with lqr.use=0",value)
            return original_set_value(param,complete_name,selected)
        Param.set_value=set_value
        _offer_log(stream,"Controller selection: PID (forcing lqr.use=0)")
    else:
        gain_source=_configure_gain_source(control,gains_path)
        LOG.info("Using LQR gains from %s",gain_source)
        _offer_log(stream,f"Controller selection: LQR; gains {gain_source}")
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
    try:
        if run_once:
            _run_original_once(control,kill,stream)
        else:
            _offer_log(stream,"Starting the original repeated flight loop")
            control.fly_loop(kill)
    finally:
        stream.offer({"kind":"end"})


def main(argv=None):
    p=argparse.ArgumentParser(); mode=p.add_mutually_exclusive_group(); mode.add_argument("--replay",type=Path); mode.add_argument("--simulate",action="store_true"); p.add_argument("--speed",type=float,default=1.0); p.add_argument("--headless",action="store_true",help="Stream without opening a UI (tests)")
    p.add_argument("--hardware-state",choices=config.HARDWARE_STATES,default="other")
    p.add_argument("--history-folder",type=Path,help="Folder of prior raw workbooks (read-only)")
    p.add_argument("--metadata-dir",type=Path,default=config.DEFAULT_METADATA_DIR)
    p.add_argument("--history-count",type=int,default=5)
    p.add_argument("--pid",action="store_true",help="Run the original route but force lqr.use=0")
    p.add_argument("--lqr-gains",type=Path,help="Portable K.csv path for LQR mode")
    p.add_argument("--run-once",action="store_true",help="After terminal confirmation, run cflib_control.main() exactly once")
    p.add_argument("--ui-kill",action="store_true",help="Show a UI button that only triggers the original kill switch")
    a=p.parse_args(argv); logging.basicConfig(level=logging.INFO); stream=BoundedStream()
    kill=None
    if a.replay:
        table=load_flight(a.replay).table; producer=threading.Thread(target=replay_messages,args=(table,stream,a.speed,not a.headless),daemon=True)
    elif a.simulate:
        producer=threading.Thread(target=simulate_messages,args=(stream,a.speed,not a.headless),daemon=True)
    else:
        control=_load_control()
        control.crtp.init_drivers()
        kill=control.KillSwitch()
        kill.install()
        if a.run_once:
            try:
                input("PROPELLERS CLEAR. Press Enter to open the monitor and run the original scripted route (Ctrl+C cancels)... ")
            except (EOFError,KeyboardInterrupt):
                print("Cancelled before flight.")
                return 1
        producer=threading.Thread(target=_hardware,
                                  args=(stream,a.pid,control,kill,a.lqr_gains,a.run_once),
                                  daemon=False)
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
    return run_ui(stream,producer,history,kill if a.ui_kill else None,
                  close_on_end=a.run_once)

if __name__=="__main__": raise SystemExit(main())
