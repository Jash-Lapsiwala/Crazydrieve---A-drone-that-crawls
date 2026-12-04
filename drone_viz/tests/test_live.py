import subprocess
import sys
import queue
from pathlib import Path
import pandas as pd
import pytest
from drone_viz.io import load_flight
from drone_viz.io.loader import FlightData
from drone_viz.live.stream import (BoundedStream, LiveSampleAssembler,
                                   replay_messages, simulate_messages)
from drone_viz.live.history import load_history
from drone_viz.metrics import compute_metrics
from drone_viz.synthetic import write_synthetic_flight
from drone_viz.io.metadata import RunMetadata, save_metadata
from drone_viz.live_fly import (_configure_gain_source, _controller_value,
                                _hardware, _install_set_param_compat,
                                _load_control, _run_original_once,
                                _skip_lqr_gains_for_pid)

class FakeKill:
    def __init__(self):
        import threading
        self.reason=None; self.triggered=threading.Event(); self.busy=threading.Event()
    def trigger(self,reason): self.reason=reason
    def reset(self): self.triggered.clear()

def test_queue_overflow_never_blocks():
    stream=BoundedStream(maxsize=1)
    assert stream.offer(1) is True
    assert stream.offer(2) is False
    assert stream.stats.dropped==1

def test_pid_override_changes_only_lqr_enable():
    assert _controller_value("lqr.use","1",True)=="0"
    assert _controller_value("lqr.trimRoll","-0.5",True)=="-0.5"
    assert _controller_value("lqr.use","1",False)=="1"
    control=type("Control",(),{})()
    _skip_lqr_gains_for_pid(control)
    assert control.load_gains()==[[0.0]*12 for _ in range(4)]

def test_portable_lqr_gain_path(tmp_path):
    gains=tmp_path/"K.csv"; gains.write_text("portable",encoding="utf-8")
    class Control:
        @staticmethod
        def load_gains(path): return Path(path).read_text(encoding="utf-8")
    control=Control(); assert _configure_gain_source(control,gains)==gains.resolve()
    assert control.load_gains()=="portable"

def test_original_recorder_saves_raw_motor_commands(tmp_path):
    """The live wrapper must retain the original one-sheet Excel save path."""
    from openpyxl import load_workbook
    control=_load_control(); recorder=control.FlightRecorder()
    expected={"motor.m1":0,"motor.m2":16384,"motor.m3":32768,"motor.m4":65535}
    for name in recorder.rows:
        values=[expected.get(column,1) for column in recorder.columns[name]]
        recorder.rows[name].append([100,0.1]+values)
    recorder.events.append([0.1,"hovering"])
    output=tmp_path/"recorded.xlsx"; recorder.save(output)
    workbook=load_workbook(output,read_only=True,data_only=True)
    assert workbook.sheetnames==["Flight"]
    sheet=workbook["Flight"]
    headers=[cell.value for cell in next(sheet.iter_rows(min_row=1,max_row=1))]
    values=[cell.value for cell in next(sheet.iter_rows(min_row=2,max_row=2))]
    saved=dict(zip(headers,values))
    assert {key:saved[key] for key in expected}==expected
    assert saved["event"]=="hovering"
    workbook.close()

def test_run_once_calls_original_main_and_clears_busy():
    calls=[]
    control=type("Control",(),{
        "check_uri":staticmethod(lambda: calls.append("scan")),
        "main":staticmethod(lambda kill: calls.append("main")),
    })()
    kill=FakeKill(); _run_original_once(control,kill)
    assert calls==["scan","main"]
    assert not kill.busy.is_set()

def test_hardware_one_shot_tees_original_recorder_path(tmp_path):
    class Recorder:
        def __init__(self): self.t0=0
        def _make_callback(self,name):
            return lambda timestamp,data,logconf: None
        def mark(self,label): pass
    calls=[]
    class Control:
        class Crazyflie: pass
        FlightRecorder=Recorder
        CLOCK_GROUP="Pose"
        @staticmethod
        def load_gains(path): return Path(path).read_text(encoding="utf-8")
        @staticmethod
        def check_uri(): calls.append("scan")
        @staticmethod
        def main(kill):
            calls.append("original-main")
            recorder=Control.FlightRecorder()
            recorder._make_callback("Pose")(100,{"motor.m1":65535},None)
            recorder.mark("hovering")
    gains=tmp_path/"K.csv"; gains.write_text("gains",encoding="utf-8")
    stream=BoundedStream(maxsize=10); kill=FakeKill()
    _hardware(stream,control=Control,kill=kill,gains_path=gains,run_once=True)
    messages=[]
    while not stream.queue.empty(): messages.append(stream.queue.get_nowait())
    assert calls==["scan","original-main"]
    assert [message["kind"] for message in messages]==[
        "log","log","log","sample","event","log","end"]
    assert messages[3]["data"]["motor.m1"]==65535

def test_cleanup_parameter_compatibility_alias():
    writes=[]
    class Crazyflie: pass
    control=type("Control",(),{"Crazyflie":Crazyflie})
    _install_set_param_compat(control)
    cf=Crazyflie(); cf.param=type("Param",(),{
        "set_value":lambda self,name,value:writes.append((name,value))})()
    cf.set_param(object(),"supervisor.tmblChckEn",1)
    assert writes==[("supervisor.tmblChckEn",1)]

def test_ui_kill_calls_only_original_trigger(monkeypatch):
    monkeypatch.setenv("QT_QPA_PLATFORM","offscreen")
    from PyQt6 import QtWidgets
    from drone_viz.live.ui import LiveWindow
    app=QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    kill=FakeKill(); window=LiveWindow(BoundedStream(),kill=kill)
    window.findChild(QtWidgets.QPushButton,"killButton").click()
    assert kill.reason=="UI KILL button"
    window.close()

def test_ui_space_and_escape_call_original_kill_trigger(monkeypatch):
    monkeypatch.setenv("QT_QPA_PLATFORM","offscreen")
    from PyQt6 import QtGui, QtWidgets
    from drone_viz.live.ui import LiveWindow
    app=QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    kill=FakeKill(); window=LiveWindow(BoundedStream(),kill=kill)
    shortcuts={shortcut.key().toString():shortcut
               for shortcut in window.findChildren(QtGui.QShortcut)}
    assert {"Space","Esc"} <= shortcuts.keys()
    shortcuts["Space"].activated.emit()
    assert kill.reason=="UI Space key"
    shortcuts["Esc"].activated.emit()
    assert kill.reason=="UI Esc key"
    window.close()

def test_each_live_plot_has_a_trace_key(monkeypatch):
    monkeypatch.setenv("QT_QPA_PLATFORM","offscreen")
    from PyQt6 import QtWidgets
    from drone_viz.live.ui import LiveWindow
    app=QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    window=LiveWindow(BoundedStream())
    labels=[[label.text for _sample,label in legend.items]
            for legend in window.legends]
    assert labels==[
        ["Loaded voltage","Power proxy (not W)"],
        ["M1","M2","M3","M4","Mean duty","100% limit"],
        ["Roll","Pitch","Yaw"],
        ["X","Y","Estimated Z","Z-range"],
    ]
    window.close()

def test_ui_log_shows_recorder_states_and_wrapper_status(monkeypatch):
    monkeypatch.setenv("QT_QPA_PLATFORM","offscreen")
    from PyQt6 import QtWidgets
    from drone_viz.live.ui import LiveWindow
    app=QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    stream=BoundedStream(maxsize=10)
    stream.offer({"kind":"log","message":"Starting original route","level":"INFO"})
    stream.offer({"kind":"event","time_s":1.25,"label":"hovering"})
    window=LiveWindow(stream)
    window._update()
    text=window.findChild(QtWidgets.QPlainTextEdit,"flightLog").toPlainText()
    assert "Starting original route" in text
    assert "[   1.250 s] STATE  hovering" in text
    assert window.phase=="hovering"
    window.close()

def test_run_end_does_not_close_ui(monkeypatch):
    monkeypatch.setenv("QT_QPA_PLATFORM","offscreen")
    from PyQt6 import QtWidgets
    from drone_viz.live.ui import LiveWindow
    app=QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    stream=BoundedStream(maxsize=10)
    stream.offer({"kind":"end"})
    window=LiveWindow(stream)
    window.show()
    window._update()
    assert window.isVisible()
    assert "Run complete - monitor remains open" in window.status.text()
    assert "Ctrl+C in terminal to close" in window.status.text()
    assert "Flight worker finished" in window.flight_log.toPlainText()
    window.close()

def test_live_assembler_carries_blocks_forward_on_pose():
    stream=BoundedStream(maxsize=10); assembler=LiveSampleAssembler(stream)
    assembler.offer_block("Battery", 90, .09, {"pm.vbat": 3.7})
    assembler.offer_block("Motors", 95, .095, {"motor.m1": 123})
    assembler.offer_block("Pose", 100, .10, {"stateEstimate.x": 1.0})
    message=stream.queue.get_nowait()
    assert message["kind"]=="sample"
    assert message["data"]["pm.vbat"]==3.7
    assert message["data"]["motor.m1"]==123
    assert message["data"]["stateEstimate.x"]==1.0
    assert message["data"]["timestamp_ms"]==100

def test_replay_and_simulation_same_offline_table(tmp_path):
    stream=BoundedStream(maxsize=10000); table=simulate_messages(stream,sleep=False,seed=8)
    raw=write_synthetic_flight(tmp_path/"same.xlsx",dropout=True,seed=8)
    flight=load_flight(raw,tmp_path/"out",False)
    messages=[]
    while True:
        try: messages.append(stream.queue.get_nowait())
        except queue.Empty: break
    samples=pd.DataFrame([m["data"] for m in messages if m["kind"]=="sample"])
    events=pd.DataFrame([{"time_s":m["time_s"],"label":m["label"]}
                         for m in messages if m["kind"]=="event"])
    streamed=FlightData(raw, samples, events, flight.segments, [], "synthetic")
    offline=compute_metrics(flight); live=compute_metrics(streamed)
    assert len(table)==len(flight.table)==len(samples)
    for key in ("duration_s", "hover_loaded_voltage_v", "hover_mean_duty_pct",
                "hover_power_proxy_v_duty", "peak_duty_pct",
                "integrated_energy_proxy_v_duty_s", "forward_distance_m"):
        assert live[key] == pytest.approx(offline[key], nan_ok=True)

def test_headless_replay_smoke(tmp_path):
    raw=write_synthetic_flight(tmp_path/"flight.xlsx",duration_s=4)
    result=subprocess.run([sys.executable,"-m","drone_viz.live_fly","--replay",str(raw),"--headless"],capture_output=True,text=True,timeout=30)
    assert result.returncode==0, result.stderr
    assert "offered=" in result.stdout and "dropped=0" in result.stdout

def test_history_filters_hardware_state(tmp_path):
    raw=write_synthetic_flight(tmp_path/"flight_20260101_120000.xlsx")
    metadata=tmp_path/"metadata"
    save_metadata(raw,RunMetadata(hardware_state="wheels_v2"),metadata)
    assert len(load_history(tmp_path,"wheels_v2",metadata_dir=metadata))==1
    assert load_history(tmp_path,"stock_pre_nov9",metadata_dir=metadata)==[]
