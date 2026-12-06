"""Read-only pyqtgraph UI. All update exceptions are logged and contained."""
import logging
import queue
from collections import deque
import numpy as np
from PyQt6 import QtCore, QtGui, QtWidgets
import pyqtgraph as pg

from drone_viz import config

LOG = logging.getLogger(__name__)


class LiveWindow(QtWidgets.QMainWindow):
    def __init__(self, stream, history=None, kill=None):
        super().__init__(); self.stream=stream; self.setWindowTitle("Crazyflie read-only live monitor")
        self.samples=deque(maxlen=5000); self.phase="waiting"; self.history=history
        root=QtWidgets.QWidget(); layout=QtWidgets.QVBoxLayout(root); self.setCentralWidget(root)
        self.status=QtWidgets.QLabel("Waiting for data - read-only monitor"); layout.addWidget(self.status)
        layout.addWidget(QtWidgets.QLabel("Recorder states / terminal mirror"))
        self.flight_log=QtWidgets.QPlainTextEdit()
        self.flight_log.setObjectName("flightLog")
        self.flight_log.setReadOnly(True)
        self.flight_log.setMaximumBlockCount(500)
        self.flight_log.setMaximumHeight(150)
        self.flight_log.setPlaceholderText(
            "Recorder events and live-wrapper status will appear here. "
            "The original terminal remains authoritative."
        )
        self.flight_log.setStyleSheet("QPlainTextEdit { font-family: Consolas, monospace; }")
        layout.addWidget(self.flight_log)
        self.summary=QtWidgets.QLabel("Rolling summary: waiting for motor data"); layout.addWidget(self.summary)
        if kill is not None:
            button=QtWidgets.QPushButton("KILL MOTORS - EMERGENCY ONLY")
            button.setObjectName("killButton")
            button.setStyleSheet("QPushButton {background:#b00020;color:white;font-weight:bold;font-size:18px;padding:12px}")
            button.clicked.connect(lambda: self._safe_kill(kill,"UI KILL button"))
            layout.addWidget(button)
            self.kill_shortcuts=[]
            for key,reason in (("Space","UI Space key"),("Esc","UI Esc key")):
                shortcut=QtGui.QShortcut(QtGui.QKeySequence(key),self)
                shortcut.setContext(QtCore.Qt.ShortcutContext.WindowShortcut)
                shortcut.activated.connect(
                    lambda reason=reason: self._safe_kill(kill,reason))
                self.kill_shortcuts.append(shortcut)
        self.grid=pg.GraphicsLayoutWidget(); layout.addWidget(self.grid)
        titles=("Loaded voltage / power proxy","Motor duty (%)","Attitude (deg)","Position / z-range (m)")
        positions=((0,0),(0,1),(1,0),(1,1))
        self.plots=[self.grid.addPlot(row=row,col=col,title=title)
                    for title,(row,col) in zip(titles,positions)]
        self.legends=[plot.addLegend(offset=(10,10)) for plot in self.plots]
        for plot in self.plots: plot.setLabel("bottom", "Flight time", units="s")
        self.plots[0].setLabel("left", "Voltage / proxy", units="V")
        self.plots[1].setLabel("left", "Motor duty", units="%")
        self.plots[2].setLabel("left", "Attitude", units="deg")
        self.plots[3].setLabel("left", "Position / range", units="m")
        self.curves=[]
        self.curves.append([
            self.plots[0].plot(pen=pg.mkPen("#0072B2",width=2),name="Loaded voltage"),
            self.plots[0].plot(pen=pg.mkPen("#E69F00",width=2),name="Power proxy (not W)")])
        motor_colors=("#0072B2","#E69F00","#009E73","#CC79A7","#000000")
        motor_names=("M1","M2","M3","M4","Mean duty")
        self.curves.append([
            self.plots[1].plot(pen=pg.mkPen(color,width=1),name=name)
            for color,name in zip(motor_colors,motor_names)])
        saturation_line=self.plots[1].addLine(
            y=100,pen=pg.mkPen("#D55E00",style=QtCore.Qt.PenStyle.DashLine))
        self.legends[1].addItem(saturation_line,"100% limit")
        self.curves.append([
            self.plots[2].plot(pen=pg.mkPen(color),name=name)
            for color,name in zip(("#0072B2","#E69F00","#009E73"),
                                  ("Roll","Pitch","Yaw"))])
        self.curves.append([
            self.plots[3].plot(pen=pg.mkPen(color),name=name)
            for color,name in zip(("#0072B2","#E69F00","#009E73","#000000"),
                                  ("X","Y","Estimated Z","Z-range"))])
        self.timer=QtCore.QTimer(self); self.timer.timeout.connect(self._safe_update); self.timer.start(50); self.resize(1100,850)
        self.history_plot=None; self.current_point=None
        if history:
            dock=QtWidgets.QDockWidget("Same-hardware hover history",self)
            panel=QtWidgets.QWidget(); side=QtWidgets.QVBoxLayout(panel)
            side.addWidget(QtWidgets.QLabel("Prior runs (blue) vs current hover (orange)"))
            self.history_plot=pg.PlotWidget()
            self.history_plot.setLabel("bottom","Loaded voltage",units="V")
            self.history_plot.setLabel("left","Mean motor duty",units="%")
            self.history_plot.plot([p["loaded_voltage_v"] for p in history],
                                   [p["mean_duty_pct"] for p in history],
                                   pen=None,symbol="o",symbolBrush="#0072B2")
            self.current_point=self.history_plot.plot([],[],pen=None,symbol="star",
                                                       symbolSize=14,symbolBrush="#E69F00")
            side.addWidget(self.history_plot); dock.setWidget(panel)
            self.addDockWidget(QtCore.Qt.DockWidgetArea.RightDockWidgetArea,dock)

    def _safe_update(self):
        try: self._update()
        except Exception: LOG.exception("Live UI update failed; flight/logging thread is unaffected")

    def _safe_kill(self, kill, reason="UI KILL button"):
        try:
            kill.trigger(reason)
            self.status.setText("KILL SWITCH TRIGGERED FROM UI")
        except Exception:
            LOG.exception("UI kill request failed")

    def _append_flight_log(self, msg):
        """Render structured messages without capturing process-wide stdout."""
        kind=msg.get("kind")
        elapsed=msg.get("time_s")
        prefix=f"[{float(elapsed):8.3f} s]" if elapsed is not None else "[ system ]"
        if kind=="event":
            line=f"{prefix} STATE  {msg.get('label','')}"
        else:
            level=str(msg.get("level","INFO")).upper()
            line=f"{prefix} {level:<6} {msg.get('message','')}"
        self.flight_log.appendPlainText(line)

    def _update(self):
        for _ in range(200):
            try: msg=self.stream.queue.get_nowait()
            except queue.Empty: break
            if msg.get("kind")=="end":
                self._append_flight_log({"kind":"log","message":"Flight worker finished; review the log and terminal for the final outcome."})
                self.status.setText("Run complete - monitor remains open | Ctrl+C in terminal to close")
            elif msg.get("kind")=="event":
                self.phase=msg["label"]
                self._append_flight_log(msg)
            elif msg.get("kind")=="log":
                self._append_flight_log(msg)
            elif msg.get("kind")=="sample":
                msg["phase"]=self.phase
                self.samples.append(msg)
        if not self.samples: return
        rows=[m["data"] for m in self.samples]; x=np.array([m["time_s"] for m in self.samples]); cutoff=x[-1]-config.LIVE_WINDOW_S; keep=x>=cutoff; x=x[keep]; rows=[r for r,k in zip(rows,keep) if k]
        arr=lambda key: np.array([float(r.get(key,np.nan)) if r.get(key) is not None else np.nan for r in rows])
        v=arr("pm.vbat"); motors=[arr(f"motor.m{i}")/config.MOTOR_MAX*100 for i in range(1,5)]
        motor_matrix=np.vstack(motors); valid=np.isfinite(motor_matrix).sum(axis=0)
        mean=np.divide(np.nansum(motor_matrix,axis=0),valid,
                       out=np.full(len(x),np.nan),where=valid>0); proxy=v*mean/100
        self.curves[0][0].setData(x,v); self.curves[0][1].setData(x,proxy)
        for curve,y in zip(self.curves[1], motors+[mean]): curve.setData(x,y)
        for curve,key in zip(self.curves[2],("stateEstimate.roll","stateEstimate.pitch","stateEstimate.yaw")): curve.setData(x,arr(key))
        for curve,key in zip(self.curves[3],("stateEstimate.x","stateEstimate.y","stateEstimate.z","range.zrange")): curve.setData(x,arr(key)/(1000 if key=="range.zrange" else 1))
        headroom=100-float(mean[-1]); spread=max(float(m[-1]) for m in motors)-min(float(m[-1]) for m in motors)
        warnings=[]
        if headroom<config.LOW_HEADROOM_PCT or v[-1]<config.LOW_LOADED_VOLTAGE_V: warnings.append("LOW LOADED VOLTAGE / HEADROOM")
        if any(m[-1]>=config.SATURATION_DUTY*100 for m in motors): warnings.append("MOTOR SATURATION")
        if spread>10: warnings.append("MOTOR IMBALANCE")
        if self.stream.stats.dropped: warnings.append(f"UI DROPPED {self.stream.stats.dropped} FRAMES")
        if len(x)>1 and x[-1]-x[-2]>config.LARGE_GAP_S: warnings.append("LOG / RADIO GAP")
        self.status.setText(f"Phase: {self.phase} | loaded V {v[-1]:.2f} | duty {mean[-1]:.1f}% | headroom {headroom:.1f}% | proxy {proxy[-1]:.2f} V*duty (not W) | {'; '.join(warnings)}")
        on=mean>config.MOTORS_ON_DUTY*100
        hover=np.array([m.get("phase","").lower().startswith("hovering")
                        for m,k in zip(self.samples,keep) if k]) & on
        chosen=hover if hover.any() else on
        mean_v=float(np.nanmean(v[chosen])) if chosen.any() else float("nan")
        mean_duty=float(np.nanmean(mean[chosen])) if chosen.any() else float("nan")
        mean_proxy=float(np.nanmean(proxy[chosen])) if chosen.any() else float("nan")
        self.summary.setText(
            f"Rolling {'hover' if hover.any() else 'motors-on'} summary: "
            f"loaded V {mean_v:.2f} | mean duty {mean_duty:.1f}% | "
            f"mean headroom {100-mean_duty:.1f}% | proxy {mean_proxy:.2f} V*duty (not W)")
        if self.current_point is not None and hover.any():
            self.current_point.setData([mean_v],[mean_duty])


def run_ui(stream, producer=None, history=None, kill=None):
    app=QtWidgets.QApplication.instance() or QtWidgets.QApplication([]); window=LiveWindow(stream,history,kill); window.show()
    if producer: producer.start()
    try:
        return app.exec()
    except KeyboardInterrupt:
        window.close()
        return 0
