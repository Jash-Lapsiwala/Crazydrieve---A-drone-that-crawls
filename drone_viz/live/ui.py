"""Read-only pyqtgraph UI. All update exceptions are logged and contained."""
import logging
import queue
from collections import deque
import numpy as np
from PyQt6 import QtCore, QtWidgets
import pyqtgraph as pg

from drone_viz import config

LOG = logging.getLogger(__name__)


class LiveWindow(QtWidgets.QMainWindow):
    def __init__(self, stream, history=None):
        super().__init__(); self.stream=stream; self.setWindowTitle("Crazyflie read-only live monitor")
        self.samples=deque(maxlen=5000); self.phase="waiting"; self.history=history
        root=QtWidgets.QWidget(); layout=QtWidgets.QVBoxLayout(root); self.setCentralWidget(root)
        self.status=QtWidgets.QLabel("Waiting for data — read-only monitor"); layout.addWidget(self.status)
        self.grid=pg.GraphicsLayoutWidget(); layout.addWidget(self.grid)
        titles=("Loaded voltage / power proxy","Motor duty (%)","Attitude (deg)","Position / z-range (m)")
        self.plots=[self.grid.addPlot(row=i,col=0,title=title) for i,title in enumerate(titles)]
        self.curves=[]
        self.curves.append([self.plots[0].plot(pen=pg.mkPen("#0072B2",width=2),name="voltage"),self.plots[0].plot(pen=pg.mkPen("#E69F00",width=2),name="proxy")])
        self.curves.append([self.plots[1].plot(pen=pg.mkPen(c,width=1)) for c in ("#0072B2","#E69F00","#009E73","#CC79A7","#000000")]); self.plots[1].addLine(y=100,pen=pg.mkPen("#D55E00",style=QtCore.Qt.PenStyle.DashLine))
        self.curves.append([self.plots[2].plot(pen=pg.mkPen(c)) for c in ("#0072B2","#E69F00","#009E73")])
        self.curves.append([self.plots[3].plot(pen=pg.mkPen(c)) for c in ("#0072B2","#E69F00","#009E73","#000000")])
        self.timer=QtCore.QTimer(self); self.timer.timeout.connect(self._safe_update); self.timer.start(50); self.resize(1100,850)

    def _safe_update(self):
        try: self._update()
        except Exception: LOG.exception("Live UI update failed; flight/logging thread is unaffected")

    def _update(self):
        for _ in range(200):
            try: msg=self.stream.queue.get_nowait()
            except queue.Empty: break
            if msg.get("kind")=="event": self.phase=msg["label"]
            elif msg.get("kind")=="sample": self.samples.append(msg)
        if not self.samples: return
        rows=[m["data"] for m in self.samples]; x=np.array([m["time_s"] for m in self.samples]); cutoff=x[-1]-config.LIVE_WINDOW_S; keep=x>=cutoff; x=x[keep]; rows=[r for r,k in zip(rows,keep) if k]
        arr=lambda key: np.array([float(r.get(key,np.nan)) if r.get(key) is not None else np.nan for r in rows])
        v=arr("pm.vbat"); motors=[arr(f"motor.m{i}")/65535*100 for i in range(1,5)]; mean=np.nanmean(motors,axis=0); proxy=v*mean/100
        self.curves[0][0].setData(x,v); self.curves[0][1].setData(x,proxy)
        for curve,y in zip(self.curves[1], motors+[mean]): curve.setData(x,y)
        for curve,key in zip(self.curves[2],("stateEstimate.roll","stateEstimate.pitch","stateEstimate.yaw")): curve.setData(x,arr(key))
        for curve,key in zip(self.curves[3],("stateEstimate.x","stateEstimate.y","stateEstimate.z","range.zrange")): curve.setData(x,arr(key)/(1000 if key=="range.zrange" else 1))
        headroom=100-float(mean[-1]); spread=max(float(m[-1]) for m in motors)-min(float(m[-1]) for m in motors)
        warnings=[]
        if headroom<config.LOW_HEADROOM_PCT or v[-1]<config.LOW_LOADED_VOLTAGE_V: warnings.append("LOW LOADED VOLTAGE / HEADROOM")
        if mean[-1]>=config.SATURATION_DUTY*100: warnings.append("MOTOR SATURATION")
        if spread>10: warnings.append("MOTOR IMBALANCE")
        if self.stream.stats.dropped: warnings.append(f"UI DROPPED {self.stream.stats.dropped} FRAMES")
        self.status.setText(f"Phase: {self.phase} | loaded V {v[-1]:.2f} | duty {mean[-1]:.1f}% | headroom {headroom:.1f}% | proxy {proxy[-1]:.2f} V·duty (not W) | {'; '.join(warnings)}")


def run_ui(stream, producer=None):
    app=QtWidgets.QApplication.instance() or QtWidgets.QApplication([]); window=LiveWindow(stream); window.show()
    if producer: producer.start()
    return app.exec()
