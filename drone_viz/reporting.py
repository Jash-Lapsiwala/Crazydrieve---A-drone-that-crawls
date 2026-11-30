"""Plotly reports: interactive HTML first, optional static PNG via Kaleido."""
from datetime import datetime
import html
import json
from pathlib import Path
from typing import Iterable

import numpy as np
import pandas as pd
import plotly.graph_objects as go
from plotly.subplots import make_subplots

from drone_viz import config
from drone_viz.io import load_flight, load_metadata
from drone_viz.metrics import compute_metrics, hover_window, saturation_voltage

COLORS = ["#0072B2", "#E69F00", "#009E73", "#CC79A7", "#56B4E9", "#D55E00"]


def _name(path: Path, meta) -> str:
    match = __import__("re").search(r"(20\d{6})[_-]?(\d{6})?", path.stem)
    date = datetime.strptime(match.group(1), "%Y%m%d").strftime("%b %d") if match else path.stem
    return f"{config.HARDWARE_STATES.get(meta.hardware_state, meta.hardware_state)}, {date}"


def _event_lines(fig, events, rows):
    for _, event in events.iterrows():
        for row in range(1, rows + 1):
            suffix = "" if row == 1 else str(row)
            fig.add_shape(type="line", x0=event.time_s, x1=event.time_s, y0=0, y1=1,
                          xref=f"x{suffix}", yref=f"y{suffix} domain",
                          line=dict(width=1, dash="dot", color="#777"))
        fig.add_annotation(x=event.time_s, y=1, yref="paper", text=event.label,
                           textangle=-45, showarrow=False, font_size=9)


def single_dashboard(raw_path, output_dir=config.DEFAULT_OUTPUT_DIR, png=False) -> Path:
    flight = load_flight(raw_path, output_dir)
    metrics = compute_metrics(flight)
    t = flight.table.copy()
    motors = [c for c in [f"motor.m{i}" for i in range(1,5)] if c in t]
    for c in motors: t[c + "_pct"] = t[c] / config.MOTOR_MAX * 100
    t["mean_duty_pct"] = t[[c+"_pct" for c in motors]].mean(axis=1) if motors else np.nan
    rows = 6
    fig = make_subplots(rows=rows, cols=1, shared_xaxes=True, vertical_spacing=.025,
                        subplot_titles=("Loaded battery voltage", "Motor duty and headroom", "Controller commands",
                                        "Attitude and commanded attitude", "Position and z-range", "Metrics"),
                        specs=[[{}],[{}],[{}],[{}],[{}],[{"type":"table"}]])
    x = t.host_time_s
    if "pm.vbat" in t: fig.add_trace(go.Scatter(x=x,y=t["pm.vbat"],name="Loaded voltage",line_color=COLORS[0]),row=1,col=1)
    for i,c in enumerate(motors): fig.add_trace(go.Scatter(x=x,y=t[c+"_pct"],name=f"M{i+1}",line_color=COLORS[i]),row=2,col=1)
    fig.add_trace(go.Scatter(x=x,y=t.mean_duty_pct,name="Mean duty",line=dict(color="#000",width=2)),row=2,col=1)
    fig.add_hline(y=100,line_dash="dash",line_color="#D55E00",row=2,col=1)
    for c in ("controller.cmd_thrust","controller.cmd_roll","controller.cmd_pitch","controller.cmd_yaw"):
        if c in t: fig.add_trace(go.Scatter(x=x,y=t[c],name=c.split(".")[-1]),row=3,col=1)
    for axis,color in zip(("roll","pitch","yaw"), COLORS):
        c=f"stateEstimate.{axis}"; cmd=f"controller.cmd_{axis}"
        if c in t: fig.add_trace(go.Scatter(x=x,y=t[c],name=axis,line_color=color),row=4,col=1)
        if cmd in t: fig.add_trace(go.Scatter(x=x,y=t[cmd],name=f"commanded {axis}",line=dict(color=color,dash="dot")),row=4,col=1)
    for axis,color in zip(("x","y","z"), COLORS):
        c=f"stateEstimate.{axis}"
        if c in t: fig.add_trace(go.Scatter(x=x,y=t[c],name=axis,line_color=color),row=5,col=1)
    if "range.zrange" in t: fig.add_trace(go.Scatter(x=x,y=t["range.zrange"]/1000,name="z-range",line=dict(color="#000",dash="dot")),row=5,col=1)
    shown = [(k, v) for k,v in metrics.items() if k != "motor_imbalance_pct"]
    fig.add_trace(go.Table(header=dict(values=["Metric","Value"]), cells=dict(values=[[k for k,_ in shown],[json.dumps(v) if isinstance(v,(list,dict)) else v for _,v in shown]])),row=6,col=1)
    _event_lines(fig, flight.events, 5)
    fig.update_yaxes(title_text="V (loaded)",row=1,col=1); fig.update_yaxes(title_text="Duty (%)",row=2,col=1)
    fig.update_yaxes(title_text="Controller units",row=3,col=1); fig.update_yaxes(title_text="Angle (deg)",row=4,col=1)
    fig.update_yaxes(title_text="Position (m)",row=5,col=1); fig.update_xaxes(title_text="Time (s)",row=5,col=1)
    fig.update_layout(height=1500,title=f"Flight dashboard — {flight.path.name}<br><sup>Power proxy = mean motor duty × loaded voltage; relative proxy, not watts.</sup>",template="plotly_white")
    out = Path(output_dir) / "flights" / f"{flight.path.stem}.html"; out.parent.mkdir(parents=True,exist_ok=True)
    fig.write_html(out,include_plotlyjs=True,full_html=True)
    if png: fig.write_image(out.with_suffix(".png"),width=1400,height=1800,scale=1)
    return out


def collect_runs(paths: Iterable[Path | str], output_dir=config.DEFAULT_OUTPUT_DIR,
                 metadata_dir=config.DEFAULT_METADATA_DIR) -> pd.DataFrame:
    rows=[]
    for path in paths:
        flight=load_flight(path,output_dir); meta=load_metadata(path,metadata_dir); m=compute_metrics(flight)
        rows.append({"path":str(Path(path).resolve()),"file":Path(path).name,"label":_name(Path(path),meta),
                     "hardware_state":meta.hardware_state,"hardware_name":config.HARDWARE_STATES[meta.hardware_state],
                     "battery_id":meta.battery_id,"tilt_angle_deg":meta.rolling.get("tilt_angle_deg"),
                     "rolling_configuration":meta.rolling.get("configuration"),**m})
    return pd.DataFrame(rows)


def comparison_report(runs: pd.DataFrame, output_dir=config.DEFAULT_OUTPUT_DIR) -> Path:
    fig=make_subplots(rows=5,cols=1,vertical_spacing=.06,subplot_titles=("Hover duty vs loaded voltage","Power proxy vs loaded voltage","Headroom vs voltage","Motor imbalance trend","Energy proxy per metre"))
    for j,(hardware,g) in enumerate(runs.groupby("hardware_state")):
        name=config.HARDWARE_STATES.get(hardware,hardware); color=COLORS[j%len(COLORS)]
        fig.add_trace(go.Scatter(x=g.hover_loaded_voltage_v,y=g.hover_mean_duty_pct,mode="markers",text=g.label,name=name,marker_color=color),row=1,col=1)
        fig.add_trace(go.Scatter(x=g.hover_loaded_voltage_v,y=g.hover_power_proxy_v_duty,mode="markers",text=g.label,name=name,showlegend=False,marker_color=color),row=2,col=1)
        fig.add_trace(go.Scatter(x=g.hover_loaded_voltage_v,y=g.mean_headroom_pct,mode="markers",text=g.label,name=name,showlegend=False,marker_color=color),row=3,col=1)
        sat=saturation_voltage(g.rename(columns={"hover_loaded_voltage_v":"loaded_voltage_v","hover_mean_duty_pct":"mean_duty_fraction"}).assign(mean_duty_fraction=g.hover_mean_duty_pct/100))
        if sat: fig.add_vline(x=sat,line_dash="dot",line_color=color,row=3,col=1,annotation_text=f"{name}: {sat:.2f} V")
        fig.add_trace(go.Scatter(x=g.label,y=g.motor_max_spread_pct,mode="lines+markers",name=name,showlegend=False,marker_color=color),row=4,col=1)
        fig.add_trace(go.Bar(x=g.label,y=g.energy_proxy_per_m,name=name,showlegend=False,marker_color=color),row=5,col=1)
    for row,y in enumerate(("Duty (%)","V·duty (relative; not W)","Headroom (%)","Max spread (%)","V·duty·s/m (relative)"),1): fig.update_yaxes(title_text=y,row=row,col=1)
    for row in (1,2,3): fig.update_xaxes(title_text="Loaded voltage (V)",row=row,col=1)
    fig.update_layout(height=1350,template="plotly_white",title="Multi-flight comparison (hover uses 1 s after hovering to next event or +5 s; motors on only)")
    out=Path(output_dir)/"comparison.html"; out.parent.mkdir(parents=True,exist_ok=True); fig.write_html(out,include_plotlyjs=True); return out


def rolling_report(runs: pd.DataFrame, output_dir=config.DEFAULT_OUTPUT_DIR, export_lookup=True) -> Path:
    tagged=runs.dropna(subset=["tilt_angle_deg","rolling_configuration","hover_loaded_voltage_v"]).copy()
    if not tagged.empty:
        tagged["voltage_bin"]=pd.cut(tagged.hover_loaded_voltage_v,[-np.inf,3.2,3.6,np.inf],labels=["low","mid","full"])
    fig=make_subplots(rows=2,cols=1,subplot_titles=("Energy proxy per metre vs tilt angle","Headroom vs tilt angle"))
    for j,(key,g) in enumerate(tagged.groupby(["voltage_bin","rolling_configuration"],observed=True)):
        label=f"{key[0]} — {key[1]}"; color=COLORS[j%len(COLORS)]
        fig.add_trace(go.Scatter(x=g.tilt_angle_deg,y=g.energy_proxy_per_m,mode="markers+lines",name=label,marker_color=color),row=1,col=1)
        fig.add_trace(go.Scatter(x=g.tilt_angle_deg,y=g.mean_headroom_pct,mode="markers+lines",name=label,showlegend=False,marker_color=color),row=2,col=1)
    fig.update_xaxes(title_text="Tilt angle (deg)",row=1,col=1); fig.update_xaxes(title_text="Tilt angle (deg)",row=2,col=1)
    fig.update_yaxes(title_text="V·duty·s/m (relative; not joules)",row=1,col=1); fig.update_yaxes(title_text="Headroom (%)",row=2,col=1)
    fig.update_layout(height=800,template="plotly_white",title="Rolling study — add rolling tags to populate")
    out=Path(output_dir)/"rolling_study.html"; out.parent.mkdir(parents=True,exist_ok=True); fig.write_html(out,include_plotlyjs=True)
    if export_lookup and not tagged.empty:
        best=tagged.loc[tagged.groupby("voltage_bin",observed=True).energy_proxy_per_m.idxmin(),["voltage_bin","rolling_configuration","tilt_angle_deg","energy_proxy_per_m","mean_headroom_pct","hardware_name"]]
        best.to_csv(Path(output_dir)/"rolling_lookup.csv",index=False)
    return out


def index_report(runs: pd.DataFrame, output_dir=config.DEFAULT_OUTPUT_DIR) -> Path:
    view=runs.copy(); view["dashboard"]=view.file.map(lambda f:f'<a href="flights/{html.escape(Path(f).stem)}.html">open</a>')
    cols=[c for c in ("dashboard","file","label","hardware_name","battery_id","hover_loaded_voltage_v","hover_mean_duty_pct","mean_headroom_pct","energy_proxy_per_m","quality_flags") if c in view]
    table=view[cols].to_html(index=False,escape=False,table_id="runs")
    page=f'''<!doctype html><meta charset="utf-8"><title>Drone flight index</title><style>body{{font-family:system-ui;margin:2rem}}table{{border-collapse:collapse;width:100%}}th,td{{padding:.5rem;border:1px solid #ccc}}th{{cursor:pointer;background:#eee}}input{{margin-bottom:1rem;padding:.5rem;width:24rem}}</style><h1>Flight report index</h1><p>Power proxy values are relative, not watts. Battery percentage is unreliable under load.</p><input id="q" placeholder="Filter runs"><div>{table}</div><script>q.oninput=()=>{{for(const r of document.querySelectorAll('#runs tbody tr'))r.style.display=r.innerText.toLowerCase().includes(q.value.toLowerCase())?'':'none'}};document.querySelectorAll('th').forEach((h,i)=>h.onclick=()=>{{const b=h.closest('table').tBodies[0];[...b.rows].sort((a,c)=>a.cells[i].innerText.localeCompare(c.cells[i].innerText,undefined,{{numeric:true}})).forEach(r=>b.appendChild(r))}})</script>'''
    out=Path(output_dir)/"index.html"; out.parent.mkdir(parents=True,exist_ok=True); out.write_text(page,encoding="utf-8"); return out
