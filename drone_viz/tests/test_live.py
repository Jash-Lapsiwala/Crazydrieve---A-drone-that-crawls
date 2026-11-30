import subprocess
import sys
from drone_viz.io import load_flight
from drone_viz.live.stream import BoundedStream, replay_messages, simulate_messages
from drone_viz.metrics import compute_metrics
from drone_viz.synthetic import write_synthetic_flight

def test_queue_overflow_never_blocks():
    stream=BoundedStream(maxsize=1)
    assert stream.offer(1) is True
    assert stream.offer(2) is False
    assert stream.stats.dropped==1

def test_replay_and_simulation_same_offline_table(tmp_path):
    stream=BoundedStream(maxsize=10000); table=simulate_messages(stream,sleep=False,seed=8)
    raw=write_synthetic_flight(tmp_path/"same.xlsx",dropout=True,seed=8)
    flight=load_flight(raw,tmp_path/"out",False)
    assert len(table)==len(flight.table)
    assert compute_metrics(flight)["hover_mean_duty_pct"] is not None

def test_headless_replay_smoke(tmp_path):
    raw=write_synthetic_flight(tmp_path/"flight.xlsx",duration_s=4)
    result=subprocess.run([sys.executable,"-m","drone_viz.live_fly","--replay",str(raw),"--headless"],capture_output=True,text=True,timeout=30)
    assert result.returncode==0, result.stderr
    assert "offered=" in result.stdout
