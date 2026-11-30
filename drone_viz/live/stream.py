"""Non-blocking transport shared by radio, replay, simulation, and UI."""
from dataclasses import dataclass
import queue
import threading
import time
from typing import Iterable
import pandas as pd

from drone_viz import config
from drone_viz.synthetic import synthetic_table


@dataclass
class StreamStats:
    offered: int = 0
    dropped: int = 0


class BoundedStream:
    def __init__(self, maxsize=config.LIVE_QUEUE_SIZE):
        self.queue = queue.Queue(maxsize=maxsize)
        self.stats = StreamStats()

    def offer(self, message) -> bool:
        """Never wait: a slow or failed UI cannot affect logging or flight."""
        self.stats.offered += 1
        try:
            self.queue.put_nowait(message)
            return True
        except queue.Full:
            self.stats.dropped += 1
            return False


class LiveSampleAssembler:
    """Merge asynchronous log blocks without ever waiting on the UI.

    The flight recorder writes one row per Pose sample and carries the newest
    values from slower blocks forward.  This class mirrors that convention for
    the live view.  The lock only protects a few dictionary operations between
    cflib callback threads; queue insertion remains non-blocking.
    """

    def __init__(self, sink: BoundedStream, clock_group="Pose"):
        self.sink = sink
        self.clock_group = clock_group
        self.latest = {}
        self._lock = threading.Lock()

    def offer_block(self, group: str, timestamp_ms: float, host_time_s: float,
                    data: dict) -> bool:
        with self._lock:
            self.latest.update(data)
            if group != self.clock_group:
                return True
            row = dict(self.latest)
        row["timestamp_ms"] = timestamp_ms
        row["host_time_s"] = host_time_s
        return self.sink.offer({"kind": "sample", "time_s": host_time_s, "data": row})


def table_messages(table: pd.DataFrame) -> Iterable[dict]:
    for row in table.to_dict("records"):
        event = str(row.pop("event", "") or "")
        yield {"kind": "sample", "time_s": float(row.get("host_time_s", 0)), "data": row}
        for label in (x.strip() for x in event.split(";") if x.strip()):
            yield {"kind": "event", "time_s": float(row.get("host_time_s", 0)), "label": label}


def replay_messages(table: pd.DataFrame, sink: BoundedStream, speed=1.0, sleep=True):
    previous = None
    for message in table_messages(table):
        now = message["time_s"]
        if sleep and previous is not None and speed > 0:
            time.sleep(max(0, now - previous) / speed)
        sink.offer(message)
        previous = now
    sink.offer({"kind": "end"})


def simulate_messages(sink: BoundedStream, speed=1.0, sleep=True, **kwargs):
    table = synthetic_table(dropout=True, **kwargs)
    replay_messages(table, sink, speed=speed, sleep=sleep)
    return table
