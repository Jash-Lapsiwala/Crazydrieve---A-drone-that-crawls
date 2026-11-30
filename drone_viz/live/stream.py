"""Non-blocking transport shared by radio, replay, simulation, and UI."""
from dataclasses import dataclass
import queue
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
