"""Tolerant, read-only loader for the single-sheet flight workbook format."""
from dataclasses import dataclass
import hashlib
import json
from pathlib import Path
import re

import pandas as pd

from drone_viz import config


@dataclass
class FlightData:
    path: Path
    table: pd.DataFrame
    events: pd.DataFrame
    segments: pd.DataFrame
    warnings: list[str]
    file_hash: str


def file_sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _parse_events(table: pd.DataFrame) -> pd.DataFrame:
    records = []
    for _, row in table.iterrows():
        text = str(row.get("event", "") or "").strip()
        if text and text.lower() != "nan":
            for label in (part.strip() for part in text.split(";") if part.strip()):
                records.append({"time_s": float(row["host_time_s"]), "label": label})
    return pd.DataFrame(records, columns=["time_s", "label"])


def _segments(table: pd.DataFrame, events: pd.DataFrame) -> pd.DataFrame:
    if table.empty:
        return pd.DataFrame(columns=["segment", "start_s", "end_s"])
    end = float(table["host_time_s"].max())
    markers = []
    patterns = (("takeoff", r"^takeoff"), ("hover", r"^hovering"),
                ("forward", r"moving forward"), ("landing", r"^landing"))
    for name, pattern in patterns:
        found = events[events["label"].str.contains(pattern, case=False, regex=True, na=False)]
        if not found.empty:
            markers.append((name, float(found.iloc[0]["time_s"])))
    markers.sort(key=lambda item: item[1])
    return pd.DataFrame([{"segment": name, "start_s": start,
                          "end_s": markers[i + 1][1] if i + 1 < len(markers) else end}
                         for i, (name, start) in enumerate(markers)],
                        columns=["segment", "start_s", "end_s"])


def load_flight(path: Path | str, output_dir: Path | str | None = config.DEFAULT_OUTPUT_DIR,
                use_cache: bool = True) -> FlightData:
    raw = Path(path).resolve()
    if not raw.is_file():
        raise FileNotFoundError(raw)
    digest = file_sha256(raw)
    cache_dir = Path(output_dir) / "cache" / digest if output_dir else None
    warnings: list[str] = []
    table = None
    if use_cache and cache_dir and (cache_dir / "table.pkl").exists():
        table = pd.read_pickle(cache_dir / "table.pkl")
    if table is None:
        try:
            table = pd.read_excel(raw, sheet_name="Flight", engine="openpyxl")
        except ValueError:
            table = pd.DataFrame()
            warnings.append("Workbook has no 'Flight' sheet or is empty")
        table.columns = [str(c).strip() for c in table.columns]
        for column in config.REQUIRED_COLUMNS:
            if column not in table:
                table[column] = "" if column == "event" else pd.NA
                warnings.append(f"Missing required column: {column}")
        for column in config.NUMERIC_COLUMNS:
            if column in table:
                table[column] = pd.to_numeric(table[column], errors="coerce")
        table["event"] = table["event"].fillna("").astype("string")
        table = table.dropna(subset=["host_time_s"]).sort_values("host_time_s").reset_index(drop=True)
        if cache_dir:
            cache_dir.mkdir(parents=True, exist_ok=True)
            table.to_pickle(cache_dir / "table.pkl")
            (cache_dir / "source.json").write_text(json.dumps({"source": str(raw), "sha256": digest}, indent=2), encoding="utf-8")
    events = _parse_events(table)
    segments = _segments(table, events)
    if events[events["label"].str.match(r"hovering", case=False, na=False)].empty:
        warnings.append("No hovering event; hover metrics are unavailable")
    return FlightData(raw, table, events, segments, warnings, digest)
