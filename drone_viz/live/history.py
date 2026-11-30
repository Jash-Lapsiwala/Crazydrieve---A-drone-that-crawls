"""Read-only selection of prior hover points for the live side panel."""
from pathlib import Path

from drone_viz import config
from drone_viz.io import load_flight
from drone_viz.io.metadata import load_metadata
from drone_viz.metrics import compute_metrics


def load_history(folder: Path | str, hardware_state: str, count: int = 5,
                 metadata_dir: Path | str = config.DEFAULT_METADATA_DIR) -> list[dict]:
    """Return newest usable hover points for one hardware state.

    Broken or incomplete workbooks are skipped so history can never prevent the
    live monitor from starting. Raw files are opened by the standard read-only
    loader and are never changed.
    """
    points = []
    for raw in sorted(Path(folder).glob("flight_*.xlsx"), reverse=True):
        try:
            metadata = load_metadata(raw, metadata_dir)
            if metadata.hardware_state != hardware_state:
                continue
            metrics = compute_metrics(load_flight(raw))
            voltage = metrics.get("hover_loaded_voltage_v")
            duty = metrics.get("hover_mean_duty_pct")
            if voltage is not None and duty is not None:
                points.append({"label": raw.stem, "loaded_voltage_v": voltage,
                               "mean_duty_pct": duty})
        except Exception:
            continue
        if len(points) >= max(0, count):
            break
    return points
