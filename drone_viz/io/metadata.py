"""Metadata sidecars live away from immutable raw workbooks."""
from dataclasses import asdict, dataclass, field
import json
from pathlib import Path
from typing import Any

from drone_viz.config import DEFAULT_METADATA_DIR, HARDWARE_STATES


@dataclass
class RunMetadata:
    hardware_state: str = "other"
    battery_id: str = ""
    notes: str = ""
    controller: dict[str, Any] = field(default_factory=lambda: {
        "estimator": None, "lqr_gains_file": None, "trims": None, "fHover": None
    })
    rolling: dict[str, Any] = field(default_factory=lambda: {
        "configuration": None, "tilt_angle_deg": None
    })

    def validate(self) -> None:
        if self.hardware_state not in HARDWARE_STATES:
            raise ValueError(f"hardware_state must be one of: {', '.join(HARDWARE_STATES)}")


def sidecar_path(raw_path: Path | str, metadata_dir: Path | str = DEFAULT_METADATA_DIR) -> Path:
    raw = Path(raw_path)
    return Path(metadata_dir) / f"{raw.name}.meta.json"


def load_metadata(raw_path: Path | str, metadata_dir: Path | str = DEFAULT_METADATA_DIR) -> RunMetadata:
    path = sidecar_path(raw_path, metadata_dir)
    if not path.exists():
        return RunMetadata()
    data = json.loads(path.read_text(encoding="utf-8"))
    meta = RunMetadata(**data)
    meta.validate()
    return meta


def save_metadata(raw_path: Path | str, metadata: RunMetadata,
                  metadata_dir: Path | str = DEFAULT_METADATA_DIR) -> Path:
    metadata.validate()
    path = sidecar_path(raw_path, metadata_dir)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(asdict(metadata), indent=2) + "\n", encoding="utf-8")
    return path
