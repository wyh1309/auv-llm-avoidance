#!/usr/bin/env python3
"""Print shared GATE-1 metrics for the committed T10 baseline records."""
import csv
import os
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[3]
if not (ROOT / "src" / "auv_control").is_dir():
    ROOT = Path(os.environ.get("AUV_WS_ROOT", "/home/yihan/auv_ws"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(ROOT / "src" / "auv_control" / "scripts"))
from t10_criteria import calculate_metrics  # noqa: E402


HERE = ROOT / "logs" / "t10_responses"
CASES = [
    ("depth", "depth/depth_step.odom.csv", "z", 0.2, -40.0),
    ("roll", "roll/roll_step.odom.csv", "roll", 0.1, 0.0),
    ("pitch", "pitch/pitch_step.odom.csv", "pitch", 0.1, 0.0),
    ("yaw", "yaw/yaw_step.odom.csv", "yaw", 0.1, 0.0),
]


def main():
    for axis, filename, field, amplitude, baseline in CASES:
        path = HERE / filename
        if not path.exists() and axis != "yaw":
            path = path.with_name(path.name.replace(".odom", ""))
        with path.open(newline="") as stream:
            source = list(csv.DictReader(stream))
        rows = [{"t": row["t"], axis: row[field]} for row in source]
        print(calculate_metrics(rows, axis, amplitude, baseline))


if __name__ == "__main__":
    main()
