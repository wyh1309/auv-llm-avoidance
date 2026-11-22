#!/usr/bin/env python3
"""Shared GATE-1 metric calculation for T10 response CSV files."""
from __future__ import annotations

from typing import Iterable, Mapping


CRITERIA = {
    "depth": {"band": 0.05, "overshoot_limit": 0.10, "settling_limit": 8.0},
    "roll": {"band": 0.0174532925, "overshoot_limit": 0.15, "settling_limit": 6.0},
    "pitch": {"band": 0.0174532925, "overshoot_limit": 0.15, "settling_limit": 6.0},
    "yaw": {"band": 0.034906585, "overshoot_limit": 0.20, "settling_limit": 8.0},
}


def calculate_metrics(rows: Iterable[Mapping[str, float]], axis: str, amplitude: float,
                      baseline: float, step_time: float = 5.0,
                      duration: float | None = None,
                      saturation_values: Iterable[float] | None = None) -> dict:
    """Calculate all four GATE-1 metrics from odom rows and saturation values.

    Rows must contain ``t`` and the axis measurement.  ``saturation_scale`` is
    optional so the same function can be used with older odom-only records.
    """
    if axis not in CRITERIA:
        raise ValueError(f"unknown axis: {axis}")
    rows = [{key: float(value) for key, value in row.items() if value != ""}
            for row in rows]
    if not rows:
        raise ValueError("empty response")
    target = baseline + amplitude
    band = CRITERIA[axis]["band"]
    over_limit = CRITERIA[axis]["overshoot_limit"]
    settle_limit = CRITERIA[axis]["settling_limit"]
    end_time = max(row["t"] for row in rows) if duration is None else duration
    pre = [row[axis] for row in rows if 0.5 <= row["t"] < step_time - 0.2]
    steady = [row[axis] for row in rows if end_time - 2.0 <= row["t"] <= end_time]
    post_rows = [row for row in rows if row["t"] >= step_time]
    if not pre or not steady or not post_rows:
        raise ValueError(f"{axis}: insufficient pre/steady/post samples")
    initial = sum(pre) / len(pre)
    steady_error = sum(steady) / len(steady) - target
    sign = 1.0 if amplitude >= 0.0 else -1.0
    peak_row = max(post_rows, key=lambda row: sign * row[axis])
    peak_value = peak_row[axis]
    peak_time_after_step = peak_row["t"] - step_time
    travel = abs(target - initial)
    overshoot_fraction = (max(0.0, sign * (peak_value - target)) /
                          travel if travel > 0.0 else 0.0)

    last_out = None
    for row in reversed(rows):
        if row["t"] < step_time:
            break
        if abs(row[axis] - target) > band:
            last_out = row["t"] - step_time
            break
    if last_out is None:
        settling_time = (0.0 if any(abs(row[axis] - target) <= band for row in post_rows)
                         else None)
    else:
        settling_time = last_out

    saturation = list(saturation_values) if saturation_values is not None else [
        row["saturation_scale"] for row in rows if "saturation_scale" in row]
    saturation_min = min(saturation) if saturation else None
    saturation_mean = sum(saturation) / len(saturation) if saturation else None
    ok_steady = abs(steady_error) < band
    ok_over = overshoot_fraction < over_limit
    ok_settle = settling_time is not None and settling_time < settle_limit
    ok_saturation = saturation_min is not None and saturation_min >= 0.9
    return {
        "axis": axis,
        "steady_error": steady_error,
        "overshoot_fraction": overshoot_fraction,
        "peak_value": peak_value,
        "peak_time_after_step": peak_time_after_step,
        "settling_time": settling_time,
        "saturation_min": saturation_min,
        "saturation_mean": saturation_mean,
        "steady_error_ok": ok_steady,
        "overshoot_ok": ok_over,
        "settling_ok": ok_settle,
        "saturation_ok": ok_saturation,
        "verdict": "PASS" if all((ok_steady, ok_over, ok_settle, ok_saturation)) else "FAIL",
    }
