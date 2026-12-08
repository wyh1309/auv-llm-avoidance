# T10c Velocity and Turning Checks

## Scope and Result

V and W are the previously accepted measurements in `logs/t10c_round_after_roll/`; they were not rerun. This round ran only Z in a new independent headless Gazebo process using `auv_underwater`, `spawn_z=-8.0 m`, runtime `desired_z=-8.0 m`, depth closed-loop control, `/odom.twist.linear` feedback, and no pseudo-DVL. The Z sequence commanded `vx=0.3 m/s, wz=0` for 15 s, then `vx=0, wz=0` for 20 s. No gains or `controller.yaml` values were changed.

| T10c criterion | Measurement | Window / definition | Result |
|---|---|---|---|
| vx steady error `<0.05 m/s` | V: mean `vx=0.30079 ± 0.00005 m/s`; error `0.00079 m/s` | V steady 25–30 s | PASS |
| vx settling time `<8 s` | V: `0.658 s` | V, ±0.006 m/s band | PASS |
| wz steady error `<0.05 rad/s` | W: mean `wz=0.29211 ± 0.04379 rad/s`; error `0.00789 rad/s` | W 5–35 s | PASS |
| Zero-command recovery | Z: final mean `|vx|=0.001013 m/s`; 2% band entered at `6.392 s` and held through the end | Z 0–20 s after zero; 2% band is `|vx|≤0.006 m/s` | PASS |
| `saturation_scale ≥0.9` | Minimum `1.00000` across V, W, and Z | Entire recorded runs | PASS |

**T10c is closed: all four original criteria pass** on the new plant after the roll-control change. The zero-command response crosses zero at `1.503 s` (`+0.000296` to `−0.000152 m/s`, approximately `0.001 m/s` scale); this is a return-to-zero crossing. The original criterion does not require monotonicity.

## Z Segment

| Quantity | Measured value |
|---|---:|
| Pre-zero `vx` mean, 10–15 s of the powered segment | `0.30160 m/s` |
| Zero-command final 5 s mean `|vx|` | `0.001013 m/s` (PASS, limit `<0.02 m/s`) |
| Sustained 2% band entry | `6.392 s` after zero; `|vx|≤0.006 m/s` through the final sample |
| First sign crossing | `1.503 s` after zero (`+0.000296` to `−0.000152 m/s`, approximately `0.001 m/s` scale) |
| Largest reverse speed | `−0.009455 m/s` (about 3 s after zero) |
| Largest 1 s-bin increase in mean `|vx|` | `0.003073 m/s`, from bin 1 to bin 2 |
| Saturation minimum | `1.0` |
| Depth range | `−8.00106` to `−7.99249 m` |

One-second mean `|vx|` by time after zero (descriptive only; strict monotonicity is not part of the original criterion):

| Interval (s) | Mean `|vx|` (m/s) | Interval (s) | Mean `|vx|` (m/s) |
|---:|---:|---:|---:|
| 0–1 | 0.105585 | 10–11 | 0.003139 |
| 1–2 | 0.005775 | 11–12 | 0.002645 |
| 2–3 | 0.008848 | 12–13 | 0.002241 |
| 3–4 | 0.009081 | 13–14 | 0.001911 |
| 4–5 | 0.007988 | 14–15 | 0.001619 |
| 5–6 | 0.006887 | 15–16 | 0.001376 |
| 6–7 | 0.005893 | 16–17 | 0.001165 |
| 7–8 | 0.005036 | 17–18 | 0.000987 |
| 8–9 | 0.004306 | 18–19 | 0.000836 |
| 9–10 | 0.003659 | 19–20 | 0.000711 |

The signed velocity crosses zero at 1.503 s and then returns toward zero from the negative side. The original criterion is convergence to zero, not monotonic convergence; the late mean and sustained 2% band demonstrate convergence rather than continued drift.

Raw Z data: [`z.csv`](../logs/t10c_zero_round/run3/Z/z.csv). Summary: [`summary.csv`](../logs/t10c_zero_round/run3/summary.csv). Launch log: [`launch.log`](../logs/t10c_zero_round/run3/Z/launch.log). The completed CSV has 2139 data rows (2140 lines); first `sim_t=1.223 s`; launch log contains its Gazebo process start PID `4352`. Every recorded numeric field was finite.

## V and W Evidence

| Segment | Mean ± standard deviation | Error / other metric | Saturation minimum | Source |
|---|---:|---:|---:|---|
| V, steady `vx` | `0.30079 ± 0.00005 m/s` | error `0.00079 m/s`; settling `0.658 s` | `1.0` | `logs/t10c_round_after_roll/V/v.csv` |
| W, `wz` window 5–35 s | `0.29211 ± 0.04379 rad/s` | error `0.00789 rad/s` | `1.0` | `logs/t10c_round_after_roll/W/w.csv` |

## Roll Burst: Handoff to T10d

These observations are recorded for T10d and are not T10c criteria. The W-segment roll bursts are bounded, once-per-turn excitation, not exponential divergence, and are excluded from T10c's four-criterion verdict.

| Observation | Measured comparison |
|---|---:|
| Burst 1 onset / peak heading | `161.9° / 227.9°` |
| Burst 2 onset / peak heading | `155.9° / 233.0°` |
| Burst amplitude ratio | `0.875` |
| Between-burst noise floor | `1.7e-3 rad/s` |
| Quiet → burst `|tau_x|` | `0.31 → 1.75` |
| Quiet → burst `|tau_y|` | `0.0006 → 1.08` |
| Quiet / burst `|tau_z|` | `0.36 / 0.30` |

In the reported burst interval, `|tau_z|` is lower (`0.30` versus `0.36`) while `|tau_x|` and `|tau_y|` are higher. This is recorded as an observation for T10d mechanism diagnosis, without assigning a cause here.

## Shutdown Anomaly

After the final Z sample was recorded, `depth_attitude_controller` exited with signal `-11` (segmentation fault) during shutdown. Sampling and CSV writing had completed, so this does not affect the measurements above. This is an unresolved software defect handed off for later investigation; it was not investigated in this T10c closeout.

## Run Integrity

The accepted V and W runs each used independent Gazebo launches; their logs contain distinct process-start PIDs and their CSVs contain 8702 and 11881 data rows, respectively. The Z run is also a separate launch (PID `4352`), started from its own simulation at `sim_t=1.223 s`, and its 2139-row CSV matches `rows + 1` including the header. No NaN was recorded. Two earlier Z-only launch attempts failed before measurement because the sandbox denied Gazebo/DDS resources; their logs are preserved under `logs/t10c_zero_round/Z/` and `run2/`, and are not used as data.
