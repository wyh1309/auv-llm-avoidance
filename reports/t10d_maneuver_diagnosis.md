# T10d Roll-Burst Diagnosis

## Reproduction

Three independent serial headless Gazebo processes were run in `auv_underwater`, each with `spawn_z=-8.0 m` and runtime `desired_z=-8.0 m`. The command was:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ROS_LOG_DIR=/tmp/ros-log python3 src/auv_control/scripts/measure_t10c.py \
  --burst-diagnosis A --out logs/t10d_burst_diag/A
```

The B and C runs used the same command with the corresponding case and output directory. B/C changed only runtime `roll.kd` to 1.5/2.5; A used the configured `kd=0.746`. No `controller.yaml` or default gains were changed. `vx=0.3 m/s` and each run lasted 40 simulation seconds. The capture includes body-frame p/q from `/controller_state`, odometry, commanded/applied roll torque, and a trailing 0.5 s RMS series for p and q.

Burst onset is defined here as the first trailing 0.5 s `rms|p| >= 0.05 rad/s`. Exponential growth is fitted over the following 2 s. Dominant frequency is estimated from p zero crossings after onset. The exported `burst_rms.csv` contains the full sliding-window RMS sequence; raw CSVs retain all samples for alternate thresholds/windows.

## Results

| Run | `wz` command | runtime `kd_roll` | onset (s) | growth (s^-1) | e-fold (s) | dominant p frequency (Hz) | peak `|p|` (rad/s) | peak `|q|` (rad/s) | saturation min | Gazebo PID | first sim time |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| A | 0.0 | 0.746 | not reached | n/a | n/a | n/a | 0.01039 | 0.12869 | 1.0 | 6112 | 0.749 s |
| B | 0.3 | 1.5 | 8.343 s | +1.533 | 0.652 | 0.789 | 2.80455 | 2.65818 | 1.0 | 6305 | 1.288 s |
| C | 0.3 | 2.5 | 7.656 s | +1.269 | 0.788 | 0.896 | 3.01485 | 2.11774 | 1.0 | 6506 | 1.067 s |

The no-turn A run did not show the roll burst: peak `|p|` remained `0.01039 rad/s`, and its 0.5 s RMS never crossed the stated onset threshold. This contrasts with B/C and the existing M1 baseline (`kd=0.746`, `wz=0.3`): M1 had peak `|p|=1.42091 rad/s`, with burst-sector RMS concentrated around headings 180–270 degrees. Its raw record is [M1 CSV](../logs/t10d_maneuver/M1/m1.csv); A's full RMS sequence is [A RMS CSV](../logs/t10d_burst_diag/A/burst_rms.csv).

Increasing roll derivative gain did not reduce the measured peak: B to C increased peak `|p|` by about 7.5%, from 2.80455 to 3.01485 rad/s. Both runs crossed the onset threshold near 8 s, had positive fitted growth, and approached large-amplitude oscillation. The fitted growth rate decreased by about 17%, but the peak amplitude did not improve and neither run met a non-growing response. The previous configured-gain M1 peak is lower than both, so these three points do not support extrapolating a larger `kd` that would guarantee `peak|p|<0.35 rad/s`.

| Run | Raw samples | 0.5 s RMS series | Summary | Launch log |
|---|---|---|---|---|
| A | [a.csv](../logs/t10d_burst_diag/A/a.csv) | [burst_rms.csv](../logs/t10d_burst_diag/A/burst_rms.csv) | [summary.csv](../logs/t10d_burst_diag/A/summary.csv) | [launch.log](../logs/t10d_burst_diag/A/launch.log) |
| B | [b.csv](../logs/t10d_burst_diag/B/b.csv) | [burst_rms.csv](../logs/t10d_burst_diag/B/burst_rms.csv) | [summary.csv](../logs/t10d_burst_diag/B/summary.csv) | [launch.log](../logs/t10d_burst_diag/B/launch.log) |
| C | [c.csv](../logs/t10d_burst_diag/C/c.csv) | [burst_rms.csv](../logs/t10d_burst_diag/C/burst_rms.csv) | [summary.csv](../logs/t10d_burst_diag/C/summary.csv) | [launch.log](../logs/t10d_burst_diag/C/launch.log) |

Each run is a separate Gazebo process, its launch log contains its own process-start PID, first recorded `sim_t < 2 s`, all recorded numeric values passed the finite-value check, and raw CSV line count equals summary `rows+1`. Each run recorded 40.01–40.013 s with saturation minimum 1.0.

## Decision

The no-turn control did not burst, while both turning tests did. Raising `kd_roll` from 1.5 to 2.5 did not reduce burst amplitude; the response remains growing and large. This does not establish a useful roll-`kd` setting, so no gain recommendation is made. Per the requested decision rule, stop the roll-`kd` scan and hand diagnosis to the pitch axis, given the reported large pitch motion during bursts. No criteria or task-card text were changed.

## Roll `kp` Follow-up (D/E)

This follow-up tested whether the angle-feedback gain is the burst driver. Runtime-only overrides were used; `controller.yaml` remained unchanged. Both runs used `vx=0.3 m/s`, `wz=0.3 rad/s` for 40 s, `desired_z=-8.0 m`, with `ki_roll=0` and `kd_roll=0.746`:

| Run | `kp_roll` | onset (s) | growth (s^-1) | e-fold (s) | frequency (Hz) | peak `|p|` (rad/s) | peak `|q|` (rad/s) | mean roll (rad / deg) | max `|roll|` (rad / deg) | saturation min |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| D | 0.0 | 10.193 | +1.251 | 0.799 s | 0.738 | 1.4412 | 1.0041 | -0.001004 / -0.0575° | 0.28160 / 16.14° | 1.0 |
| E | 0.3 | 10.222 | +0.821 | 1.217 s | 0.772 | 1.5213 | 1.0114 | -0.000659 / -0.0378° | 0.28724 / 16.46° | 1.0 |

Both runs have positive fitted growth and large roll-rate peaks. D's peak `|p|=1.4412 rad/s` is only 1.4% above the existing M1 baseline `1.4209 rad/s` (`kp=1.0`, `kd=0.746`); setting `kp=0` therefore did not remove the burst. The near-zero mean roll does not mean small excursion: the maximum absolute angle was about 16.1° in D. E reduced the fitted growth rate by about 34% versus D, but its peak `|p|` was about 5.6% higher and maximum tilt was also slightly higher. Thus this pair does not establish a `kp` setting that prevents the burst; the peak response remains close to or above the M1 baseline. Per the requested decision rule, continue diagnosis on the pitch axis rather than tuning roll `kp` from these data.

The 0.5 s sliding RMS sequences and full sample traces are retained separately:

| Run | Raw samples | Sliding RMS series | Summary | Runtime config | Launch log |
|---|---|---|---|---|---|
| D | [d.csv](../logs/t10d_kp_zero/D_retry1/d.csv) | [burst_rms.csv](../logs/t10d_kp_zero/D_retry1/burst_rms.csv) | [summary.csv](../logs/t10d_kp_zero/D_retry1/summary.csv) | [controller_runtime.yaml](../logs/t10d_kp_zero/D_retry1/controller_runtime.yaml) | [launch.log](../logs/t10d_kp_zero/D_retry1/launch.log) |
| E | [e.csv](../logs/t10d_kp_zero/E/e.csv) | [burst_rms.csv](../logs/t10d_kp_zero/E/burst_rms.csv) | [summary.csv](../logs/t10d_kp_zero/E/summary.csv) | [controller_runtime.yaml](../logs/t10d_kp_zero/E/controller_runtime.yaml) | [launch.log](../logs/t10d_kp_zero/E/launch.log) |

D used Gazebo PID `4023`, first `sim_t=1.340 s`, 2225 samples; E used PID `4231`, first `sim_t=1.903 s`, 2241 samples. Both are distinct processes, satisfy the `<2 s` first-frame guard, and their CSVs contain `rows+1` lines. An earlier D start in `logs/t10d_kp_zero/D/` was interrupted after DDS socket creation failed in the sandbox; it contains no measurement CSV and is excluded.

## Roll `kd` Reduction (F/G/H)

Three further independent 40 s runs tested lower derivative gains at `vx=0.3 m/s`, `wz=0.3 rad/s`, `desired_z=-8.0 m`. Only runtime roll gains changed. H used `kp=kd=0` as the no-roll-controller comparison.

| Run | `kp_roll` | `kd_roll` | onset (s) | growth (s^-1) | e-fold (s) | frequency (Hz) | peak `|p|` (rad/s) | peak `|q|` (rad/s) | roll min…max (deg) | saturation min |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| M1 baseline | 1.0 | 0.746 | ~10 (prior capture) | not comparable | n/a | 0.799 | 1.4209 | 0.9108 | not recorded | 1.0 |
| B | 1.0 | 1.5 | 8.343 | +1.533 | 0.652 s | 0.789 | 2.8045 | 2.6582 | not recorded | 1.0 |
| C | 1.0 | 2.5 | 7.656 | +1.269 | 0.788 s | 0.896 | 3.0148 | 2.1177 | not recorded | 1.0 |
| F | 1.0 | 0.3 | 12.321 | +0.253 | 3.957 s | 0.795 | 0.3306 | 0.3062 | -3.575…3.567 | 1.0 |
| G | 1.0 | 0.0 | 7.336 | +0.250 | 3.993 s | 0.597 | 1.0493 | 0.9844 | -2.424…2.498 | 1.0 |
| H | 0.0 | 0.0 | 7.662 | +0.103 | 9.689 s | 0.526 | 1.1800 | 1.3226 | -4.893…4.791 | 1.0 |

Peak `|p|` versus `kd_roll` (single-run observations; scale is approximately 0.1 rad/s per `#`):

```text
kd=0.0  G  1.049  ##########
kd=0.0  H  1.180  ############  (kp=0 passive-controller comparison)
kd=0.3  F  0.331  ###
kd=0.746 M1 1.421 ##############
kd=1.5  B  2.805 ############################
kd=2.5  C  3.015 ##############################
```

The measurements are not monotonic in `kd`: F at `kd=0.3` had the smallest observed peak, but reducing further to `kd=0` increased the peak to `1.049 rad/s` in G. H, with both roll gains zero, measured `1.180 rad/s`. F's 0.5 s RMS onset was later (`12.321 s`) and its fitted growth was slower than B/C, but the response still crossed the `0.05 rad/s` onset threshold and had positive growth over the following 2 s. H also had a positive growth fit. These are single-run comparisons and do not establish repeatability or a monotonic gain law.

Because F had `peak|p|<0.35 rad/s`, the requested 10° decay test was attempted using the existing continuous-controller C-group protocol, runtime `kp=1`, `ki=0`, `kd=0.3`, depth -8 m, and 10 s recording. Five independent attempts were captured. **All five decay runs are invalid for fitting**: the first three release-frame `|p|` values were approximately 17.44–17.45 rad/s, above the existing 2.0 rad/s data-quality guard. This is the known set-pose teleport finite-difference artifact, so the apparent F condition did not receive a valid decay-criteria confirmation. No decay PASS or `kd=0.3` recommendation is made.

| Decay attempt | Gazebo PID | First sim time | First-three max `|p|` (rad/s) | First-three max `|tau_x_cmd|` (N·m) | Status |
|---|---:|---:|---:|---:|---|
| run1 | 8476 | 0.882 s | 17.452 | 2.269 | invalid: teleport pseudo-rate |
| run2 | 8688 | 1.411 s | 17.446 | 2.268 | invalid: teleport pseudo-rate |
| run3 | 8906 | 1.017 s | 17.439 | 2.267 | invalid: teleport pseudo-rate |
| run4 | 9129 | 0.969 s | 17.442 | 2.267 | invalid: teleport pseudo-rate |
| run5 | 9338 | 0.769 s | 17.451 | 2.269 | invalid: teleport pseudo-rate |

The threshold crossing frame itself has near-zero commanded torque; the following frames contain the controller response to the numerical rate impulse. Each run has a separate Gazebo process and a fresh first frame. Raw decay traces and metadata are under `logs/t10d_kd_down/F_decay/A_10deg/run1` through `run5`.

Burst-run artifacts: F [raw](../logs/t10d_kd_down/F/f.csv), [RMS series](../logs/t10d_kd_down/F/burst_rms.csv), [summary](../logs/t10d_kd_down/F/summary.csv); G [raw](../logs/t10d_kd_down/G/g.csv), [RMS series](../logs/t10d_kd_down/G/burst_rms.csv), [summary](../logs/t10d_kd_down/G/summary.csv); H [raw](../logs/t10d_kd_down/H/h.csv), [RMS series](../logs/t10d_kd_down/H/burst_rms.csv), [summary](../logs/t10d_kd_down/H/summary.csv). All passed independent-process, first-frame `<2 s`, finite-sample, saturation, and CSV row-count checks.

**Decision:** lowering `kd_roll` from 0.746 to 0.3 reduced the observed peak below 0.35 in F, but the zero-gain G result rose again, so the trend is not monotonic and the F decay confirmation was invalid. The present data do not justify a final `kd` recommendation. Preserve the measured observations and resolve a valid decay capture before selecting the roll gain; no task-card or default gain change was made.

## Torque-Pulse Decay and Final `kd_roll` Bracket

The decay excitation was an additive roll-torque pulse in the controller output, with the controller online and `desired_roll=0`. A dedicated pulse-state topic marked the active interval; release time is the first odometry frame after its inactive timestamp. The final calibration was `5.0 N m` for nominal `0.05 s`, quantized to exactly three 50 Hz controller frames; its peak was `9.928°`, release angle `1.478°`, peak `|p|=1.414 rad/s`, and saturation minimum `1.0`. No pose teleport or simulator pause was used.

| Group/run | kp/kd | pulse peak (deg) | release roll (deg) | fit | ωn (rad/s, 95% CI) | ωn (Hz) | ζ (95% CI) | peak method ωn/ζ | fit RMS (deg) | peak→1° (s) | residual after 5 s | sat min | validity |
|---|---:|---:|---:|---|---:|---:|---:|---|---:|---:|---|---:|---|
| D run1 | 1.00/0.30 | 9.925 | 1.479 | underdamped sine | 4.7930 [4.7647,4.8213] | 0.7628 | 0.4106 [0.4044,0.4167] | 4.736/0.275 | 0.14262 | 1.460 | True | 1.0000 | VALID |
| D run2 | 1.00/0.30 | 9.826 | 2.425 | underdamped sine | 4.7247 [4.6967,4.7527] | 0.7520 | 0.4128 [0.4069,0.4186] | 4.645/0.282 | 0.1335 | 1.040 | True | 1.0000 | VALID |
| D run3 | 1.00/0.30 | 9.972 | 2.115 | underdamped sine | 4.7474 [4.7191,4.7757] | 0.7556 | 0.4147 [0.4087,0.4207] | 4.676/0.281 | 0.13805 | 1.040 | True | 1.0000 | VALID |
| P run1 | 0.00/0.30 | 10.528 | 1.821 | underdamped sine | 4.0237 [4.0026,4.0448] | 0.6404 | 0.4982 [0.4927,0.5037] | n/a | 0.1151 | 1.220 | True | 1.0000 | VALID |
| P run2 | 0.00/0.30 | 10.390 | 2.505 | underdamped sine | 3.9645 [3.9436,3.9853] | 0.6310 | 0.4897 [0.4844,0.4950] | n/a | 0.11193 | 1.240 | True | 1.0000 | VALID |
| P run3 | 0.00/0.30 | 10.398 | 2.191 | underdamped sine | 3.9917 [3.9708,4.0126] | 0.6353 | 0.4923 [0.4870,0.4977] | n/a | 0.11285 | 1.220 | True | 1.0000 | VALID |

| Group | n valid / total | ωn (Hz), mean ± sample SD | ζ, mean ± sample SD |
|---|---:|---:|---:|
| D: kp=1, kd=0.3 | 3 / 3 | 0.7568 ± 0.0055 | 0.4127 ± 0.0021 |
| P: kp=0, kd=0.3 | 3 / 3 | 0.6356 ± 0.0047 | 0.4934 ± 0.0044 |

Criterion 4 uses the same-protocol P passive reference: `ωn_D/ωn_P=1.1908` (limit 1.3): **PASS**. The historical T10 C reference (`kp=0,kd=0.746`, pose teleport) is not used because both the excitation method and `kd` differ.

| T10 decay criterion | Measured | Result |
|---|---|---|
| 1. Residual under 1° by 5 s after peak | 3/3 runs | PASS |
| 2. Measured ~10° peak to sustained under 1° <3 s | 3/3 runs | PASS |
| 3. Fitted decrement ≥1/cycle or overdamped | 3/3 runs; δ=2.829, 2.848, 2.863 | PASS |
| 4. Same-protocol ωn ratio ≤1.3 | 1.1908 | PASS |
| 5. Saturation scale ≥0.9 | min 1.0000 | PASS |

Criterion 2 measures from the observed absolute roll peak (the pulse-calibrated response was within 10°±1°) to the final sustained entry under 1°. Criterion 3 uses fitted logarithmic decrement `δ=2πζ/sqrt(1-ζ²)` for underdamped fits; a selected double-exponential response is treated as non-oscillatory.
The historical T10 C reference (`kp=0,kd=0.746`, set-pose excitation) is retained in prior records but not used for criterion 4: this round uses a fresh pure-reference group with the same torque-pulse protocol and `kd=0.3`.

## M1 `kd` Bracket

| Runtime kd | peak |p| (rad/s) | peak |q| (rad/s) | onset (s) | growth (s^-1) | dominant frequency (Hz) | max |roll| (deg) | saturation min |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 0.2 | 0.2516 | 0.2149 | 11.924 | 0.2696566857381638 | 0.7834478829101527 | 2.597 | 1.0000 |
| 0.3 | 0.3306 | 0.3062 | 12.321 | 0.25269026677979933 | 0.7945393477554263 | 3.576 | 1.0000 |
| 0.4 | 0.5294 | 0.4647 | 12.448 | 0.8334652996548855 | 0.7984031936127745 | 5.629 | 1.0000 |
| 0.746 | 1.4209 | 0.9108 | n/a | 0.010371524813013946 | n/a | nan | 1.0 |

M1 observations use 40 s independent runs, `vx=0.3`, `wz=0.3`. Relative to the prior `kd=0.3` F run, the `kd=0.2` measured peak change is -23.9%
The observed low-gain side is underdamped: at `kd=0` the M1 peaks rose to 1.0493/1.1800 rad/s (G/H), versus 0.3306 rad/s at `kd=0.3`; added derivative action damps that response over this interval. On the high-gain side, peaks rose from 0.3306 at `kd=0.3` to 0.5294 at 0.4 and 1.4209 at 0.746, then 2.8046/3.0149 at 1.5/2.5. This is consistent with derivative/filter/actuation phase lag feeding the coupled mode at higher gain, but these tests do not isolate that mechanism, so it remains an explanation to test rather than a proven cause.
The `kd=0.2` M1 run had a lower single-run peak (0.2516 rad/s), but no matching torque-pulse decay validation was run at 0.2. Since `kd=0.3` passed all five decay criteria in 3/3 valid runs and its M1 peak was below 0.35 rad/s, the evidence supports **recommending runtime-tested `kd_roll=0.3` as the qualified setting**. `kd=0.2` is a lower-peak candidate, not yet qualified. The recommendation itself changed no gain; the runs in this report were all runtime-only overrides against a `kd=0.746` default. Separately, on 2026-12-08 this recommendation was promoted into the `controller.yaml` default as part of the T11 starting configuration — see the final disposition in `reports/t10d_maneuvering.md`. No measurement in this report was re-run for that change.

Calibration and run metadata / raw CSVs: `logs/t10d_kd_final`. Per-run fit output: `logs/t10d_kd_final/analysis_summary.csv`.
