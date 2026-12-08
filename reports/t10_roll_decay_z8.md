# T10 Roll Decay Closure, z = -8 m

Reproduction: `source /opt/ros/humble/setup.bash && source install/setup.bash && ros2 run auv_control measure_roll_decay_matrix --out logs/t10_roll_decay_z8 --runs-per-group 3`, then `python3 src/auv_control/scripts/analyze_roll_decay_matrix.py --input logs/t10_roll_decay_z8`. Each trial launches a new headless Gazebo process in `auv_underwater`, starts at `spawn_z=-8.0 m`, and holds depth at `desired_z=-8.0 m`. Runs are serialized.

Runtime-only gains: A/B `(kp,ki,kd)=(1,0,0.746)`, C `(0,0,0.746)`; no default/config gains were changed. Requested roll is held at zero. The initial disturbance is a Gazebo set-pose orientation change. Release time is the first odometry frame beyond 85% of the requested angle; pre-disturbance applied torque is recorded in each `run.yaml`. `t_after_10deg` is retained as the legacy column name; in B it means release-relative time after a 5° request.

Analysis time is rebuilt from continuous odometry frame order at nominal 50 Hz. The primary fit uses the complete 10 s waveform: underdamped decaying sinusoid and double exponential are both fitted with multiple initial conditions, and AIC selects the waveform family. Jacobian CIs are conditional fit uncertainty; repeat scatter is reported separately. Peak/log-decrement estimates are secondary cross-checks.

| Group/run | requested amp | kp | fit type | ωn (rad/s, 95% CI) | ωn (Hz) | ζ (95% CI) | RMS (deg) | peak-method ωn / ζ | peak δ/cycle | settling <1° (s) | <1° after 5 s | sat min | pre-release applied τx (N·m) | z range (m) |
|---|---:|---:|---|---|---:|---|---:|---|---:|---:|---|---:|---:|---|
| A run1 | 10° | 1.00 | underdamped sine | 4.9722 [4.9475,4.9969] | 0.7914 | 0.7523 [0.7502,0.7545] | 0.0170366 | n/a | n/a | 0.580 | True | 1.0000 | 8.22354e-06 | -8.001…-7.992 |
| A run2 | 10° | 1.00 | INVALID: teleport pseudo-rate (p=17.45 rad/s; tau_x_cmd=-5.38 N m) | 6.6730 [6.5696,6.7765] | 1.0620 | 0.5515 [0.5405,0.5624] | 0.10024 | n/a | n/a | 0.640 | True | 1.0000 | 1.64711e-05 | -8.001…-7.994 |
| A run3 | 10° | 1.00 | underdamped sine | 4.9682 [4.9431,4.9934] | 0.7907 | 0.7529 [0.7507,0.7552] | 0.0174411 | n/a | n/a | 0.580 | True | 1.0000 | 4.71677e-06 | -8.001…-7.981 |
| B run1 | 5° | 1.00 | INVALID: teleport pseudo-rate (p=8.73 rad/s; tau_x_cmd=-2.69 N m) | 5.8873 [5.8179,5.9566] | 0.9370 | 0.4666 [0.4538,0.4794] | 0.0868961 | n/a | n/a | 0.620 | True | 1.0000 | 7.84245e-06 | -8.001…-7.999 |
| B run2 | 5° | 1.00 | underdamped sine | 5.7581 [5.7288,5.7874] | 0.9164 | 0.6950 [0.6925,0.6974] | 0.0109332 | n/a | n/a | 0.420 | True | 1.0000 | 2.20656e-05 | -8.001…-7.983 |
| B run3 | 5° | 1.00 | underdamped sine | 5.5622 [5.5385,5.5859] | 0.8852 | 0.6861 [0.6841,0.6881] | 0.00946897 | n/a | n/a | 0.420 | True | 1.0000 | 1.0027e-05 | -8.001…-7.996 |
| C run1 | 10° | 0.00 | underdamped sine | 4.1857 [4.1630,4.2084] | 0.6662 | 0.8813 [0.8786,0.8840] | 0.0129722 | n/a | n/a | 0.780 | True | 1.0000 | 3.91961e-06 | -8.001…-7.998 |
| C run2 | 10° | 0.00 | underdamped sine | 4.2471 [4.2237,4.2705] | 0.6759 | 0.8914 [0.8886,0.8942] | 0.0130694 | n/a | n/a | 0.800 | True | 1.0000 | -1.50232e-06 | -8.001…-7.998 |
| C run3 | 10° | 0.00 | underdamped sine | 4.3022 [4.2772,4.3272] | 0.6847 | 0.9004 [0.8975,0.9034] | 0.0127703 | n/a | n/a | 0.780 | True | 1.0000 | 3.47908e-06 | -8.001…-7.991 |

## Repeat Summary

| Group | n_valid / n_total | ωn mean ± sample SD (Hz) | ζ mean ± sample SD | mean fit RMS (deg) | all release torques <0.02 N·m |
|---|---:|---:|---:|---:|---|
| A | 2 / 3 | 0.79105 ± 0.00049 | 0.7526 ± 0.0004 | 0.0172389 | True |
| B | 2 / 3 | 0.9008 ± 0.0221 | 0.6906 ± 0.0063 | 0.0102011 | True |
| C | 3 / 3 | 0.6756 ± 0.0093 | 0.8910 ± 0.0096 | 0.0129373 | True |

## Five Criteria

| Criterion | Result | Evidence |
|---|---|---|
| 1: residual | PASS | both valid A repeats remain within ±1° from 5 s through the end of the 10 s window |
| 2: decay | PASS | both valid A runs reach sustained ±1° in 0.58 s; contaminated A run2 is excluded |
| 3: damping | PASS | full-waveform equivalent logarithmic decrement ≥1/cycle, or selected nonoscillatory double-exponential response |
| 4: no added stiffness | PASS | same-protocol valid-only ratio `ωn_A/ωn_C = 1.1708` (limit 1.3) |
| 5: saturation | PASS | minimum A saturation_scale = 1.0000 (limit 0.9) |

**T10 roll is closed: all five criteria PASS.** A has only two valid runs after explicit exclusion of one contaminated run; no invalid run is included in the estimate.

## Excluded Runs

- A run2: first release-frame `|p|=17.45 rad/s`, `tau_x_cmd=-5.38 N·m` (valid A runs had `|p|≤0.25 rad/s`, `tau_x_cmd≈-0.17 N·m`).
- B run1: first release-frame `|p|=8.73 rad/s`, `tau_x_cmd=-2.69 N·m`.
- Cause: `set_pose` teleports orientation; the odometry pose-difference rate on that frame is a pseudo-rate, which the D term amplifies into a real torque impulse. These are invalid measurements, not run-to-run scatter.

## Comparisons

- Same-protocol criterion-4 ratio: A run1/run3 `4.9722 / 4.9682 rad/s`, mean `4.9702 rad/s = 0.7910 Hz` (n=2; difference 0.08%); C run1–3 `4.1857 / 4.2471 / 4.3022 rad/s`, mean `4.2450 rad/s = 0.6756 Hz` (n=3). Ratio `1.1708`; limit `1.3`; verdict **PASS**.
- Stiffness-ratio theory gives `sqrt((K+kp)/K)=1.1901`. From C, predicted A `ωn=5.052 rad/s`; measured `4.970 rad/s`, deviation `-1.6%`.
- Legacy peak baseline comparison only: A mean `ωn=0.7910 Hz`; `ωn_A/0.5889=1.3435`. This is not the criterion-4 verdict because the T0c reference used a different depth/amplitude/method protocol.
- Passive effective roll inertia from group C: `Ixx_eff=K/ωn_C²=2.4015/4.245²=0.13327 kg·m²`; compare with 0.0990, 0.1690, and 0.1752 kg·m².
- Group B amplitude comparison (run1 excluded): ωn_B=0.9008±0.0221 Hz, ζ_B=0.6906±0.0063; A valid runs: ωn=0.79105±0.00049 Hz, ζ=0.7526±0.0004.
- Candidate inertia cross-check: `Ixx=0.0990 / 0.1690 / 0.1752` implies `ωn=0.7839 / 0.6000 / 0.5892 Hz`. Measured C is `0.6756 Hz`; inferred inertia differs from those candidates by `+34.6% / -21.1% / -23.9%`, while frequency differences are `-13.8% / +12.6% / +14.7%`. The stop-threshold wording compares a frequency with inertias; under an inertia-space comparison all three exceed 20%, but the equivalent-frequency differences do not. This ambiguity is reported rather than resolved by changing the criterion.
- Frequency-domain reference for A: round3 3.5° delay1 M2 values are multisine `ωn=5.685 rad/s (0.905 Hz), ζ=0.5437` and chirp `ωn=5.529 rad/s (0.880 Hz), ζ=0.5432`. Valid A time-domain `ωn=0.7910 Hz` is 10.1–12.4% lower; `ζ=0.7526` is 38.5% above the round3 mean `ζ=0.54345`. The methods and excitation amplitudes differ, so this is recorded as a cross-method discrepancy.
- T0c free-decay `ζ=0.0310` was measured with the roll damper disabled. Group C has `kp=0` but retains `kd=0.746`; compare its frequency to T0c, not its damping ratio.
- Prior -40 m trial (`logs/t10_roll_decay/roll_decay.csv`, read-only) full-waveform fit: underdamped sine, `ωn=0.7411 Hz`, `ζ=0.7245`, RMS `0.0210214°`, 401 release samples/8.00 s. Difference from valid A mean is `0.04995 Hz`; A sample SD is `0.00049 Hz`. Difference exceeds A repeat scatter: **True**. This is a depth/protocol finding, not grounds for parameter changes.
- Phase 3 kp=0 multisine 3.5° SNR gate: measured max `|roll|=0.000433624711°`; noise floor reference `0.00027°`; required 100x level `0.027°`. This run is **below the SNR gate**, so its FRF fit is not identifiable and is excluded from the passive-mode estimates; the 7° run was not performed. Structurally, with runtime `kp=ki=0`, `desired_roll` enters only the P/I error terms, so reference multisine does not excite the plant; increasing its amplitude would not provide a valid FRF. The observed roll is residual/noise, not a measurable forced response.

Figures are in `logs/t10_roll_decay_z8/figures/`; per-run metadata and launch logs sit beside each raw `response.csv`.
