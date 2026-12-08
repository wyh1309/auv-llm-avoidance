# T10 Roll Decay Closure, z = -8 m

> **INVALIDATED: do not use this run set as a source for any conclusion.** Its altered capture protocol disabled the controller during `set_pose` and paused simulation before controller startup, changing the release initial conditions. Compared with the original continuous-controller protocol, C-group `ωn` is 42.3% higher, the A/C ratio is `0.9054 < 1` despite added proportional stiffness, and inferred `I_eff=0.06584 kg·m²` is below the lumped rigid-body `Ixx=0.0990 kg·m²`. The original data in `logs/t10_roll_decay_z8/` remain the accepted source; this directory is retained only for audit and is not analyzed further.

Reproduction: `source /opt/ros/humble/setup.bash && source install/setup.bash && ros2 run auv_control measure_roll_decay_matrix --out logs/t10_roll_decay_z8_clean --runs-per-group 3`, then `python3 src/auv_control/scripts/analyze_roll_decay_matrix.py --input logs/t10_roll_decay_z8_clean`. Each trial starts an independent headless `auv_underwater` Gazebo process at `spawn_z=-8.0 m` with `desired_z=-8.0 m`; runs are serialized. If a run is invalid, rerun only its group with `--only A|B|C --start-run N --runs-per-group 1`, using the next unused run number.

Runtime-only gains: A/B `(kp,ki,kd)=(1,0,0.746)`, C `(0,0,0.746)`; no default/config gains were changed. Requested roll is held at zero. The initial disturbance is a Gazebo set-pose orientation change while the controller is offline. After three contiguous odometry frames with `|p_body|<=2 rad/s`, the controller is started and capture is armed. Thus the controller D filter never receives the teleport finite-difference spike. Release time is the first post-start odometry frame beyond 85% of the requested angle and within the rate threshold. `t_after_10deg` remains the legacy column name; in B it means release-relative time after a 5° request.

Run-validity guard: first 3 release frames max `|p_body|<=2 rad/s`; first-frame `|tau_x_cmd|<= 1 N m` (the supplied prompt omitted the numeric threshold, so this explicit screening threshold is used); fit RMS must be no more than 3x the median of the other runs in its group. Invalid runs are listed and excluded from group means. Require at least 3 valid runs in each group.

Analysis time is rebuilt from continuous odometry frame order at nominal 50 Hz. The primary fit uses the complete 10 s waveform: underdamped decaying sinusoid and double exponential are both fitted with multiple initial conditions, and AIC selects the waveform family. Jacobian CIs are conditional fit uncertainty; repeat scatter is reported separately. Peak/log-decrement estimates are secondary cross-checks; `n/a` means fewer than three positive peaks were available for a stable peak-method estimate.

| Group/run | requested amp | kp | validity/reason | first |p| (rad/s) | first |tau_x_cmd| (N m) | fit type | ωn (rad/s, 95% CI) | ωn (Hz) | ζ (95% CI) | RMS (deg) | peak-method ωn / ζ | peak δ/cycle | settling <1° (s) | <1° after 5 s | sat min | pre-release applied τx (N·m) | z range (m) |
|---|---:|---:|---|---:|---:|---|---|---:|---|---:|---|---:|---:|---|---:|---:|---|
| A run1 | 10° | 1.00 | VALID | 0.18503 | 0 | underdamped sine | 5.9388 [5.9099,5.9678] | 0.9452 | 0.7382 [0.7362,0.7403] | 0.0144814 | n/a | n/a | 0.460 | True | 1.0000 | 0 | -7.985…-7.767 |
| A run2 | 10° | 1.00 | VALID | 0.12298 | 0 | underdamped sine | 5.5234 [5.4981,5.5487] | 0.8791 | 0.7771 [0.7751,0.7792] | 0.0133602 | n/a | n/a | 0.520 | True | 1.0000 | 0 | -7.987…-7.790 |
| A run3 | 10° | 1.00 | VALID | 0.06541 | 0 | underdamped sine | 4.9429 [4.9005,4.9853] | 0.7867 | 0.4296 [0.4247,0.4345] | 0.0964966 | n/a | n/a | 0.980 | True | 1.0000 | 0 | -7.982…-7.764 |
| A run4 | 10° | 1.00 | INVALID: fit RMS 0.2174 deg > 3x other-run median 0.05549 deg | 0.071358 | 0 | underdamped sine | 3.6411 [3.5966,3.6855] | 0.5795 | 0.3645 [0.3556,0.3735] | 0.217424 | n/a | n/a | 1.260 | True | 1.0000 | 0 | -7.978…-7.753 |
| A run5 | 10° | 1.00 | INVALID: fit RMS 0.2277 deg > 3x other-run median 0.05549 deg | 0.078734 | 0 | underdamped sine | 3.6949 [3.6501,3.7397] | 0.5881 | 0.3504 [0.3414,0.3593] | 0.227712 | n/a | n/a | 1.260 | True | 1.0000 | 0 | -7.969…-7.711 |
| B run1 | 5° | 1.00 | VALID | 0.093047 | 0 | underdamped sine | 5.9220 [5.9033,5.9406] | 0.9425 | 0.6314 [0.6301,0.6327] | 0.0065439 | n/a | n/a | 0.340 | True | 1.0000 | 0 | -7.987…-7.791 |
| B run2 | 5° | 1.00 | VALID | 0.096265 | 0 | underdamped sine | 6.2291 [6.2036,6.2546] | 0.9914 | 0.6283 [0.6266,0.6301] | 0.00864768 | n/a | n/a | 0.340 | True | 1.0000 | 0 | -7.987…-7.790 |
| B run3 | 5° | 1.00 | VALID | 0.034009 | 0 | underdamped sine | 5.6676 [5.6430,5.6922] | 0.9020 | 0.6624 [0.6603,0.6644] | 0.0101633 | n/a | n/a | 0.400 | True | 1.0000 | 0 | -7.985…-7.769 |
| C run1 | 10° | 0.00 | VALID | 0.17818 | 0 | underdamped sine | 6.2041 [6.1339,6.2743] | 0.9874 | 0.8579 [0.8524,0.8634] | 0.0233836 | n/a | n/a | 0.520 | True | 1.0000 | 0 | -7.986…-7.787 |
| C run2 | 10° | 0.00 | VALID | 0.080549 | 0 | underdamped sine | 6.0058 [5.9373,6.0743] | 0.9559 | 0.9393 [0.9322,0.9464] | 0.0246982 | n/a | n/a | 0.620 | True | 1.0000 | 0 | -7.986…-7.790 |
| C run3 | 10° | 0.00 | INVALID: fit RMS 0.2414 deg > 3x other-run median 0.0247 deg | 0.078902 | 0 | underdamped sine | 3.2669 [3.2207,3.3130] | 0.5199 | 0.4025 [0.3911,0.4138] | 0.241413 | n/a | n/a | 1.340 | True | 1.0000 | 0 | -7.972…-7.720 |
| C run4 | 10° | 0.00 | VALID | 0.081986 | 0 | underdamped sine | 5.9088 [5.8407,5.9768] | 0.9404 | 0.9270 [0.9200,0.9340] | 0.0251828 | n/a | n/a | 0.620 | True | 1.0000 | 0 | -7.986…-7.785 |

## Invalid Runs

- A run4: fit RMS 0.2174 deg > 3x other-run median 0.05549 deg; excluded from group statistics.
- A run5: fit RMS 0.2277 deg > 3x other-run median 0.05549 deg; excluded from group statistics.
- C run3: fit RMS 0.2414 deg > 3x other-run median 0.0247 deg; excluded from group statistics.

## Repeat Summary

| Group | n_valid / n_total | max first-frame |p| (rad/s) | ωn mean ± sample SD (Hz) | ζ mean ± sample SD | mean fit RMS (deg) | all release torques <0.02 N·m |
|---|---:|---:|---:|---:|---:|---|
| A | 3 / 5 | 0.18503 | 0.8703 ± 0.0796 | 0.6483 ± 0.1904 | 0.0414461 | True |
| B | 3 / 3 | 0.096265 | 0.9453 ± 0.0448 | 0.6407 ± 0.0188 | 0.00845164 | True |
| C | 3 / 4 | 0.17818 | 0.9612 ± 0.0240 | 0.9081 ± 0.0439 | 0.0244215 | True |

## Five Criteria

| Criterion | Result | Evidence |
|---|---|---|
| 1: residual | PASS | all A repeats remain within ±1° from 5 s through the end of the 10 s window |
| 2: decay | PASS | requested 10° disturbance to the first sustained ±1° entry; actual initial sample is listed above |
| 3: damping | PASS | full-waveform equivalent logarithmic decrement ≥1/cycle, or selected nonoscillatory double-exponential response |
| 4: no added stiffness | PASS | same-protocol ratio mean(ωn_A)/mean(ωn_C) = 0.9054 (limit 1.3) |
| 5: saturation | PASS | minimum A saturation_scale = 1.0000 (limit 0.9) |

## Comparisons

- Same-protocol criterion-4 ratio: `ωn_A/ωn_C = 0.9054`; limit `1.3`; verdict **PASS**.
- Stiffness-ratio theory gives `sqrt((K+kp)/K)=sqrt((2.4015+1.0)/2.4015)=1.1901`. Measured ratio differs by `-23.9%` and is below 1; using measured C to predict A gives `ωn_A=7.1879 rad/s (1.1440 Hz)`, versus measured `5.4684 rad/s (0.8703 Hz)`, a `-23.9%` discrepancy. This does not change the requested 1.3 criterion; it is an unresolved mismatch with the stiffness model.
- Legacy peak baseline comparison only: A mean `ωn=0.8703 Hz`; `ωn_A/0.5889=1.4779`. This is not the criterion-4 verdict because the T0c reference used a different depth/amplitude/method protocol.
- Passive effective roll inertia from group C: `Ixx_eff=K/ωn_C²=2.4015/6.0396²=0.065837 kg·m²`; compare with 0.0990, 0.1690, and 0.1752 kg·m².
- Group B amplitude comparison: ωn_B=0.9453±0.0448 Hz, ζ_B=0.6407±0.0188; A: ωn=0.8703±0.0796 Hz, ζ=0.6483±0.1904.
- Old clean A runs (`logs/t10_roll_decay_z8/`, read-only): run1/run3 were `0.7914/0.7907 Hz`, `ζ=0.7523/0.7529`; mean `0.7911 Hz`, `ζ=0.7526`. New valid A mean is `0.8703 Hz`, `ζ=0.6483`: changes `+10.0%` and `-13.9%`. New C mean `0.9612 Hz` vs old C mean `(0.6662+0.6759+0.6847)/3 = 0.6756 Hz`, a `+42.3%` change. The protocol change therefore materially changed the fitted frequencies, especially C; report as a finding, not a gain adjustment.
- The previous contaminated A run2 and B run1 are excluded from comparison: their first-frame `|p|` values were 17.45 and 8.73 rad/s, respectively (both exceed the new 2 rad/s guard); the following-frame `tau_x_cmd` spikes were -5.38 and -2.69 N·m. The clean A runs remain the comparison baseline above.
- Third-run pseudo-rate verification: A run3 first `|p|=0.06541 rad/s`, first `|tau_x_cmd|=0 N·m`, first-three max `|p|=0.1543 rad/s`; B run3 `0.03401`, `0`, `0.07931`; C run3 `0.07890`, `0`, `0.1666`. All are below 2 rad/s and have zero first-frame command. C run3 is nevertheless excluded by the separate fit-residual guard.
- Candidate inertia cross-check: `Ixx=0.0990 / 0.1690 / 0.1752` implies `ωn=0.7839 / 0.6000 / 0.5892 Hz`. Measured C is `0.9612 Hz`; inferred inertia differs from those candidates by `-33.5% / -61.0% / -62.4%`, while frequency differences are `+22.6% / +60.2% / +63.1%`. The stop-threshold wording compares a frequency with inertias; under an inertia-space comparison all three exceed 20%, but the equivalent-frequency differences do not. This ambiguity is reported rather than resolved by changing the criterion.
- Frequency-domain reference for A: round3 3.5° delay1 M2 values are multisine `ωn=5.685 rad/s (0.905 Hz), ζ=0.5437` and chirp `ωn=5.529 rad/s (0.880 Hz), ζ=0.5432`. A time-domain mean frequency is within that interval, while A `ζ=0.6483` is +19.3% from the round3 mean `ζ=0.54345`; run-to-run scatter is substantial.
- T0c free-decay `ζ=0.0310` was measured with the roll damper disabled. Group C has `kp=0` but retains `kd=0.746`; compare its frequency to T0c, not its damping ratio.
- Prior -40 m trial (`logs/t10_roll_decay/roll_decay.csv`, read-only) full-waveform fit: underdamped sine, `ωn=0.7411 Hz`, `ζ=0.7245`, RMS `0.0210214°`, 401 release samples/8.00 s. Difference from A mean is `0.1292 Hz`; A sample SD is `0.0796 Hz`. Difference exceeds A repeat scatter: **True**. If true, this is a depth/protocol finding, not grounds for parameter changes.
- Phase 3 kp=0 multisine 3.5° SNR gate: measured max `|roll|=0.000433624711°`; noise floor reference `0.00027°`; required 100x level `0.027°`. This run is **below the SNR gate**, so its FRF fit is not identifiable and is excluded from the passive-mode estimates; the 7° run was not performed. Structurally, with runtime `kp=ki=0`, `desired_roll` enters only the P/I error terms, so reference multisine does not excite the plant; increasing its amplitude would not provide a valid FRF. The observed roll is residual/noise, not a measurable forced response.

Figures are in `logs/t10_roll_decay_z8_clean/figures/`; per-run metadata and launch logs sit beside each raw `response.csv`.
