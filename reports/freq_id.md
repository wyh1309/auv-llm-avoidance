# Roll Frequency-Domain Identification

Reproduction: `python3 src/auv_control/scripts/run_freq_id.py --matrix --out logs/freq_id_round3 --period 20 --seed 20261203 --timeout 1200`, followed by `python3 src/auv_control/scripts/freq_id.py --input logs/freq_id_round3 --report reports/freq_id.md`. This report reanalyzes existing logs only and does not rerun Gazebo. Each logged case used a fresh headless Gazebo process, spawn/desired depth -8 m, and the 20261203 excitation seed.

Angles are radians in raw CSV; frequency is Hz; `roll_rate` is body p in rad/s; torque is N m; `dt_actual` is the controller integration dt. CSV `t` remains a recorder-health field; spectral analysis uses `t_uniform=(k-k[0])/50.0` with `NOMINAL_FS=50.0 Hz`. Integrator freeze is in sibling `flags.csv`; rate saturation is zero because this controller has no roll-rate limiter.

## Run Quality

| Run | Rows | max \|roll\| (deg) | command peak (deg) | multisine CF | recorder Δt min/max (s) | missing intervals | torque/rate saturation frames | AW-frozen frames | τ measured (ms, approx 95% CI) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| chirp 3.5° delay=0 | 3201 | 1.109 | 3.500 | n/a | 0.018000/0.022000 | 0 | 0/0 | 0 | 19.91 ± 0.07 |
| chirp 3.5° delay=1 | 3201 | 1.096 | 3.500 | n/a | 0.019000/0.021000 | 0 | 0/0 | 0 | 39.80 ± 0.15 |
| chirp 7.0° delay=0 | 3201 | 2.181 | 7.000 | n/a | 0.018000/0.022000 | 0 | 0/0 | 0 | 19.91 ± 0.07 |
| chirp 7.0° delay=1 | 3201 | 2.159 | 7.000 | n/a | 0.018000/0.022000 | 0 | 0/0 | 0 | 39.80 ± 0.14 |
| multisine 3.5° delay=0 | 5001 | 0.985 | 3.500 | 1.811 | 0.019000/0.021000 | 0 | 0/0 | 0 | 20.00 ± 0.00 |
| multisine 3.5° delay=1 | 5001 | 0.991 | 3.500 | 1.811 | 0.018000/0.022000 | 0 | 0/0 | 0 | 40.00 ± 0.00 |
| multisine 7.0° delay=0 | 5001 | 1.890 | 7.000 | 1.811 | 0.016000/0.024000 | 0 | 0/0 | 0 | 20.00 ± 0.00 |
| multisine 7.0° delay=1 | 5001 | 1.892 | 7.000 | 1.811 | 0.018000/0.022000 | 0 | 0/0 | 0 | 40.00 ± 0.00 |

Recorder timestamp intervals span 16–24 ms. This jitter is a recorder-health statistic only: frame indices are continuous, controller `dt_actual` is 20 ms, and the recorder timestamps do not enter spectral calculations. The actuator-delay interval for multisine comes from phase-line regression; ±0.00 ms is numerical residual, not a statistical uncertainty bound. Chirp intervals are approximate regression intervals with correlated Welch bins.

## Fits

**Correction: loop margins are withdrawn.** The recorded reference transfer `T_ry=roll/desired_roll` is not complementary sensitivity because D acts on filtered measured rate. Therefore `T_ry/(1-T_ry)` is not loop gain; PM, GM, gain crossover, and delay margin are not calculated or plotted. This does not invalidate the closed-loop denominator fit: fitted `ωn` and `ζ` remain closed-loop pole estimates, and `-3 dB BW`, `Mr`, and `fr` are directly read from the measured closed-loop FRF. `Kdc` is fitted explicitly because hydrostatic stiffness attenuates low-frequency tracking. M2 is compared with M1; M3 is retained for AIC comparison. Jacobian CIs are conditional fit uncertainty and exclude run-to-run variation.

| Run | model | ωn (rad/s, 95% CI) | ζ (95% CI) | τ (ms, 95% CI) | M3 zero b (s) | Kdc | weighted complex RMS; magnitude/phase RMS | AIC | Mr (dB) | fr (Hz) | -3 dB BW (Hz) | ~~PM (deg)~~ WITHDRAWN | ~~ωc (rad/s)~~ WITHDRAWN | ~~GM (dB)~~ WITHDRAWN | ~~delay margin (ms)~~ WITHDRAWN |
|---|---|---|---|---|---:|---:|---|---:|---:|---:|---:|---|---|---|---|
| chirp 3.5° d0 | M1 | 4.749 [4.639,4.859] | 0.5089 [0.476,0.5418] | 0.00 [0.00,0.00] | — | 0.2924 | 0.9; 0.565 dB / 8.06° | 30.116 | 0.561 | 0.391 | 0.977 | WITHDRAWN | WITHDRAWN | WITHDRAWN | WITHDRAWN |
| chirp 3.5° d0 | M2 | 5.116 [5.076,5.156] | 0.5612 [0.5508,0.5717] | 26.09 [24.73,27.46] | — | 0.294 | 0.2472; 0.256 dB / 1.55° | -97.108 | 0.561 | 0.391 | 0.977 | WITHDRAWN | WITHDRAWN | WITHDRAWN | WITHDRAWN |
| chirp 3.5° d0 | M3 | 5.116 [5.076,5.156] | 0.5612 [0.5507,0.5717] | 26.09 [25.41,26.78] | 6.1416e-09 | 0.294 | 0.2472; 0.256 dB / 1.55° | -95.108 | 0.561 | 0.391 | 0.977 | WITHDRAWN | WITHDRAWN | WITHDRAWN | WITHDRAWN |
| chirp 3.5° d1 | M1 | 4.647 [4.448,4.847] | 0.4613 [0.4022,0.5204] | 0.00 [0.00,0.00] | — | 0.2831 | 1.72; 1.36 dB / 16.4° | 93.099 | 0.647 | 0.488 | 1.172 | WITHDRAWN | WITHDRAWN | WITHDRAWN | WITHDRAWN |
| chirp 3.5° d1 | M2 | 5.529 [5.456,5.601] | 0.5432 [0.5265,0.5599] | 60.45 [58.04,62.86] | — | 0.2885 | 0.4061; 0.435 dB / 2.24° | -46.360 | 0.647 | 0.488 | 1.172 | WITHDRAWN | WITHDRAWN | WITHDRAWN | WITHDRAWN |
| chirp 3.5° d1 | M3 | 5.529 [5.441,5.616] | 0.5432 [0.5254,0.5609] | 60.45 unidentifiable | 2.7738e-07 | 0.2885 | 0.4061; 0.435 dB / 2.24° | -44.360 | 0.647 | 0.488 | 1.172 | WITHDRAWN | WITHDRAWN | WITHDRAWN | WITHDRAWN |
| chirp 7.0° d0 | M1 | 4.739 [4.629,4.85] | 0.542 [0.5081,0.5758] | 0.00 [0.00,0.00] | — | 0.2933 | 0.8376; 0.593 dB / 7.69° | 22.592 | 0.384 | 0.391 | 0.977 | WITHDRAWN | WITHDRAWN | WITHDRAWN | WITHDRAWN |
| chirp 7.0° d0 | M2 | 5.188 [5.143,5.233] | 0.6052 [0.5938,0.6167] | 30.04 [28.41,31.68] | — | 0.2945 | 0.2361; 0.241 dB / 1.62° | -99.484 | 0.384 | 0.391 | 0.977 | WITHDRAWN | WITHDRAWN | WITHDRAWN | WITHDRAWN |
| chirp 7.0° d0 | M3 | 5.188 [5.133,5.244] | 0.6052 [0.593,0.6175] | 30.04 unidentifiable | -1.0765e-07 | 0.2945 | 0.2361; 0.241 dB / 1.62° | -97.484 | 0.384 | 0.391 | 0.977 | WITHDRAWN | WITHDRAWN | WITHDRAWN | WITHDRAWN |
| chirp 7.0° d1 | M1 | 4.634 [4.444,4.824] | 0.4972 [0.4393,0.555] | 0.00 [0.00,0.00] | — | 0.2863 | 1.514; 1.3 dB / 14.8° | 79.077 | 0.436 | 0.391 | 1.074 | WITHDRAWN | WITHDRAWN | WITHDRAWN | WITHDRAWN |
| chirp 7.0° d1 | M2 | 5.608 [5.53,5.687] | 0.5944 [0.577,0.6119] | 63.44 [60.79,66.09] | — | 0.2896 | 0.3632; 0.388 dB / 2.2° | -55.970 | 0.436 | 0.391 | 1.074 | WITHDRAWN | WITHDRAWN | WITHDRAWN | WITHDRAWN |
| chirp 7.0° d1 | M3 | 5.608 [5.511,5.706] | 0.5944 [0.5758,0.6131] | 63.44 unidentifiable | -2.5057e-07 | 0.2896 | 0.3632; 0.388 dB / 2.2° | -53.970 | 0.436 | 0.391 | 1.074 | WITHDRAWN | WITHDRAWN | WITHDRAWN | WITHDRAWN |
| multisine 3.5° d0 | M1 | 4.636 [4.343,4.93] | 0.4403 [0.3508,0.5298] | 0.00 [0.00,0.00] | — | 0.2858 | 229.8; 0.98 dB / 15.7° | 248.919 | 0.700 | 0.500 | 1.100 | WITHDRAWN | WITHDRAWN | WITHDRAWN | WITHDRAWN |
| multisine 3.5° d0 | M2 | 5.053 [4.985,5.12] | 0.5291 [0.5086,0.5495] | 29.71 [28.08,31.35] | — | 0.2925 | 43.24; 0.373 dB / 1.57° | 180.757 | 0.700 | 0.500 | 1.100 | WITHDRAWN | WITHDRAWN | WITHDRAWN | WITHDRAWN |
| multisine 3.5° d0 | M3 | 5.053 [4.971,5.135] | 0.5291 [0.507,0.5512] | 29.71 unidentifiable | 3.8106e-08 | 0.2925 | 43.24; 0.373 dB / 1.57° | 182.757 | 0.700 | 0.500 | 1.100 | WITHDRAWN | WITHDRAWN | WITHDRAWN | WITHDRAWN |
| multisine 3.5° d1 | M1 | 4.742 [4.452,5.032] | 0.4374 [0.3564,0.5183] | 0.00 [0.00,0.00] | — | 0.2933 | 128.4; 1.42 dB / 12.9° | 224.474 | 0.504 | 0.600 | 1.300 | WITHDRAWN | WITHDRAWN | WITHDRAWN | WITHDRAWN |
| multisine 3.5° d1 | M2 | 5.685 [5.593,5.777] | 0.5437 [0.5245,0.5629] | 70.82 [67.01,74.63] | — | 0.2959 | 22.45; 0.282 dB / 1.43° | 153.230 | 0.504 | 0.600 | 1.300 | WITHDRAWN | WITHDRAWN | WITHDRAWN | WITHDRAWN |
| multisine 3.5° d1 | M3 | 5.685 [5.57,5.8] | 0.5437 [0.5239,0.5635] | 70.82 unidentifiable | -7.1594e-08 | 0.2959 | 22.45; 0.282 dB / 1.43° | 155.230 | 0.504 | 0.600 | 1.300 | WITHDRAWN | WITHDRAWN | WITHDRAWN | WITHDRAWN |
| multisine 7.0° d0 | M1 | 4.723 [4.579,4.867] | 0.5386 [0.4954,0.5818] | 0.00 [0.00,0.00] | — | 0.2958 | 41.96; 0.433 dB / 6.29° | 177.494 | 0.439 | 0.350 | 1.100 | WITHDRAWN | WITHDRAWN | WITHDRAWN | WITHDRAWN |
| multisine 7.0° d0 | M2 | 5.069 [5.022,5.117] | 0.5794 [0.5676,0.5912] | 24.55 [22.77,26.33] | — | 0.297 | 10.12; 0.185 dB / 0.978° | 119.770 | 0.439 | 0.350 | 1.100 | WITHDRAWN | WITHDRAWN | WITHDRAWN | WITHDRAWN |
| multisine 7.0° d0 | M3 | 5.069 [5.014,5.125] | 0.5794 [0.5668,0.592] | 24.55 unidentifiable | -7.5015e-08 | 0.297 | 10.12; 0.185 dB / 0.978° | 121.770 | 0.439 | 0.350 | 1.100 | WITHDRAWN | WITHDRAWN | WITHDRAWN | WITHDRAWN |
| multisine 7.0° d1 | M1 | 4.399 [3.924,4.874] | 0.4058 [0.2555,0.5562] | 0.00 [0.00,0.00] | — | 0.2571 | 381.3; 2.39 dB / 30.9° | 270.185 | 0.807 | 0.350 | 1.100 | WITHDRAWN | WITHDRAWN | WITHDRAWN | WITHDRAWN |
| multisine 7.0° d1 | M2 | 5.247 [5.124,5.37] | 0.5245 [0.4892,0.5599] | 51.87 [49.30,54.44] | — | 0.2812 | 74.72; 0.674 dB / 3.09° | 203.735 | 0.807 | 0.350 | 1.100 | WITHDRAWN | WITHDRAWN | WITHDRAWN | WITHDRAWN |
| multisine 7.0° d1 | M3 | 5.247 [5.098,5.396] | 0.5245 [0.4851,0.5639] | 51.87 unidentifiable | 1.0111e-07 | 0.2812 | 74.72; 0.674 dB / 3.09° | 205.735 | 0.807 | 0.350 | 1.100 | WITHDRAWN | WITHDRAWN | WITHDRAWN | WITHDRAWN |

## Frame-Axis Reanalysis: Before / After

Legacy values are from the prior timestamp-axis report. New values use contiguous `k` at 50 Hz; the original round3 CSVs remain unchanged. Changes are signed relative percentages, except phase residual which also gives the absolute degree delta.

| Run | ωn old→new (rad/s) | Δωn | ζ old→new | Δζ | τ M2 old→new (ms) | Δτ | phase RMS old→new (deg) | Δ phase RMS |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| chirp 3.5° d0 | 5.1160→5.1159 | -0.002% | 0.5612→0.5612 | +0.006% | 26.09→26.09 | +0.010% | 1.550→1.546 | -0.004° (-0.25%) |
| chirp 3.5° d1 | 5.5290→5.5285 | -0.009% | 0.5432→0.5432 | -0.003% | 60.45→60.45 | +0.003% | 2.240→2.235 | -0.005° (-0.21%) |
| chirp 7° d0 | 5.1880→5.1883 | +0.006% | 0.6052→0.6052 | +0.008% | 30.04→30.04 | +0.005% | 1.620→1.619 | -0.001° (-0.04%) |
| chirp 7° d1 | 5.6080→5.6084 | +0.007% | 0.5944→0.5944 | +0.004% | 63.44→63.44 | +0.001% | 2.200→2.204 | +0.004° (+0.17%) |
| multisine 3.5° d0 | 5.0530→5.0529 | -0.001% | 0.5291→0.5291 | -0.007% | 29.71→29.71 | +0.010% | 1.570→1.574 | +0.004° (+0.24%) |
| multisine 3.5° d1 | 5.6850→5.6847 | -0.005% | 0.5437→0.5437 | -0.002% | 70.82→70.82 | +0.003% | 1.430→1.429 | -0.001° (-0.07%) |
| multisine 7° d0 | 5.0690→5.0693 | +0.007% | 0.5794→0.5794 | -0.000% | 24.55→24.55 | +0.006% | 0.978→0.978 | -0.000° (-0.01%) |
| multisine 7° d1 | 5.2470→5.2472 | +0.004% | 0.5245→0.5245 | +0.002% | 51.87→51.87 | +0.008% | 3.090→3.091 | +0.001° (+0.02%) |

### chirp 3.5° d0

FRF: `logs/freq_id_round4/round3_frame_reanalysis/chirp_3.5deg_delay0/frf.csv`; actuator FRF: `logs/freq_id_round4/round3_frame_reanalysis/chirp_3.5deg_delay0/actuator_frf.csv`. Peak cross-check: ωn=4.1598 rad/s, ζ=0.5709, -3 dB bandwidth=0.9766 Hz. At 0.8 Hz, measured actuator phase=-5.929°; phase predicted from measured τ=-5.734° (−5.760° per 20 ms frame). Bode, time zoom, and coherence plots are in `freq_id_figures/`. Welch bins with coherence < 0.9 are excluded. Loop PM/GM/crossover/delay-margin fields remain WITHDRAWN: the measured reference transfer is not complementary sensitivity for this controller structure.

### chirp 3.5° d1

FRF: `logs/freq_id_round4/round3_frame_reanalysis/chirp_3.5deg_delay1/frf.csv`; actuator FRF: `logs/freq_id_round4/round3_frame_reanalysis/chirp_3.5deg_delay1/actuator_frf.csv`. Peak cross-check: ωn=5.0301 rad/s, ζ=0.5604, -3 dB bandwidth=1.0742 Hz. At 0.8 Hz, measured actuator phase=-11.887°; phase predicted from measured τ=-11.463° (−5.760° per 20 ms frame). Bode, time zoom, and coherence plots are in `freq_id_figures/`. Welch bins with coherence < 0.9 are excluded. Loop PM/GM/crossover/delay-margin fields remain WITHDRAWN: the measured reference transfer is not complementary sensitivity for this controller structure.

### chirp 7.0° d0

FRF: `logs/freq_id_round4/round3_frame_reanalysis/chirp_7deg_delay0/frf.csv`; actuator FRF: `logs/freq_id_round4/round3_frame_reanalysis/chirp_7deg_delay0/actuator_frf.csv`. Peak cross-check: ωn=4.5496 rad/s, ζ=0.5954, -3 dB bandwidth=0.9766 Hz. At 0.8 Hz, measured actuator phase=-5.915°; phase predicted from measured τ=-5.734° (−5.760° per 20 ms frame). Bode, time zoom, and coherence plots are in `freq_id_figures/`. Welch bins with coherence < 0.9 are excluded. Loop PM/GM/crossover/delay-margin fields remain WITHDRAWN: the measured reference transfer is not complementary sensitivity for this controller structure.

### chirp 7.0° d1

FRF: `logs/freq_id_round4/round3_frame_reanalysis/chirp_7deg_delay1/frf.csv`; actuator FRF: `logs/freq_id_round4/round3_frame_reanalysis/chirp_7deg_delay1/actuator_frf.csv`. Peak cross-check: ωn=4.4155 rad/s, ζ=0.5878, -3 dB bandwidth=1.0742 Hz. At 0.8 Hz, measured actuator phase=-11.854°; phase predicted from measured τ=-11.463° (−5.760° per 20 ms frame). Bode, time zoom, and coherence plots are in `freq_id_figures/`. Welch bins with coherence < 0.9 are excluded. Loop PM/GM/crossover/delay-margin fields remain WITHDRAWN: the measured reference transfer is not complementary sensitivity for this controller structure.

### multisine 3.5° d0

FRF: `logs/freq_id_round4/round3_frame_reanalysis/multisine_3.5deg_delay0/frf.csv`; actuator FRF: `logs/freq_id_round4/round3_frame_reanalysis/multisine_3.5deg_delay0/actuator_frf.csv`. Peak cross-check: ωn=5.0575 rad/s, ζ=0.5541, -3 dB bandwidth=1.1000 Hz. At 0.8 Hz, measured actuator phase=-5.760°; phase predicted from measured τ=-5.760° (−5.760° per 20 ms frame). Bode, time zoom, and coherence plots are in `freq_id_figures/`. Welch bins with coherence < 0.9 are excluded. Loop PM/GM/crossover/delay-margin fields remain WITHDRAWN: the measured reference transfer is not complementary sensitivity for this controller structure.

### multisine 3.5° d1

FRF: `logs/freq_id_round4/round3_frame_reanalysis/multisine_3.5deg_delay1/frf.csv`; actuator FRF: `logs/freq_id_round4/round3_frame_reanalysis/multisine_3.5deg_delay1/actuator_frf.csv`. Peak cross-check: ωn=6.5512 rad/s, ζ=0.5783, -3 dB bandwidth=1.3000 Hz. At 0.8 Hz, measured actuator phase=-11.521°; phase predicted from measured τ=-11.520° (−5.760° per 20 ms frame). Bode, time zoom, and coherence plots are in `freq_id_figures/`. Welch bins with coherence < 0.9 are excluded. Loop PM/GM/crossover/delay-margin fields remain WITHDRAWN: the measured reference transfer is not complementary sensitivity for this controller structure.

### multisine 7.0° d0

FRF: `logs/freq_id_round4/round3_frame_reanalysis/multisine_7deg_delay0/frf.csv`; actuator FRF: `logs/freq_id_round4/round3_frame_reanalysis/multisine_7deg_delay0/actuator_frf.csv`. Peak cross-check: ωn=3.9487 rad/s, ζ=0.5873, -3 dB bandwidth=1.1000 Hz. At 0.8 Hz, measured actuator phase=-5.760°; phase predicted from measured τ=-5.760° (−5.760° per 20 ms frame). Bode, time zoom, and coherence plots are in `freq_id_figures/`. Welch bins with coherence < 0.9 are excluded. Loop PM/GM/crossover/delay-margin fields remain WITHDRAWN: the measured reference transfer is not complementary sensitivity for this controller structure.

### multisine 7.0° d1

FRF: `logs/freq_id_round4/round3_frame_reanalysis/multisine_7deg_delay1/frf.csv`; actuator FRF: `logs/freq_id_round4/round3_frame_reanalysis/multisine_7deg_delay1/actuator_frf.csv`. Peak cross-check: ωn=3.4270 rad/s, ζ=0.5423, -3 dB bandwidth=1.1000 Hz. At 0.8 Hz, measured actuator phase=-11.520°; phase predicted from measured τ=-11.520° (−5.760° per 20 ms frame). Bode, time zoom, and coherence plots are in `freq_id_figures/`. Welch bins with coherence < 0.9 are excluded. Loop PM/GM/crossover/delay-margin fields remain WITHDRAWN: the measured reference transfer is not complementary sensitivity for this controller structure.

## A/B Delay Checks

The previously reported loop PM, gain crossover, GM, and delay margin are WITHDRAWN. They depended on `T_ry/(1-T_ry)`, which is invalid when derivative action is applied to filtered measured rate. No replacement loop-margin values are calculated from these data. Closed-loop pole fits, closed-loop FRF peak and bandwidth remain direct measurements. Actuator-only phase and delay from `tau_x_applied/tau_x_cmd` are independent and remain reportable.

| Method | Amplitude | Δζ (delay1-delay0) | ΔMr (dB) | Δ actuator phase at 0.8 Hz (deg) | measured τ A/B (ms) |
|---|---:|---:|---:|---:|---:|
| chirp | 3.5° | -0.01805 | 0.08578 | -5.958 | 19.910/39.803 |
| chirp | 7° | -0.01082 | 0.05137 | -5.939 | 19.910/39.804 |
| multisine | 3.5° | 0.01463 | -0.1957 | -5.761 | 20.000/40.000 |
| multisine | 7° | -0.05489 | 0.3677 | -5.760 | 20.000/40.000 |

### Linearity and Method Consistency

Point-estimate thresholds and CI overlap are reported separately. Δωn < 5% and Δζ < 10% point-estimate limits determine consistency; CI overlap is diagnostic only. Jacobian CIs include fit uncertainty conditional on estimated FRF variance, not run-to-run variability.

| Comparison | Delay frames | ωn difference | ωn point check | ωn CI overlap (diagnostic) | ζ difference | ζ point check | ζ CI overlap (diagnostic) |
|---|---:|---:|---|---|---:|---|---|
| multisine 3.5° vs 7° | 0 | 0.32% | PASS | True | 9.08% | PASS | False |
| chirp 3.5° vs 7° | 0 | 1.41% | PASS | True | 7.55% | PASS | False |
| multisine vs chirp 3.5° | 0 | 1.24% | PASS | True | 5.90% | PASS | False |
| multisine vs chirp 7° | 0 | 2.32% | PASS | False | 4.36% | PASS | False |
| multisine 3.5° vs 7° | 1 | 8.00% | FAIL | False | 3.59% | PASS | True |
| chirp 3.5° vs 7° | 1 | 1.43% | PASS | True | 9.01% | PASS | False |
| multisine vs chirp 3.5° | 1 | 2.79% | PASS | True | 0.09% | PASS | True |
| multisine vs chirp 7° | 1 | 6.65% | FAIL | False | 12.50% | FAIL | False |

The requested cross-method limits are Δωn < 5% and Δζ < 10%; these point-estimate thresholds define the consistency verdict. CI overlap is reported separately as a diagnostic. The measured actuator-only delay is approximately 19.9–20.0 ms for `actuator_delay_frames=0` and 39.8–40.0 ms for `=1`; the 0.8 Hz A/B phase difference is approximately -5.94° to -5.96°. These actuator-channel measurements do not restore loop-margin identifiability from `T_ry`.
