# Roll Frequency-Domain Identification

**Invalid for parameter inference:** runtime `roll.kp=0` produced max measured `|roll|=0.000433625°`, below the required `0.027°` (100× the `2.7e-4°` noise-floor reference). With `kp=ki=0`, desired-roll excitation has no path into the actuator command; the observed roll is residual/noise. The optimizer values below are boundary/low-SNR artifacts, not an identified FRF; do not use their `ωn`, `ζ`, `τ`, or `Kdc`. Only the raw run and quality measurements are retained. Per the stop condition, no 7° run was performed; increasing reference amplitude would not repair this structural loss of excitation.

Reproduction: `python3 src/auv_control/scripts/run_freq_id.py --matrix --out logs/freq_id_round3 --period 20 --seed 20261203 --timeout 1200`, followed by `python3 src/auv_control/scripts/freq_id.py --input logs/freq_id_round3 --report reports/freq_id.md`. This report reanalyzes existing logs only and does not rerun Gazebo. Each logged case used a fresh headless Gazebo process, spawn/desired depth -8 m, and the 20261203 excitation seed.

Angles are radians in raw CSV; frequency is Hz; `roll_rate` is body p in rad/s; torque is N m; `dt_actual` is the controller integration dt. CSV `t` remains a recorder-health field; spectral analysis uses `t_uniform=(k-k[0])/50.0` with `NOMINAL_FS=50.0 Hz`. Integrator freeze is in sibling `flags.csv`; rate saturation is zero because this controller has no roll-rate limiter.

## Run Quality

| Run | Rows | max \|roll\| (deg) | command peak (deg) | multisine CF | recorder Δt min/max (s) | missing intervals | torque/rate saturation frames | AW-frozen frames | τ measured (ms, approx 95% CI) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| multisine 3.5° delay=1 | 5001 | 0.000 | 3.508 | 1.811 | 0.019000/0.021000 | 0 | 0/0 | 0 | 37.70 ± 2.24 |

Recorder timestamp intervals span 19–21 ms. This jitter is a recorder-health statistic only: frame indices are continuous, controller `dt_actual` is 20 ms, and the recorder timestamps do not enter spectral calculations. The actuator-delay interval for multisine comes from phase-line regression; ±0.00 ms is numerical residual, not a statistical uncertainty bound. Chirp intervals are approximate regression intervals with correlated Welch bins.

## Fits

**Correction: loop margins are withdrawn.** The recorded reference transfer `T_ry=roll/desired_roll` is not complementary sensitivity because D acts on filtered measured rate. Therefore `T_ry/(1-T_ry)` is not loop gain; PM, GM, gain crossover, and delay margin are not calculated or plotted. This does not invalidate the closed-loop denominator fit: fitted `ωn` and `ζ` remain closed-loop pole estimates, and `-3 dB BW`, `Mr`, and `fr` are directly read from the measured closed-loop FRF. `Kdc` is fitted explicitly because hydrostatic stiffness attenuates low-frequency tracking. M2 is compared with M1; M3 is retained for AIC comparison. Jacobian CIs are conditional fit uncertainty and exclude run-to-run variation.

| Run | model | ωn (rad/s, 95% CI) | ζ (95% CI) | τ (ms, 95% CI) | M3 zero b (s) | Kdc | weighted complex RMS; magnitude/phase RMS | AIC | Mr (dB) | fr (Hz) | -3 dB BW (Hz) | ~~PM (deg)~~ WITHDRAWN | ~~ωc (rad/s)~~ WITHDRAWN | ~~GM (dB)~~ WITHDRAWN | ~~delay margin (ms)~~ WITHDRAWN |
|---|---|---|---|---|---:|---:|---|---:|---:|---:|---:|---|---|---|---|
| multisine 3.5° d1 | M1 | 0.1 [-0.745,0.945] | 3 [-27.05,33.05] | 0.00 [0.00,0.00] | — | 0.02 | 4.815; 13.8 dB / 112° | 86.566 | -57.786 | 0.300 | 0.050 | WITHDRAWN | WITHDRAWN | WITHDRAWN | WITHDRAWN |
| multisine 3.5° d1 | M2 | 0.1 [-0.7566,0.9566] | 3 [-27.48,33.48] | 115.19 [-1010.33,1240.72] | — | 0.02 | 4.814; 13.8 dB / 72.5° | 88.559 | -57.786 | 0.300 | 0.050 | WITHDRAWN | WITHDRAWN | WITHDRAWN | WITHDRAWN |
| multisine 3.5° d1 | M3 | 0.1 [-0.7716,0.9716] | 3 [-28.04,34.04] | 115.02 unidentifiable | -9.8793e-06 | 0.02 | 4.814; 13.8 dB / 72.5° | 90.559 | -57.786 | 0.300 | 0.050 | WITHDRAWN | WITHDRAWN | WITHDRAWN | WITHDRAWN |

### multisine 3.5° d1

FRF: `logs/freq_id_round4/kp0_multisine_3p5_derived/kp0_multisine_3p5/frf.csv`; actuator FRF: `logs/freq_id_round4/kp0_multisine_3p5_derived/kp0_multisine_3p5/actuator_frf.csv`. Peak cross-check is not identifiable. The shared `reports/freq_id_figures/` directory was regenerated from the round3 data after this low-SNR run; no plot from this invalid fit is cited. Loop PM/GM/crossover/delay-margin fields remain WITHDRAWN.

## A/B Delay Checks

The previously reported loop PM, gain crossover, GM, and delay margin are WITHDRAWN. They depended on `T_ry/(1-T_ry)`, which is invalid when derivative action is applied to filtered measured rate. No replacement loop-margin values are calculated from these data. Closed-loop pole fits, closed-loop FRF peak and bandwidth remain direct measurements. Actuator-only phase and delay from `tau_x_applied/tau_x_cmd` are independent and remain reportable.

| Method | Amplitude | Δζ (delay1-delay0) | ΔMr (dB) | Δ actuator phase at 0.8 Hz (deg) | measured τ A/B (ms) |
|---|---:|---:|---:|---:|---:|

### Linearity and Method Consistency

Point-estimate thresholds and CI overlap are reported separately. Δωn < 5% and Δζ < 10% point-estimate limits determine consistency; CI overlap is diagnostic only. Jacobian CIs include fit uncertainty conditional on estimated FRF variance, not run-to-run variability.

| Comparison | Delay frames | ωn difference | ωn point check | ωn CI overlap (diagnostic) | ζ difference | ζ point check | ζ CI overlap (diagnostic) |
|---|---:|---:|---|---|---:|---|---|

The requested cross-method limits are Δωn < 5% and Δζ < 10%; these point-estimate thresholds define the consistency verdict. CI overlap is reported separately as a diagnostic. The measured actuator-only delay is approximately 19.9–20.0 ms for `actuator_delay_frames=0` and 39.8–40.0 ms for `=1`; the 0.8 Hz A/B phase difference is approximately -5.94° to -5.96°. These actuator-channel measurements do not restore loop-margin identifiability from `T_ry`.
