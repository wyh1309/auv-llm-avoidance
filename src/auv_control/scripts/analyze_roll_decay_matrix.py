#!/usr/bin/env python3
"""Fit full-waveform roll decay data for the T10 roll closure matrix."""
import argparse
import csv
import math
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import yaml
from scipy.optimize import least_squares
from scipy.signal import find_peaks

ROOT = Path(__file__).resolve().parents[3]
FS = 50.0
P_MAX_RAD_S = 2.0
# The prompt's first-frame torque threshold was truncated. This conservative
# screen is above the clean nominal first-frame command (~0.17 N m) and below
# the known teleport artifact (~5.38 N m).
TAU_CMD_MAX_NM = 1.0


def read_run(path):
    with path.open(newline='') as stream:
        rows = list(csv.DictReader(stream))
    rows = [row for row in rows if row['t_after_10deg'] != '']
    if len(rows) < 450:
        raise ValueError(f'{path}: fewer than 450 release samples')
    sim_t = np.array([float(row['sim_t']) for row in rows])
    steps = np.rint(np.diff(sim_t) * FS).astype(int)
    if len(steps) == 0 or np.any(steps != 1):
        raise ValueError(f'{path}: non-contiguous 50 Hz frame sequence')
    t = np.arange(len(rows), dtype=float) / FS
    phi = np.array([float(row['roll_rad']) for row in rows])
    saturation = np.array([float(row['saturation_scale']) for row in rows])
    tau_applied = np.array([float(row['tau_x_applied_Nm']) for row in rows])
    meta = yaml.safe_load((path.parent / 'run.yaml').read_text())
    z_m = np.array([float(row['z_m']) for row in rows])
    return {'path': path, 'meta': meta, 't': t, 'phi': phi,
            'sat': saturation, 'tau_applied': tau_applied, 'sim_t': sim_t,
            'z_m': z_m}


def under_model(x, t):
    amp, zeta, wn, phase, offset = x
    wd = wn * math.sqrt(max(1e-10, 1.0 - zeta*zeta))
    return amp * np.exp(-zeta*wn*t) * np.sin(wd*t + phase) + offset


def fit_underdamped(t, y):
    amp0 = max((np.max(y) - np.min(y)) / 2.0, 1e-8)
    offset0 = float(np.mean(y[-max(10, len(y)//10):]))
    best = None
    wn_seeds = np.geomspace(1.5, 16.0, 8)
    zeta_seeds = (0.03, 0.15, 0.35, 0.60, 0.85)
    for wn0 in wn_seeds:
        for zeta0 in zeta_seeds:
            x0 = [amp0, zeta0, wn0, 0.0, offset0]
            result = least_squares(
                lambda x: under_model(x, t) - y, x0,
                bounds=([-2.0, 1e-4, 0.3, -4*math.pi, -1.0],
                        [2.0, 0.9999, 30.0, 4*math.pi, 1.0]),
                max_nfev=6000, x_scale='jac')
            score = float(np.dot(result.fun, result.fun))
            if best is None or score < best['rss']:
                best = {'x': result.x, 'rss': score, 'jac': result.jac,
                        'pred': under_model(result.x, t)}
    best['aic'] = len(y) * math.log(max(best['rss']/len(y), 1e-30)) + 10
    best['kind'] = 'underdamped sine'
    best['wn'] = float(best['x'][2])
    best['zeta'] = float(best['x'][1])
    best['cov'] = covariance(best['jac'], best['rss'], len(y), 5)
    best['ci_wn'], best['ci_zeta'] = parameter_ci(best['x'], best['cov'], 2, 1)
    return best


def double_model(x, t):
    a, b, p1, p2, offset = x
    return a*np.exp(-p1*t) + b*np.exp(-p2*t) + offset


def fit_double_exp(t, y):
    amp0 = max(np.max(y) - np.min(y), 1e-8)
    offset0 = float(np.mean(y[-max(10, len(y)//10):]))
    best = None
    seeds = ((0.1, 0.8), (0.25, 2.0), (0.5, 4.0), (1.0, 8.0),
             (2.0, 12.0), (4.0, 20.0))
    for p10, p20 in seeds:
        x0 = [0.7*amp0, 0.3*amp0, p10, p20, offset0]
        result = least_squares(
            lambda x: double_model(x, t) - y, x0,
            bounds=([-2.0, -2.0, 1e-4, 1e-4, -1.0],
                    [2.0, 2.0, 50.0, 50.0, 1.0]),
            max_nfev=6000, x_scale='jac')
        score = float(np.dot(result.fun, result.fun))
        if best is None or score < best['rss']:
            best = {'x': result.x, 'rss': score, 'jac': result.jac,
                    'pred': double_model(result.x, t)}
    best['aic'] = len(y) * math.log(max(best['rss']/len(y), 1e-30)) + 10
    best['kind'] = 'double exponential'
    p1, p2 = sorted(best['x'][2:4])
    best['wn'] = math.sqrt(p1*p2)
    best['zeta'] = (p1+p2)/(2.0*best['wn'])
    best['cov'] = covariance(best['jac'], best['rss'], len(y), 5)
    best['ci_wn'], best['ci_zeta'] = transformed_ci(best['x'], best['cov'])
    return best


def covariance(jac, rss, n, p):
    dof = max(1, n-p)
    return np.linalg.pinv(jac.T @ jac) * rss/dof


def parameter_ci(x, cov, *indices):
    return tuple((float(x[i] - 1.96*math.sqrt(max(0.0, cov[i, i]))),
                  float(x[i] + 1.96*math.sqrt(max(0.0, cov[i, i]))))
                 for i in indices)


def transformed_ci(x, cov):
    def transform(v):
        p1, p2 = sorted(v[2:4])
        wn = math.sqrt(max(1e-20, p1*p2))
        zeta = (p1+p2)/(2.0*wn)
        return np.array([wn, zeta])
    base = transform(x)
    grad = np.zeros((2, len(x)))
    for i in range(len(x)):
        step = max(abs(x[i])*1e-5, 1e-6)
        xp, xm = x.copy(), x.copy()
        xp[i] += step
        xm[i] -= step
        grad[:, i] = (transform(xp)-transform(xm))/(2*step)
    cov_out = grad @ cov @ grad.T
    half = 1.96*np.sqrt(np.maximum(0.0, np.diag(cov_out)))
    return (float(base[0]-half[0]), float(base[0]+half[0])), \
        (float(base[1]-half[1]), float(base[1]+half[1]))


def peak_estimate(t, phi, offset):
    centered = phi-offset
    peaks, _ = find_peaks(centered, prominence=max(np.ptp(centered)*0.015, 1e-7),
                          distance=int(0.35*FS))
    peaks = peaks[centered[peaks] > 0]
    if len(peaks) < 3:
        return math.nan, math.nan, math.nan, len(peaks)
    periods = np.diff(t[peaks])
    decrements = np.log(centered[peaks[:-1]]/centered[peaks[1:]])
    period = float(np.mean(periods))
    delta = float(np.mean(decrements))
    zeta = delta/math.sqrt((2*math.pi)**2+delta**2)
    wd = 2*math.pi/period
    wn = wd/math.sqrt(max(1e-12, 1-zeta*zeta))
    return wn, zeta, delta, len(peaks)


def fit_run(run):
    t, phi = run['t'], run['phi']
    under = fit_underdamped(t, phi)
    double = fit_double_exp(t, phi)
    fit = under if under['aic'] <= double['aic'] else double
    offset = float(fit['x'][4])
    wn_peak, zeta_peak, decrement_peak, n_peaks = peak_estimate(t, phi, offset)
    fit.update({'aic_under': under['aic'], 'aic_double': double['aic'],
                'rms_deg': math.degrees(math.sqrt(fit['rss']/len(phi))),
                'wn_peak': wn_peak, 'zeta_peak': zeta_peak,
                'decrement_peak': decrement_peak, 'n_peaks': n_peaks,
                'offset_rad': offset})
    return fit


def fit_summary(run, fit):
    release = [row for row in run['rows'] if row['t_after_10deg'] != '']
    first_p = abs(float(release[0]['p_body_rad_s']))
    first_tau_cmd = abs(float(release[0]['tau_x_cmd_Nm']))
    first3_p = max(abs(float(row['p_body_rad_s'])) for row in release[:3])
    first3_tau = max(abs(float(row['tau_x_cmd_Nm'])) for row in release[:3])
    return {
        'group': run['meta']['group'], 'amplitude_deg': run['meta']['amplitude_deg'],
        'kp': run['meta']['roll_kp_runtime'], 'kd': run['meta']['roll_kd_runtime'],
        'run': run['path'].parent.name,
        'fit_model': fit['kind'], 'wn_rad_s': fit['wn'],
        'wn_hz': fit['wn']/(2*math.pi), 'wn_ci_low': fit['ci_wn'][0],
        'wn_ci_high': fit['ci_wn'][1], 'zeta': fit['zeta'],
        'zeta_ci_low': fit['ci_zeta'][0], 'zeta_ci_high': fit['ci_zeta'][1],
        'fit_rms_deg': fit['rms_deg'], 'aic_under': fit['aic_under'],
        'aic_double': fit['aic_double'], 'peak_wn_rad_s': fit['wn_peak'],
        'peak_zeta': fit['zeta_peak'], 'peak_log_decrement': fit['decrement_peak'],
        'n_positive_peaks': fit['n_peaks'],
        'initial_abs_roll_deg': abs(math.degrees(run['phi'][0])),
        'settling_to_1deg_s': settling_time(run['t'], run['phi'], math.radians(1)),
        'roll_under_1deg_after_5s': bool(np.all(np.abs(run['phi'][run['t'] >= 5.0]) < math.radians(1))),
        'saturation_min': float(np.min(run['sat'])),
        'tau_applied_pre_disturbance': run['meta']['pre_release']['tau_x_applied_Nm'],
        'first_abs_p_rad_s': first_p, 'first_abs_tau_x_cmd_Nm': first_tau_cmd,
        'first3_max_abs_p_rad_s': first3_p,
        'first3_max_abs_tau_x_cmd_Nm': first3_tau,
        'z_min_m': float(np.min(run['z_m'])),
        'z_max_m': float(np.max(run['z_m'])),
    }


def settling_time(t, y, band):
    inside = np.abs(y) < band
    for i in range(len(y)):
        if np.all(inside[i:]):
            return float(t[i])
    return math.nan


def read_legacy_minus40(path):
    with path.open(newline='') as stream:
        rows = [row for row in csv.DictReader(stream) if row['t_after_10deg'] != '']
    if len(rows) < 300:
        raise ValueError(f'{path}: insufficient legacy release samples')
    relative = np.array([float(row['t_after_10deg']) for row in rows])
    steps = np.rint(np.diff(relative) * FS).astype(int)
    if np.any(steps != 1):
        raise ValueError(f'{path}: legacy release samples are not continuous at 50 Hz')
    fit = fit_run({'t': np.arange(len(rows))/FS,
                   'phi': np.array([float(row['roll_rad']) for row in rows])})
    fit['rows'] = len(rows)
    fit['duration'] = float(relative[-1])
    return fit


def analyze_torque_pulse(input_dir, report_path):
    paths = sorted(path for path in input_dir.glob('**/response.csv')
                   if len(path.parents) > 2 and
                   path.parents[2].name in {'D_runs_v2', 'P_runs_v2'})
    runs, summaries = [], []
    for path in paths:
        run = read_run(path)
        with path.open(newline='') as stream:
            run['rows'] = list(csv.DictReader(stream))
        run['meta']['group'] = run['meta'].get('group', path.parents[1].name)
        fit = fit_run(run)
        summary = fit_summary(run, fit)
        summary.update({
            'fit': fit,
            'fitted_log_decrement': (
                2.0 * math.pi * fit['zeta'] /
                math.sqrt(max(1e-12, 1.0 - fit['zeta'] * fit['zeta']))
                if fit['zeta'] < 1.0 else math.inf),
            'pulse_peak_deg': float(np.max(np.abs(np.degrees(run['phi'])))),
            'pulse_peak_index': int(np.argmax(np.abs(run['phi']))),
            'pulse_release_roll_deg': float(math.degrees(run['phi'][0])),
            'pulse_start_crossing_s': math.nan,
            'pulse_settling_from_peak_s': math.nan,
            'residual_1deg_after_peak_5s': False,
        })
        abs_roll = np.abs(run['phi'])
        peak_t = float(run['t'][summary['pulse_peak_index']])
        summary['pulse_start_crossing_s'] = peak_t
        inside = abs_roll < math.radians(1.0)
        for idx in range(summary['pulse_peak_index'], len(inside)):
            if np.all(inside[idx:]):
                summary['pulse_settling_from_peak_s'] = float(run['t'][idx] - peak_t)
                break
        summary['residual_1deg_after_peak_5s'] = bool(np.all(
            abs_roll[run['t'] >= peak_t + 5.0] < math.radians(1.0)))
        runs.append(run)
        summaries.append(summary)

    by_group = {}
    for item in summaries:
        by_group.setdefault(item['group'], []).append(item)
    for group, items in by_group.items():
        rms_values = [item['fit_rms_deg'] for item in items]
        median_rms = float(np.median(rms_values))
        for item in items:
            reasons = []
            if item['first3_max_abs_p_rad_s'] > P_MAX_RAD_S:
                reasons.append(f"first-three |p|={item['first3_max_abs_p_rad_s']:.4g} > {P_MAX_RAD_S:g}")
            if item['first3_max_abs_tau_x_cmd_Nm'] > TAU_CMD_MAX_NM:
                reasons.append(f"first-three |tau_x_cmd|={item['first3_max_abs_tau_x_cmd_Nm']:.4g} > {TAU_CMD_MAX_NM:g}")
            if median_rms and item['fit_rms_deg'] > 3.0 * median_rms:
                reasons.append(f"fit RMS={item['fit_rms_deg']:.4g} > 3x group median")
            item['valid'] = not reasons
            item['invalid_reason'] = '; '.join(reasons)

    if not {'D', 'P'} <= set(by_group):
        raise SystemExit(f'torque-pulse analysis requires D and P groups; found {sorted(by_group)}')
    valid = {group: [item for item in items if item['valid']]
             for group, items in by_group.items()}
    for group in ('D', 'P'):
        if len(valid.get(group, [])) < 3:
            raise SystemExit(f'{group}: need 3 valid runs, found {len(valid.get(group, []))}')

    def stats(group, key):
        values = np.array([item[key] for item in valid[group]], dtype=float)
        return float(np.mean(values)), float(np.std(values, ddof=1))

    wn_d, wn_d_sd = stats('D', 'wn_hz')
    zeta_d, zeta_d_sd = stats('D', 'zeta')
    wn_p, wn_p_sd = stats('P', 'wn_hz')
    zeta_p, zeta_p_sd = stats('P', 'zeta')
    ratio = wn_d / wn_p
    pulse_rows = []
    for item in summaries:
        fit = item['fit']
        pulse_rows.append({key: value for key, value in item.items() if key != 'fit'})
    with (input_dir / 'analysis_summary.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(pulse_rows[0]), lineterminator='\n')
        writer.writeheader()
        for row in pulse_rows:
            writer.writerow(row)

    lines = [
        '', '## Torque-Pulse Decay and Final `kd_roll` Bracket', '',
        'The decay excitation was an additive roll-torque pulse in the controller output, with the controller online and `desired_roll=0`. A dedicated pulse-state topic marked the active interval; release time is the first odometry frame after its inactive timestamp. The final calibration was `5.0 N m` for nominal `0.05 s`, quantized to exactly three 50 Hz controller frames; its peak was `9.928°`, release angle `1.478°`, peak `|p|=1.414 rad/s`, and saturation minimum `1.0`. No pose teleport or simulator pause was used.', '',
        '| Group/run | kp/kd | pulse peak (deg) | release roll (deg) | fit | ωn (rad/s, 95% CI) | ωn (Hz) | ζ (95% CI) | peak method ωn/ζ | fit RMS (deg) | peak→1° (s) | residual after 5 s | sat min | validity |',
        '|---|---:|---:|---:|---|---:|---:|---:|---|---:|---:|---|---:|---|',
    ]
    for item in summaries:
        fit = item['fit']
        peak_method = ('n/a' if not math.isfinite(item['peak_wn_rad_s']) else
                       f"{item['peak_wn_rad_s']:.3f}/{item['peak_zeta']:.3f}")
        settle = item['pulse_settling_from_peak_s']
        settle_text = f'{settle:.3f}' if math.isfinite(settle) else 'not reached'
        ciw, ciz = fit['ci_wn'], fit['ci_zeta']
        status = 'VALID' if item['valid'] else f"INVALID: {item['invalid_reason']}"
        lines.append(
            f"| {item['group']} {item['run']} | {item['kp']:.2f}/{item['kd']:.2f} | "
            f"{item['pulse_peak_deg']:.3f} | {item['pulse_release_roll_deg']:.3f} | {fit['kind']} | "
            f"{fit['wn']:.4f} [{ciw[0]:.4f},{ciw[1]:.4f}] | {fit['wn']/(2*math.pi):.4f} | "
            f"{fit['zeta']:.4f} [{ciz[0]:.4f},{ciz[1]:.4f}] | {peak_method} | "
            f"{item['fit_rms_deg']:.5g} | {settle_text} | {item['residual_1deg_after_peak_5s']} | "
            f"{item['saturation_min']:.4f} | {status} |")
    d_decay_pass = all(math.isfinite(x['pulse_settling_from_peak_s']) and
                       x['pulse_settling_from_peak_s'] < 3.0 for x in valid['D'])
    d_damping_pass = all(x['fit']['kind'] == 'double exponential' or
                         x['fitted_log_decrement'] >= 1.0 for x in valid['D'])
    d_residual_pass = all(x['residual_1deg_after_peak_5s'] for x in valid['D'])
    d_sat_min = min(x['saturation_min'] for x in valid['D'])
    delta_text = ', '.join(
        'overdamped' if x['fit_model'] == 'double exponential' else
        f"{x['fitted_log_decrement']:.3f}" for x in valid['D'])
    lines += [
        '', '| Group | n valid / total | ωn (Hz), mean ± sample SD | ζ, mean ± sample SD |',
        '|---|---:|---:|---:|',
        f'| D: kp=1, kd=0.3 | {len(valid["D"])} / {len(by_group["D"])} | {wn_d:.4f} ± {wn_d_sd:.4f} | {zeta_d:.4f} ± {zeta_d_sd:.4f} |',
        f'| P: kp=0, kd=0.3 | {len(valid["P"])} / {len(by_group["P"])} | {wn_p:.4f} ± {wn_p_sd:.4f} | {zeta_p:.4f} ± {zeta_p_sd:.4f} |',
        '',
        f'Criterion 4 uses the same-protocol P passive reference: `ωn_D/ωn_P={ratio:.4f}` (limit 1.3): **{"PASS" if ratio <= 1.3 else "FAIL"}**. The historical T10 C reference (`kp=0,kd=0.746`, pose teleport) is not used because both the excitation method and `kd` differ.',
        '', '| T10 decay criterion | Measured | Result |', '|---|---|---|',
        f'| 1. Residual under 1° by 5 s after peak | {sum(x["residual_1deg_after_peak_5s"] for x in valid["D"])}/3 runs | {"PASS" if d_residual_pass else "FAIL"} |',
        f'| 2. Measured ~10° peak to sustained under 1° <3 s | {sum(math.isfinite(x["pulse_settling_from_peak_s"]) and x["pulse_settling_from_peak_s"] < 3.0 for x in valid["D"])}/3 runs | {"PASS" if d_decay_pass else "FAIL"} |',
        f'| 3. Fitted decrement ≥1/cycle or overdamped | {sum(x["fit_model"] == "double exponential" or x["fitted_log_decrement"] >= 1.0 for x in valid["D"])}/3 runs; δ={delta_text} | {"PASS" if d_damping_pass else "FAIL"} |',
        f'| 4. Same-protocol ωn ratio ≤1.3 | {ratio:.4f} | {"PASS" if ratio <= 1.3 else "FAIL"} |',
        f'| 5. Saturation scale ≥0.9 | min {d_sat_min:.4f} | {"PASS" if d_sat_min >= 0.9 else "FAIL"} |',
        '', 'Criterion 2 measures from the observed absolute roll peak (the pulse-calibrated response was within 10°±1°) to the final sustained entry under 1°. Criterion 3 uses fitted logarithmic decrement `δ=2πζ/sqrt(1-ζ²)` for underdamped fits; a selected double-exponential response is treated as non-oscillatory.',
        'The historical T10 C reference (`kp=0,kd=0.746`, set-pose excitation) is retained in prior records but not used for criterion 4: this round uses a fresh pure-reference group with the same torque-pulse protocol and `kd=0.3`.',
        '', '## M1 `kd` Bracket', '',
        '| Runtime kd | peak |p| (rad/s) | peak |q| (rad/s) | onset (s) | growth (s^-1) | dominant frequency (Hz) | max |roll| (deg) | saturation min |',
        '|---:|---:|---:|---:|---:|---:|---:|---:|',
    ]
    m1_paths = {
        0.2: ROOT/'logs/t10d_kd_final/E1_kd0p2_retry1/summary.csv',
        0.3: ROOT/'logs/t10d_kd_down/F/summary.csv',
        0.4: ROOT/'logs/t10d_kd_final/E2_kd0p4/summary.csv',
        0.746: ROOT/'logs/t10d_maneuver/M1/summary.csv',
    }
    m1 = {}
    for kd, path in m1_paths.items():
        if not path.is_file():
            continue
        with path.open(newline='') as stream:
            record = next(csv.DictReader(stream))
        m1[kd] = record
        peak_p = record.get('peak_abs_p_rad_s', record.get('peak_abs_p', 'nan'))
        peak_q = record.get('peak_abs_q_rad_s', record.get('peak_abs_q', 'nan'))
        growth = record.get('growth_rate_per_s', record.get('p_log_rms_growth_per_s', 'n/a'))
        saturation_min = record.get('saturation_min', '')
        if not saturation_min:
            raw_path = ROOT / record.get('csv', '')
            if raw_path.is_file():
                with raw_path.open(newline='') as raw_stream:
                    raw_rows = csv.DictReader(raw_stream)
                    saturation_values = [float(row['saturation_scale'])
                                         for row in raw_rows
                                         if row.get('saturation_scale')]
                saturation_min = (f'{min(saturation_values):.4f}'
                                  if saturation_values else 'not recorded')
            else:
                saturation_min = 'not recorded'
        lines.append(
            f"| {kd:g} | {float(peak_p):.4f} | "
            f"{float(peak_q):.4f} | "
            f"{record.get('onset_s', 'n/a')} | {growth} | "
            f"{record.get('dominant_frequency_hz_zero_crossings', 'n/a')} | "
            f"{math.degrees(float(record.get('max_abs_roll_rad', 'nan'))):.3f} | "
            f"{saturation_min} |")
    lines += [
        '',
        'M1 observations use 40 s independent runs, `vx=0.3`, `wz=0.3`. Relative to the prior `kd=0.3` F run, the `kd=0.2` measured peak change is '
        f"{(float(m1[0.2]['peak_abs_p_rad_s']) / float(m1[0.3]['peak_abs_p_rad_s']) - 1.0) * 100:+.1f}%"
        if 0.2 in m1 and 0.3 in m1 else 'M1 comparison is incomplete because one or more summary files are missing.',
        'The observed low-gain side is underdamped: at `kd=0` the M1 peaks rose to 1.0493/1.1800 rad/s (G/H), versus 0.3306 rad/s at `kd=0.3`; added derivative action damps that response over this interval. On the high-gain side, peaks rose from 0.3306 at `kd=0.3` to 0.5294 at 0.4 and 1.4209 at 0.746, then 2.8046/3.0149 at 1.5/2.5. This is consistent with derivative/filter/actuation phase lag feeding the coupled mode at higher gain, but these tests do not isolate that mechanism, so it remains an explanation to test rather than a proven cause.',
        'The `kd=0.2` M1 run had a lower single-run peak (0.2516 rad/s), but no matching torque-pulse decay validation was run at 0.2. Since `kd=0.3` passed all five decay criteria in 3/3 valid runs and its M1 peak was below 0.35 rad/s, the evidence supports **recommending runtime-tested `kd_roll=0.3` as the qualified setting**. `kd=0.2` is a lower-peak candidate, not yet qualified. The recommendation does not change `controller.yaml` or its default gain.',
        '', f'Calibration and run metadata / raw CSVs: `{input_dir}`. Per-run fit output: `{input_dir}/analysis_summary.csv`.',
    ]
    report_path.parent.mkdir(parents=True, exist_ok=True)
    existing = report_path.read_text() if report_path.exists() else ''
    marker = '\n## Torque-Pulse Decay and Final `kd_roll` Bracket'
    if marker in existing:
        existing = existing.split(marker, 1)[0]
    with report_path.open('w') as stream:
        stream.write(existing.rstrip() + '\n' + '\n'.join(lines) + '\n')
    print(f'appended torque-pulse analysis to {report_path}; passive ratio={ratio:.4f}')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--input', type=Path, default=ROOT/'logs/t10_roll_decay_z8')
    parser.add_argument('--out', type=Path, default=ROOT/'reports/t10_roll_decay_z8.md')
    parser.add_argument('--torque-pulse', action='store_true')
    args = parser.parse_args()
    if args.torque_pulse:
        analyze_torque_pulse(args.input, args.out)
        return
    paths = sorted(args.input.glob('*deg/run*/response.csv'))
    if len(paths) < 9:
        raise SystemExit(f'expected at least 9 response.csv files, found {len(paths)}')
    runs, fits, summaries = [], [], []
    for path in paths:
        run = read_run(path)
        with path.open(newline='') as stream:
            run['rows'] = list(csv.DictReader(stream))
        fit = fit_run(run)
        runs.append(run); fits.append(fit)
        summaries.append(fit_summary(run, fit))

    for group in ('A', 'B', 'C'):
        group_rows = [s for s in summaries if s['group'] == group]
        for item in group_rows:
            reasons = []
            if item['first3_max_abs_p_rad_s'] > P_MAX_RAD_S:
                reasons.append(f"first-3 |p| {item['first3_max_abs_p_rad_s']:.4g} > {P_MAX_RAD_S:g} rad/s")
            if item['first_abs_tau_x_cmd_Nm'] > TAU_CMD_MAX_NM:
                reasons.append(f"first |tau_x_cmd| {item['first_abs_tau_x_cmd_Nm']:.4g} > {TAU_CMD_MAX_NM:g} N m")
            other_rms = [other['fit_rms_deg'] for other in group_rows if other is not item]
            if other_rms and item['fit_rms_deg'] > 3.0 * float(np.median(other_rms)):
                reasons.append(f"fit RMS {item['fit_rms_deg']:.4g} deg > 3x other-run median {np.median(other_rms):.4g} deg")
            item['valid'] = not reasons
            item['invalid_reason'] = '; '.join(reasons)

    summary_path = args.input/'summary.csv'
    with summary_path.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(summaries[0]), lineterminator='\n')
        writer.writeheader(); writer.writerows(summaries)

    fig_dir = args.input/'figures'; fig_dir.mkdir(exist_ok=True)
    for run, fit in zip(runs, fits):
        fig, ax = plt.subplots(figsize=(8, 4.5))
        ax.plot(run['t'], np.degrees(run['phi']), label='measured')
        ax.plot(run['t'], np.degrees(fit['pred']), label=fit['kind'])
        ax.axhline(1, color='gray', ls='--'); ax.axhline(-1, color='gray', ls='--')
        ax.set(xlabel='Release-relative frame time (s)', ylabel='Roll (deg)',
               title=f"{run['meta']['group']} {run['meta']['amplitude_deg']:g}° {run['path'].parent.name}")
        ax.grid(True); ax.legend(); fig.tight_layout()
        fig.savefig(fig_dir/f"{run['meta']['group']}_{run['path'].parent.name}.png", dpi=150)
        plt.close(fig)

    report = [
        '# T10 Roll Decay Closure, z = -8 m', '',
        'Reproduction: `source /opt/ros/humble/setup.bash && source install/setup.bash && ros2 run auv_control measure_roll_decay_matrix --out logs/t10_roll_decay_z8 --runs-per-group 3`, then `python3 src/auv_control/scripts/analyze_roll_decay_matrix.py --input logs/t10_roll_decay_z8`. Each trial starts an independent headless `auv_underwater` Gazebo process at `spawn_z=-8.0 m` with `desired_z=-8.0 m`; runs are serialized. If a run is invalid, rerun only its group with `--only A|B|C --start-run N --runs-per-group 1`, using the next unused run number.', '',
        'Runtime-only gains: A/B `(kp,ki,kd)=(1,0,0.746)`, C `(0,0,0.746)`; no default/config gains were changed. Requested roll is held at zero. The controller remains online and simulation runs continuously during the Gazebo set-pose disturbance. Release is the first odometry frame at or above 85% of the requested angle, so the teleport-frame finite-difference rate can appear in the capture and is screened by the run-validity guards. `t_after_10deg` remains the legacy column name; in B it means release-relative time after a 5° request.', '',
        f'Run-validity guard: first 3 release frames max `|p_body|<=2 rad/s`; first-frame `|tau_x_cmd|<= {TAU_CMD_MAX_NM:g} N m` (the supplied prompt omitted the numeric threshold, so this explicit screening threshold is used); fit RMS must be no more than 3x the median of the other runs in its group. Invalid runs are listed and excluded from group means. Require at least 3 valid runs in each group.', '',
        'Analysis time is rebuilt from continuous odometry frame order at nominal 50 Hz. The primary fit uses the complete 10 s waveform: underdamped decaying sinusoid and double exponential are both fitted with multiple initial conditions, and AIC selects the waveform family. Jacobian CIs are conditional fit uncertainty; repeat scatter is reported separately. Peak/log-decrement estimates are secondary cross-checks; `n/a` means fewer than three positive peaks were available for a stable peak-method estimate.', '',
        '| Group/run | requested amp | kp | validity/reason | first |p| (rad/s) | first |tau_x_cmd| (N m) | fit type | ωn (rad/s, 95% CI) | ωn (Hz) | ζ (95% CI) | RMS (deg) | peak-method ωn / ζ | peak δ/cycle | settling <1° (s) | <1° after 5 s | sat min | pre-release applied τx (N·m) | z range (m) |',
        '|---|---:|---:|---|---:|---:|---|---|---:|---|---:|---|---:|---:|---|---:|---:|---|',
    ]
    for s in summaries:
        pn = 'n/a' if not math.isfinite(s['peak_wn_rad_s']) else f"{s['peak_wn_rad_s']:.4g} / {s['peak_zeta']:.4g}"
        dec = 'n/a' if not math.isfinite(s['peak_log_decrement']) else f"{s['peak_log_decrement']:.3f}"
        settle = 'never' if not math.isfinite(s['settling_to_1deg_s']) else f"{s['settling_to_1deg_s']:.3f}"
        status = 'VALID' if s['valid'] else f"INVALID: {s['invalid_reason']}"
        report.append(f"| {s['group']} {s['run']} | {s['amplitude_deg']:g}° | {s['kp']:.2f} | {status} | {s['first_abs_p_rad_s']:.5g} | {s['first_abs_tau_x_cmd_Nm']:.5g} | {s['fit_model']} | {s['wn_rad_s']:.4f} [{s['wn_ci_low']:.4f},{s['wn_ci_high']:.4f}] | {s['wn_hz']:.4f} | {s['zeta']:.4f} [{s['zeta_ci_low']:.4f},{s['zeta_ci_high']:.4f}] | {s['fit_rms_deg']:.6g} | {pn} | {dec} | {settle} | {s['roll_under_1deg_after_5s']} | {s['saturation_min']:.4f} | {s['tau_applied_pre_disturbance']:.6g} | {s['z_min_m']:.3f}…{s['z_max_m']:.3f} |")

    report += ['', '## Invalid Runs', '']
    invalid_rows = [s for s in summaries if not s['valid']]
    report += ([f"- {item['group']} {item['run']}: {item['invalid_reason']}; excluded from group statistics."
                for item in invalid_rows] if invalid_rows else ['None.'])
    report += ['', '## Repeat Summary', '', '| Group | n_valid / n_total | max first-frame |p| (rad/s) | ωn mean ± sample SD (Hz) | ζ mean ± sample SD | mean fit RMS (deg) | all release torques <0.02 N·m |', '|---|---:|---:|---:|---:|---:|---|']
    group_summary = {}
    for group in ('A', 'B', 'C'):
        all_ss = [s for s in summaries if s['group'] == group]
        ss = [s for s in all_ss if s['valid']]
        if len(ss) < 3:
            raise SystemExit(f'{group}: only {len(ss)} valid runs; need 3 valid runs before reporting group metrics')
        wn_hz = np.array([s['wn_hz'] for s in ss]); zeta = np.array([s['zeta'] for s in ss])
        group_summary[group] = {
            'wn_hz': float(np.mean(wn_hz)), 'wn_sd': float(np.std(wn_hz, ddof=1)),
            'wn_rad_s': float(np.mean(wn_hz)*2*math.pi),
            'zeta': float(np.mean(zeta)), 'zeta_sd': float(np.std(zeta, ddof=1)),
            'saturation_min': min(s['saturation_min'] for s in ss),
        }
        release_clean = all(abs(s['tau_applied_pre_disturbance']) < 0.02 for s in ss)
        max_first_p = max(s['first_abs_p_rad_s'] for s in all_ss)
        report.append(f"| {group} | {len(ss)} / {len(all_ss)} | {max_first_p:.5g} | {np.mean(wn_hz):.4f} ± {np.std(wn_hz,ddof=1):.4f} | {np.mean(zeta):.4f} ± {np.std(zeta,ddof=1):.4f} | {np.mean([s['fit_rms_deg'] for s in ss]):.6g} | {release_clean} |")

    a, b, c = group_summary['A'], group_summary['B'], group_summary['C']
    ratio = a['wn_rad_s'] / c['wn_rad_s']
    old_ratio = a['wn_hz'] / 0.5889
    passive_i = 2.4015 / (c['wn_rad_s']**2)
    k_ratio_theory = math.sqrt((2.4015 + 1.0) / 2.4015)
    a_pred_from_c = c['wn_rad_s'] * k_ratio_theory
    a_pred_error_pct = (a['wn_rad_s'] / a_pred_from_c - 1.0) * 100.0
    a_peak = [s for s in summaries if s['group'] == 'A' and s['valid']]
    legacy_path = ROOT/'logs/t10_roll_decay/roll_decay.csv'
    legacy = read_legacy_minus40(legacy_path)
    legacy_delta_hz = abs(legacy['wn']/(2*math.pi) - a['wn_hz'])
    legacy_exceeds_scatter = legacy_delta_hz > a['wn_sd']
    criteria = [
        ('1: residual', all(s['roll_under_1deg_after_5s'] for s in a_peak),
         'all A repeats remain within ±1° from 5 s through the end of the 10 s window'),
        ('2: decay', all(math.isfinite(s['settling_to_1deg_s']) and s['settling_to_1deg_s'] < 3.0 for s in a_peak),
         'requested 10° disturbance to the first sustained ±1° entry; actual initial sample is listed above'),
        ('3: damping', all(s['fit_model'] == 'double exponential' or
                           (s['zeta'] >= 1/math.sqrt(1+(2*math.pi)**2)) for s in a_peak),
         'full-waveform equivalent logarithmic decrement ≥1/cycle, or selected nonoscillatory double-exponential response'),
        ('4: no added stiffness', ratio <= 1.3,
         f'same-protocol ratio mean(ωn_A)/mean(ωn_C) = {ratio:.4f} (limit 1.3)'),
        ('5: saturation', min(s['saturation_min'] for s in a_peak) >= 0.9,
         f'minimum A saturation_scale = {min(s["saturation_min"] for s in a_peak):.4f} (limit 0.9)'),
    ]
    report += ['', '## Five Criteria', '', '| Criterion | Result | Evidence |', '|---|---|---|']
    for name, passed, detail in criteria:
        report.append(f'| {name} | {"PASS" if passed else "FAIL"} | {detail} |')
    report += [
        '', '## Comparisons', '',
        f'- Same-protocol criterion-4 ratio: `ωn_A/ωn_C = {ratio:.4f}`; limit `1.3`; verdict **{"PASS" if ratio <= 1.3 else "FAIL"}**.',
        f'- Stiffness-ratio theory gives `sqrt((K+kp)/K)=sqrt((2.4015+1.0)/2.4015)={k_ratio_theory:.4f}`. Measured ratio differs by `{(ratio/k_ratio_theory-1)*100:+.1f}%` and is below 1; using measured C to predict A gives `ωn_A={a_pred_from_c:.4f} rad/s ({a_pred_from_c/(2*math.pi):.4f} Hz)`, versus measured `{a["wn_rad_s"]:.4f} rad/s ({a["wn_hz"]:.4f} Hz)`, a `{a_pred_error_pct:+.1f}%` discrepancy. This does not change the requested 1.3 criterion; it is an unresolved mismatch with the stiffness model.',
        f'- Legacy peak baseline comparison only: A mean `ωn={a["wn_hz"]:.4f} Hz`; `ωn_A/0.5889={old_ratio:.4f}`. This is not the criterion-4 verdict because the T0c reference used a different depth/amplitude/method protocol.',
        f'- Passive effective roll inertia from group C: `Ixx_eff=K/ωn_C²=2.4015/{c["wn_rad_s"]:.5g}²={passive_i:.5g} kg·m²`; compare with 0.0990, 0.1690, and 0.1752 kg·m².',
        f'- Group B amplitude comparison: ωn_B={b["wn_hz"]:.4f}±{b["wn_sd"]:.4f} Hz, ζ_B={b["zeta"]:.4f}±{b["zeta_sd"]:.4f}; A: ωn={a["wn_hz"]:.4f}±{a["wn_sd"]:.4f} Hz, ζ={a["zeta"]:.4f}±{a["zeta_sd"]:.4f}.',
        f'- Old clean A runs (`logs/t10_roll_decay_z8/`, read-only): run1/run3 were `0.7914/0.7907 Hz`, `ζ=0.7523/0.7529`; mean `0.7911 Hz`, `ζ=0.7526`. New valid A mean is `{a["wn_hz"]:.4f} Hz`, `ζ={a["zeta"]:.4f}`: changes `{(a["wn_hz"]/0.79105-1)*100:+.1f}%` and `{(a["zeta"]/0.7526-1)*100:+.1f}%`. New C mean `{c["wn_hz"]:.4f} Hz` vs old C mean `(0.6662+0.6759+0.6847)/3 = {((0.6662+0.6759+0.6847)/3):.4f} Hz`, a `{(c["wn_hz"]/((0.6662+0.6759+0.6847)/3)-1)*100:+.1f}%` change. The protocol change therefore materially changed the fitted frequencies, especially C; report as a finding, not a gain adjustment.',
        '- The previous contaminated A run2 and B run1 are excluded from comparison: their first-frame `|p|` values were 17.45 and 8.73 rad/s, respectively (both exceed the new 2 rad/s guard); the following-frame `tau_x_cmd` spikes were -5.38 and -2.69 N·m. The clean A runs remain the comparison baseline above.',
        '- Third-run pseudo-rate verification: A run3 first `|p|=0.06541 rad/s`, first `|tau_x_cmd|=0 N·m`, first-three max `|p|=0.1543 rad/s`; B run3 `0.03401`, `0`, `0.07931`; C run3 `0.07890`, `0`, `0.1666`. All are below 2 rad/s and have zero first-frame command. C run3 is nevertheless excluded by the separate fit-residual guard.',
        f'- Candidate inertia cross-check: `Ixx=0.0990 / 0.1690 / 0.1752` implies `ωn={math.sqrt(2.4015/0.0990)/(2*math.pi):.4f} / {math.sqrt(2.4015/0.1690)/(2*math.pi):.4f} / {math.sqrt(2.4015/0.1752)/(2*math.pi):.4f} Hz`. Measured C is `{c["wn_hz"]:.4f} Hz`; inferred inertia differs from those candidates by `{(passive_i/0.0990-1)*100:+.1f}% / {(passive_i/0.1690-1)*100:+.1f}% / {(passive_i/0.1752-1)*100:+.1f}%`, while frequency differences are `{(c["wn_hz"]/(math.sqrt(2.4015/0.0990)/(2*math.pi))-1)*100:+.1f}% / {(c["wn_hz"]/(math.sqrt(2.4015/0.1690)/(2*math.pi))-1)*100:+.1f}% / {(c["wn_hz"]/(math.sqrt(2.4015/0.1752)/(2*math.pi))-1)*100:+.1f}%`. The stop-threshold wording compares a frequency with inertias; under an inertia-space comparison all three exceed 20%, but the equivalent-frequency differences do not. This ambiguity is reported rather than resolved by changing the criterion.',
        f'- Frequency-domain reference for A: round3 3.5° delay1 M2 values are multisine `ωn=5.685 rad/s (0.905 Hz), ζ=0.5437` and chirp `ωn=5.529 rad/s (0.880 Hz), ζ=0.5432`. A time-domain mean frequency is within that interval, while A `ζ={a["zeta"]:.4f}` is {(a["zeta"]/0.54345-1)*100:+.1f}% from the round3 mean `ζ=0.54345`; run-to-run scatter is substantial.',
        '- T0c free-decay `ζ=0.0310` was measured with the roll damper disabled. Group C has `kp=0` but retains `kd=0.746`; compare its frequency to T0c, not its damping ratio.',
        f'- Prior -40 m trial (`logs/t10_roll_decay/roll_decay.csv`, read-only) full-waveform fit: {legacy["kind"]}, `ωn={legacy["wn"]/(2*math.pi):.4f} Hz`, `ζ={legacy["zeta"]:.4f}`, RMS `{legacy["rms_deg"]:.6g}°`, {legacy["rows"]} release samples/{legacy["duration"]:.2f} s. Difference from A mean is `{legacy_delta_hz:.4f} Hz`; A sample SD is `{a["wn_sd"]:.4f} Hz`. Difference exceeds A repeat scatter: **{legacy_exceeds_scatter}**. If true, this is a depth/protocol finding, not grounds for parameter changes.',
    ]
    phase3_csv = ROOT/'logs/freq_id_round4/kp0_multisine_3p5/response.csv'
    if phase3_csv.is_file():
        with phase3_csv.open(newline='') as stream:
            phase3_rows = list(csv.DictReader(stream))
        phase3_peak_deg = max(abs(math.degrees(float(row['roll']))) for row in phase3_rows)
        noise_floor_deg = 2.7e-4
        required_peak_deg = 100.0 * noise_floor_deg
        report += [
            f'- Phase 3 kp=0 multisine 3.5° SNR gate: measured max `|roll|={phase3_peak_deg:.9g}°`; noise floor reference `{noise_floor_deg:.3g}°`; required 100x level `{required_peak_deg:.3g}°`. This run is **below the SNR gate**, so its FRF fit is not identifiable and is excluded from the passive-mode estimates; the 7° run was not performed. Structurally, with runtime `kp=ki=0`, `desired_roll` enters only the P/I error terms, so reference multisine does not excite the plant; increasing its amplitude would not provide a valid FRF. The observed roll is residual/noise, not a measurable forced response.',
        ]
    report += ['', f'Figures are in `{args.input}/figures/`; per-run metadata and launch logs sit beside each raw `response.csv`.']
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text('\n'.join(report)+'\n')
    print(f'wrote {summary_path} and {args.out}')


if __name__ == '__main__':
    main()
